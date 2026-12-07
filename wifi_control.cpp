#include "wifi_control.h"
#include "drone_control.h"
#include "logger.h"
#include <WiFi.h>
#include <WebServer.h>
#include <WebSocketsServer.h>   // 라이브러리: WebSockets (Markus Sattler)
#include <Preferences.h>

static const char* AP_SSID = "MyDrone";
static const char* AP_PASS = "12345678";   // 8자 이상
static const int   AP_CHANNEL = 0;         // 0 = 켤 때 가장 한산한 채널 자동 선택, 1~13 = 고정
static int apChannel = 0;

// ---- 튜닝 값 ----
static const float TILT_DEG     = 6.0f;   // WASD 누를 때 목표 기울기(도) - 이동 속도 (8은 너무 빨라서 6)
static const float TILT_RATE    = 25.0f;  // WASD 기울기가 바뀌는 속도 (도/초) - 부드럽게 (6°까지 약 0.25초)
static const float YAW_RATE_DPS = 60.0f;  // Q/E 누를 때 초당 회전 각도
static const int   THR_MAX      = 550;    // 스로틀 상한 (0~1000). 뜨는 값(약 450) + 100
static const float THR_STEP_UP  = 6.0f;   // 20ms마다 증가량 (초당 300, 빠르게 이륙)
static const float THR_STEP_UP_FINE = 1.5f; // 뜨는 값 근처에서는 20ms마다 증가량 (초당 75)
static const int   THR_FINE_FROM = 300;   // 이 스로틀부터 ↑가 천천히 올라감 (손을 늦게 떼도 덜 넘치게)
static const float THR_STEP_DN  = 6.0f;   // 20ms마다 감소량 (300 아래: 빠르게 → 착륙 후 모터 끄기)
static const float THR_STEP_DN_FINE = 2.0f; // 300 이상(떠 있을 때) ↓ 감소량 (초당 100, 천천히 내려오게)
static const float THR_FAILSAFE = 1.0f;   // 통신 끊김 시 20ms마다 감소량 (초당 50)
static const unsigned long CMD_TIMEOUT_MS   = 500;   // 이 시간 동안 명령이 없으면 통신 끊김
static const unsigned long FAILSAFE_HOLD_MS = 1000;  // 끊긴 뒤 이 시간 동안은 스로틀 유지 (재연결 대기)
static const unsigned long KEY_STALE_MS     = 150;   // 이 시간 동안 명령이 없으면 눌린 키를 무시
static const int   TEST_MAX     = 400;    // 모터 테스트 최대 세기

// 기울기 방향이 반대로 움직이면 -1 로 바꾸세요
static const int PITCH_SIGN = 1;  // W/S
static const int ROLL_SIGN  = 1;  // A/D

// 키 비트마스크 (웹페이지 JS와 동일)
enum { K_W = 1, K_S = 2, K_A = 4, K_D = 8, K_UP = 16, K_DN = 32,
       K_Q = 64, K_E = 128, K_STOP = 256 };

static volatile int keyMask = 0;
static volatile unsigned long lastCmdMs = 0;

// 트림 (도): 아무 키도 안 눌렀을 때의 기본 기울기. 한쪽으로 흐를 때 반대로 맞춤
static const float TRIM_MAX = 10.0f;
static volatile float trimRoll = 0, trimPitch = 0;

// 모터 테스트 (스로틀 0일 때만 동작)
static volatile int testMotor = -1, testValue = 0;

// 자동 이륙 (Enter): 스로틀만 자동으로 올리고, 끝나면 수동 조종 (기압센서는 안 씀)
//  - 기준 = 지난 비행들에서 실제로 떠 있던 평균 스로틀 (호버링 값, drone_control이 기억)
//  - 호버링 값 -80까지 빠르게 → +15까지 천천히 → 끝
//  (예전 -40 / +30 / 초당 75: 로그에서 호버보다 30 높게 끝나서 위로 확 솟음 → 더 천천히, 덜 넘치게)
static const float TAKEOFF_BELOW = 80.0f;          // 호버링 값보다 이만큼 낮은 곳까지 빠르게
static const float TAKEOFF_ABOVE = 15.0f;          // 호버링 값보다 이만큼 높게 올리고 끝 (확실히 뜨도록)
static const float TAKEOFF_STEP_FINE = 0.75f;      // 뜨는 구간에서 20ms마다 증가량 (초당 37.5)
static const float TAKEOFF_DEFAULT_HOVER = 370.0f; // 기억된 호버링 값이 없을 때
static volatile unsigned long takeoffSeen = 0, takeoffReq = 0;

// ---- 자동 비행 (M 키 / 버튼): 촬영용 ----
// 자동 이륙 → G(뒤) → ←(왼쪽) → →(오른쪽) → T(앞) → 자동 착륙
// 방향은 트림 키와 같음: T=피치+ (W와 같음), G=피치- (S), ←=롤- (A), →=롤+ (D)
// 위치 센서가 없어서 "기울이는 시간"으로만 움직임 → 거리는 배터리/바람에 따라 조금씩 다름
//  - 비행 중에도 WASD로 흐름 보정 가능 (자동 기울기에 더해짐)
//  - Space = 즉시 정지 / ↑↓ = 자동 비행 취소하고 수동 조종 / Enter = 바로 자동 착륙
static const float MISSION_TILT   = 4.0f;  // 이동할 때 기울기 (도) - 수동 WASD(6°)보다 얌전하게
static const float MISSION_FIRST  = 0.0f;  // 이륙 후 처음 호버링 (초) - 없음
// 흐름 보정: 이륙하면 늘 T 방향(앞)으로 흐름 → 자동 비행 내내(착륙까지) G 쪽으로 이만큼 더 기울임
// 아직도 T로 흐르면 더 음수로(-1.5, -2.0), 반대로 G로 흐르면 0 쪽으로
static const float MISSION_DRIFT_PITCH = 0.0f;   // -1.0은 G로 너무 흘러서 끔
// 방향(부호만, 크기는 MISSION_TILT) + 시간(초): 이동 → 반대로 살짝(브레이크) → 호버링
struct MissionLeg { float pitch, roll, move, brake, hold; };
static const MissionLeg MISSION_LEGS[] = {
  //  피치 롤   이동  브레이크 호버   (합계)
  {-1,  0,  1.5f, 0.5f, 1.5f},   // G 방향 (뒤)      3.5초
  { 0, -1,  1.5f, 0.5f, 0.0f},   // ← 방향 (왼쪽)    2.0초
  { 0,  1,  1.5f, 0.5f, 0.0f},   // → 방향 (오른쪽)  2.0초
  { 1,  0,  1.0f, 0.5f, 0.0f},   // T 방향 (앞)      1.5초
};
static const int MISSION_LEG_COUNT = sizeof(MISSION_LEGS) / sizeof(MISSION_LEGS[0]);
static volatile unsigned long missionSeen = 0, missionReq = 0;
static volatile int missionStep = 0;   // 0=없음, 1=이륙 중, 2=첫 호버링, 3~=각 방향, 화면 표시용

static DroneCommand command = {0, 0, 0, 0, -1, 0, 0, 0, false, false};
static const unsigned long VBRAKE_DELAY_MS = 200;   // ↑↓에서 손 떼고 이 시간 뒤 위아래 브레이크
static portMUX_TYPE cmdMux = portMUX_INITIALIZER_UNLOCKED;

static WebServer server(80);          // 웹페이지, 로그 다운로드
static WebSocketsServer ws(81);       // 조종 명령 (연결을 계속 열어두고 주고받음)
static TaskHandle_t wifiTaskHandle;

static const char PAGE[] PROGMEM = R"HTML(
<!DOCTYPE html><html><head><meta charset="utf-8">
<meta name="viewport" content="width=device-width,initial-scale=1">
<title>Drone WASD</title>
<style>
body{font-family:sans-serif;background:#111;color:#eee;text-align:center;margin:0;padding:16px}
.k{display:inline-block;width:52px;height:52px;line-height:52px;margin:3px;border:2px solid #555;border-radius:8px;font-size:18px;user-select:none}
.on{background:#2a7;border-color:#2a7}
#thr{font-size:36px;margin:8px}
#st{color:#f66;min-height:1.2em}
.box{display:inline-block;vertical-align:top;margin:8px;padding:10px 14px;border:1px solid #333;border-radius:10px;min-width:260px}
.box h3{margin:4px 0 10px;font-size:15px;color:#aaa}
.att{font-size:22px;font-family:monospace}
.row{display:flex;align-items:center;gap:8px;margin:4px 0;font-family:monospace}
.bar{flex:1;height:14px;background:#222;border-radius:4px;overflow:hidden}
.bar i{display:block;height:100%;background:#2a7;width:0}
.mt{display:inline-block;width:56px;height:44px;line-height:44px;margin:3px;border:2px solid #a73;border-radius:8px;user-select:none;touch-action:none;cursor:pointer}
.mt.on{background:#a73}
small{color:#888}
</style></head><body>
<h2>Drone WASD Control</h2>
<div id="thr">Throttle: 0</div>
<div><span class="k" id="kT" style="width:260px;cursor:pointer">Enter = 자동 이륙</span></div>
<div><span class="k" id="kM" style="width:260px;cursor:pointer">M = 자동 비행 (촬영용)</span></div>
<div id="st"></div>
<div><small id="net">응답 - ms · 끊김 0회</small></div>

<div class="box"><h3>자세 (deg)</h3>
<div class="att">Roll <span id="r">0.0</span></div>
<div class="att">Pitch <span id="p">0.0</span></div>
<div class="att">Yaw <span id="y">0.0</span></div>
</div>

<div class="box"><h3>모터 출력</h3>
<div class="row">A<div class="bar"><i id="bA"></i></div><span id="vA">0</span></div>
<div class="row">B<div class="bar"><i id="bB"></i></div><span id="vB">0</span></div>
<div class="row">C<div class="bar"><i id="bC"></i></div><span id="vC">0</span></div>
<div class="row">D<div class="bar"><i id="bD"></i></div><span id="vD">0</span></div>
</div>

<div class="box"><h3>조종</h3>
<div><span class="k" id="kQ">Q</span><span class="k" id="kW">W</span><span class="k" id="kE">E</span><span class="k" id="kU">↑</span></div>
<div><span class="k" id="kA">A</span><span class="k" id="kS">S</span><span class="k" id="kD">D</span><span class="k" id="kN">↓</span></div>
<div><span class="k" id="kX" style="width:228px">Space = STOP</span></div>
<p id="trim">Trim 롤: 0.0° / 피치: 0.0°</p>
<small>트림: ←/→ 롤 · T/G 피치 · R 초기화 (0.2°씩)</small>
</div>

<div class="box"><h3>모터 테스트 (스로틀 0일 때만)</h3>
<div><span class="mt" data-m="0">A</span><span class="mt" data-m="1">B</span><span class="mt" data-m="2">C</span><span class="mt" data-m="3">D</span></div>
<div class="row">세기<input id="tv" type="range" min="0" max="400" value="150" style="flex:1"><span id="tvv">150</span></div>
<small>버튼(또는 숫자키 1~4)을 누르고 있는 동안만 회전<br>A=GPIO23 B=GPIO19 C=GPIO18 D=GPIO26</small>
</div>

<div class="box"><h3>PID 값 (스로틀 0일 때 적용)</h3>
<table style="margin:auto;font-family:monospace">
<tr><td></td><td>Kp</td><td>Ki</td><td>Kd</td></tr>
<tr><td>롤</td><td><input id="g0" size="4"></td><td><input id="g1" size="4"></td><td><input id="g2" size="4"></td></tr>
<tr><td>피치</td><td><input id="g3" size="4"></td><td><input id="g4" size="4"></td><td><input id="g5" size="4"></td></tr>
</table>
<p><a href="#" id="gs" style="color:#6cf">적용 + 저장</a> &nbsp; <a href="#" id="gr" style="color:#f96">기본값으로</a></p>
<small id="gm">바꾼 값은 ESP32에 저장되어 껐다 켜도 유지</small>
</div>

<div class="box"><h3>수평 보정</h3>
<div id="lv" class="att" style="font-size:16px">수평 기준: -</div>
<p><a href="#" id="lvb" style="color:#6cf">수평 보정 저장</a></p>
<small>폰 수평계로 확인한 <b>평평한 곳</b>에 두고, 스로틀 0일 때 누르세요 (한 번만 하면 됨)<br>저장 후에는 어디서 켜도 같은 수평 기준 → 트림을 한 번 다시 맞추면 계속 유지</small>
</div>

<div class="box"><h3>비행 로그 (스로틀 &gt; 0 일 때 100Hz, 최근 30초)</h3>
<div class="att"><span id="ln">0</span>개 (<span id="ls">0.0</span>초)</div>
<p><a href="/log.csv" style="color:#6cf">CSV 다운로드</a> &nbsp; <a href="#" id="lc" style="color:#f96">기록 지우기</a></p>
<small>착륙한 뒤에 다운로드하세요 (다운로드 중엔 조종 신호가 잠깐 끊김)</small>
</div>

<p><small>이 창을 클릭(포커스)한 상태에서 키를 누르세요</small></p>
<script>
const $=id=>document.getElementById(id);
const map={KeyW:[1,'kW'],KeyS:[2,'kS'],KeyA:[4,'kA'],KeyD:[8,'kD'],
 ArrowUp:[16,'kU'],KeyI:[16,'kU'],ArrowDown:[32,'kN'],KeyK:[32,'kN'],
 KeyQ:[64,'kQ'],KeyE:[128,'kE'],Space:[256,'kX']};
const numKeys={Digit1:0,Digit2:1,Digit3:2,Digit4:3};
let mask=0,tr=0,tp=0,mt=-1,hc=0,tc=0,crSeen=-1,crUntil=0;
try{tr=parseFloat(localStorage.tr)||0;tp=parseFloat(localStorage.tp)||0;}catch(e){}
function showTrim(){$('trim').textContent='Trim 롤: '+tr.toFixed(1)+'° / 피치: '+tp.toFixed(1)+'°';
 try{localStorage.tr=tr;localStorage.tp=tp;}catch(e){}}
showTrim();
const trimKeys={ArrowLeft:()=>tr-=0.2,ArrowRight:()=>tr+=0.2,KeyT:()=>tp+=0.2,KeyG:()=>tp-=0.2,KeyR:()=>{tr=0;tp=0;}};
function setMt(m){mt=m;document.querySelectorAll('.mt').forEach(b=>b.classList.toggle('on',+b.dataset.m===m));}
function set(e,down){const m=map[e.code];if(!m)return;e.preventDefault();
 mask=down?(mask|m[0]):(mask&~m[0]);$(m[1]).classList.toggle('on',down);}
addEventListener('keydown',e=>{
 if(e.code==='Enter'||e.code==='NumpadEnter'){e.preventDefault();if(!e.repeat)tc++;return;}
 if(e.code==='KeyM'){e.preventDefault();if(!e.repeat)startMission();return;}
 const t=trimKeys[e.code];
 if(t){e.preventDefault();if(!e.repeat){t();tr=Math.max(-10,Math.min(10,tr));tp=Math.max(-10,Math.min(10,tp));showTrim();}return;}
 if(e.code in numKeys){setMt(numKeys[e.code]);return;}
 set(e,true);});
addEventListener('keyup',e=>{if(e.code in numKeys){if(mt===numKeys[e.code])setMt(-1);return;}set(e,false);});
addEventListener('blur',()=>{mask=0;setMt(-1);document.querySelectorAll('.k').forEach(k=>k.classList.remove('on'));});
document.querySelectorAll('.mt').forEach(b=>{
 b.addEventListener('pointerdown',e=>{e.preventDefault();setMt(+b.dataset.m);});
 ['pointerup','pointerleave','pointercancel'].forEach(ev=>b.addEventListener(ev,()=>setMt(-1)));});
$('tv').oninput=()=>$('tvv').textContent=$('tv').value;
$('kT').onclick=()=>{tc++;};
function startMission(){if(confirm('자동 비행: 이륙 → G(3.5초) → ←(2초) → →(2초) → T(1.5초) → 착륙\n주변을 비웠나요? (Space = 정지, ↑↓ = 수동, Enter = 착륙)'))hc++;}
$('kM').onclick=startMission;
const msName=['','자동 비행: 이륙 중','자동 비행: 호버링','자동 비행: G 방향','자동 비행: ← 방향','자동 비행: → 방향','자동 비행: T 방향'];
$('lvb').onclick=e=>{e.preventDefault();if(confirm('평평한 곳에 놓았나요? 수평 기준을 저장합니다 (스로틀 0일 때만)'))fetch('/levelcal').then(r=>r.text()).then(t=>{if(t!=='ok')alert(t);});};
function loadGains(){fetch('/gains').then(r=>r.json()).then(g=>{for(let i=0;i<6;i++)$('g'+i).value=g[i];});}
loadGains();
for(let i=0;i<6;i++){$('g'+i).addEventListener('keydown',e=>e.stopPropagation());}
$('gs').onclick=e=>{e.preventDefault();const v=[];for(let i=0;i<6;i++)v.push($('g'+i).value.trim());
 fetch('/setgains?g='+v.join(',')).then(r=>r.text()).then(t=>{$('gm').textContent=t==='ok'?'적용 + 저장 완료':t;loadGains();});};
$('gr').onclick=e=>{e.preventDefault();if(!confirm('PID를 코드 기본값으로 되돌릴까요?'))return;
 fetch('/resetgains').then(r=>r.text()).then(t=>{$('gm').textContent=t==='ok'?'기본값으로 되돌림':t;loadGains();});};
$('lc').onclick=e=>{e.preventDefault();if(confirm('로그를 지울까요?'))fetch('/logclear');};
// ---- WebSocket 조종 (연결 하나를 계속 열어두고 0.05초마다 명령 전송) ----
let lost=0,rtt=0,seq=0,ws=null,wsOk=false,pend=null,ch='-';
function connect(){
 ws=new WebSocket('ws://'+location.hostname+':81/');
 ws.onopen=()=>{wsOk=true;pend=null;$('st').textContent='';};
 ws.onclose=()=>{if(wsOk)lost++;wsOk=false;$('st').textContent='연결 끊김 - 다시 연결 중...';setTimeout(connect,300);};
 ws.onerror=()=>{try{ws.close();}catch(e){}};
 ws.onmessage=ev=>{let d;try{d=JSON.parse(ev.data);}catch(e){return;}
  if(pend&&d.q===pend.s){const dt=performance.now()-pend.t;rtt=rtt?rtt*0.8+dt*0.2:dt;pend=null;}
  $('thr').textContent='Throttle: '+d.t;
  $('r').textContent=d.r.toFixed(1);$('p').textContent=d.p.toFixed(1);$('y').textContent=d.y.toFixed(1);
  'ABCD'.split('').forEach((c,i)=>{$('v'+c).textContent=d.m[i];$('b'+c).style.width=(d.m[i]/10)+'%';});
  ch=d.ch;
  if(crSeen>=0&&d.cr>crSeen)crUntil=performance.now()+3000; crSeen=d.cr;
  $('lv').textContent='수평 기준: '+(d.lv===2?'보정 중...':d.lv===1?'저장된 값 사용':'켤 때 자세 사용 (저장 안 됨)');
  $('kT').textContent=d.to===1?'자동 이륙 중... (Enter = 착륙)':d.ld?'자동 착륙 중... (↑ 취소)':d.fl?'Enter = 자동 착륙':'Enter = 자동 이륙'+(d.hv>0?' (호버 '+d.hv+')':'');$('kT').classList.toggle('on',d.to>0||d.ld>0);
  $('kM').textContent=d.ms>0?(msName[d.ms]||'자동 비행')+' (Space 정지)':'M = 자동 비행 (촬영용)';$('kM').classList.toggle('on',d.ms>0);
  $('ln').textContent=d.ln;$('ls').textContent=(d.ln/100).toFixed(1);
  $('net').textContent='응답 '+rtt.toFixed(0)+' ms · 끊김 '+lost+'회 · 채널 '+ch+' · WebSocket';
  $('st').textContent=performance.now()<crUntil?'⚠ 너무 기울어서 자동 정지했습니다':'';};
}
connect();
setInterval(()=>{
 if(!wsOk||ws.readyState!==1)return;
 // 응답이 0.25초 넘게 안 오면 지연으로 셈
 if(pend&&performance.now()-pend.t>250){lost++;pend=null;$('st').textContent='응답 지연';}
 if(ws.bufferedAmount>0)return;   // 전송이 밀려 있으면 쌓지 않음 (오래된 명령이 늦게 도착하는 것 방지)
 seq++;
 ws.send([mask,tr.toFixed(2),tp.toFixed(2),mt,$('tv').value,hc,tc,seq].join(' '));
 if(!pend)pend={s:seq,t:performance.now()};
},50);
</script></body></html>
)HTML";

DroneCommand wifi_getCommand() {
  portENTER_CRITICAL(&cmdMux);
  DroneCommand c = command;
  portEXIT_CRITICAL(&cmdMux);
  return c;
}

static void setCommand(const DroneCommand& c) {
  portENTER_CRITICAL(&cmdMux);
  command = c;
  portEXIT_CRITICAL(&cmdMux);
}

static void handleRoot() { server.send_P(200, "text/html", PAGE); }

static volatile int takeoffState = 0;   // 0=없음 1=스로틀 올리는 중
static volatile bool landingOn = false; // 자동 착륙 중 (비행 중 Enter)
static volatile bool syncCounters = true;   // 새 연결 후 첫 명령에서 H/Enter 숫자만 맞추기

// 조종 명령 처리: "키마스크 롤트림 피치트림 모터테스트 테스트세기 순번"
static void wsEvent(uint8_t num, WStype_t type, uint8_t* payload, size_t len) {
  if (type == WStype_CONNECTED) {
    Serial.printf("[WS] 조종기 연결 #%u\n", num);
    syncCounters = true;   // 새로 열린 페이지는 H/Enter 숫자가 0부터 시작함
    return;
  }
  if (type == WStype_DISCONNECTED) {
    Serial.printf("[WS] 조종기 연결 끊김 #%u\n", num);
    return;
  }
  if (type != WStype_TEXT) return;

  char in[96];
  size_t n = min(len, sizeof(in) - 1);
  memcpy(in, payload, n);
  in[n] = 0;

  char* p = in;
  char* e;
  long  m   = strtol(p, &e, 10); if (e == p) return; p = e;
  float tr  = strtof(p, &e);     if (e == p) return; p = e;
  float tp  = strtof(p, &e);     if (e == p) return; p = e;
  long  mt  = strtol(p, &e, 10); if (e == p) return; p = e;
  long  mv  = strtol(p, &e, 10); if (e == p) return; p = e;
  unsigned long hc = strtoul(p, &e, 10); if (e == p) return; p = e;
  unsigned long tc = strtoul(p, &e, 10); if (e == p) return; p = e;
  unsigned long seq = strtoul(p, &e, 10);

  keyMask   = (int)m;
  trimRoll  = constrain(tr, -TRIM_MAX, TRIM_MAX);
  trimPitch = constrain(tp, -TRIM_MAX, TRIM_MAX);
  testMotor = (int)mt;
  testValue = constrain((int)mv, 0, TEST_MAX);
  // hc = 자동 비행(M) 누른 횟수 (예전 높이 유지 H 키 자리를 재사용)
  if (syncCounters) {
    // 새 연결(페이지 새로고침 등): 숫자만 맞추고 이륙으로 처리하지 않음
    // (안 그러면 숫자 차이 때문에 자동 이륙이 저절로 켜짐)
    takeoffSeen = takeoffReq = tc;
    missionSeen = missionReq = hc;
    syncCounters = false;
  } else {
    takeoffReq = tc;
    missionReq = hc;
  }
  lastCmdMs = millis();

  // 상태를 바로 답장 (순번 q를 돌려줘서 웹페이지가 응답 시간을 잼)
  DroneCommand c = wifi_getCommand();
  DroneStatus s = drone_getStatus();
  char out[320];
  snprintf(out, sizeof(out),
           "{\"q\":%lu,\"t\":%d,\"r\":%.2f,\"p\":%.2f,\"y\":%.2f,\"m\":[%d,%d,%d,%d],\"ln\":%d,\"ch\":%d,\"lv\":%d,\"to\":%d,\"hv\":%d,\"cr\":%d,\"ld\":%d,\"fl\":%d,\"ms\":%d}",
           seq, c.throttle, s.roll, s.pitch, s.yaw,
           s.motor[0], s.motor[1], s.motor[2], s.motor[3], logger_count(), apChannel,
           s.levelBusy ? 2 : (s.levelSaved ? 1 : 0), takeoffState, s.hoverThr, s.crashCount, landingOn ? 1 : 0, s.flying ? 1 : 0, missionStep);
  ws.sendTXT(num, out);
}

// 로그를 CSV로 전송 (조금씩 나눠서 보냄)
static void handleLogCsv() {
  logger_pause(true);
  delay(5);

  server.setContentLength(CONTENT_LENGTH_UNKNOWN);
  server.sendHeader("Content-Disposition", "attachment; filename=\"flight_log.csv\"");
  server.send(200, "text/csv", "");
  server.sendContent("time_s,throttle,trim_roll,trim_pitch,target_roll,target_pitch,"
                     "roll,pitch,rate_x,rate_y,p_roll,i_roll,d_roll,p_pitch,i_pitch,d_pitch,"
                     "motor_a,motor_b,motor_c,motor_d\n");

  int n = logger_count();
  LogEntry e;
  uint32_t t0 = 0;
  if (logger_get(0, e)) t0 = e.t;

  String chunk;
  chunk.reserve(4200);
  char line[256];
  for (int i = 0; i < n; i++) {
    if (!logger_get(i, e)) break;
    snprintf(line, sizeof(line),
             "%.3f,%d,%.2f,%.2f,%.2f,%.2f,%.2f,%.2f,%.1f,%.1f,%.1f,%.1f,%.1f,%.1f,%.1f,%.1f,%u,%u,%u,%u\n",
             (e.t - t0) / 1000.0f, e.thr,
             e.trimRoll / 100.0f, e.trimPitch / 100.0f,
             e.tgtRoll / 100.0f, e.tgtPitch / 100.0f,
             e.roll / 100.0f, e.pitch / 100.0f,
             e.rateX / 10.0f, e.rateY / 10.0f,
             e.pRoll / 10.0f, e.iRoll / 10.0f, e.dRoll / 10.0f,
             e.pPitch / 10.0f, e.iPitch / 10.0f, e.dPitch / 10.0f,
             e.motor[0], e.motor[1], e.motor[2], e.motor[3]);
    chunk += line;
    if (chunk.length() > 4000) {
      server.sendContent(chunk);
      chunk = "";
    }
  }
  if (chunk.length()) server.sendContent(chunk);
  server.sendContent("");   // 끝

  logger_pause(false);
}

static void handleGains() {
  float g[GAIN_COUNT];
  drone_getGains(g);
  String out = "[";
  for (int i = 0; i < GAIN_COUNT; i++) { if (i) out += ","; out += String(g[i], 2); }
  out += "]";
  server.send(200, "application/json", out);
}

static void handleSetGains() {
  if (wifi_getCommand().throttle != 0) { server.send(200, "text/plain", "스로틀이 0일 때만 바꿀 수 있습니다"); return; }
  String a = server.arg("g");
  float g[GAIN_COUNT];
  int idx = 0, start = 0;
  for (int i = 0; i <= (int)a.length() && idx < GAIN_COUNT; i++) {
    if (i == (int)a.length() || a[i] == ',') {
      String part = a.substring(start, i);
      part.trim();
      g[idx++] = part.length() ? part.toFloat() : NAN;
      start = i + 1;
    }
  }
  if (idx != GAIN_COUNT || !drone_setGains(g)) {
    server.send(200, "text/plain", "값이 잘못됐습니다 (숫자 6개, 0 이상, 안전 범위 안)");
    return;
  }
  server.send(200, "text/plain", "ok");
}

static void handleResetGains() {
  if (wifi_getCommand().throttle != 0) { server.send(200, "text/plain", "스로틀이 0일 때만 바꿀 수 있습니다"); return; }
  drone_resetGains();
  server.send(200, "text/plain", "ok");
}

static void handleLevelCal() {
  if (wifi_getCommand().throttle != 0) {
    server.send(200, "text/plain", "스로틀이 0일 때만 할 수 있습니다");
    return;
  }
  drone_requestLevelCal();
  server.send(200, "text/plain", "ok");
}

static void handleLogClear() {
  logger_clear();
  server.send(200, "text/plain", "ok");
}

static void wifiTask(void* pvParameters) {
  unsigned long tPrev = millis();
  float thr = 0;   // 소수점까지 누적 (천천히 올릴 때 1.5씩)
  float yaw = 0;
  float smRoll = 0, smPitch = 0;   // 부드럽게 바뀌는 WASD 기울기
  unsigned long lastUpDnMs = 0;     // 마지막으로 ↑↓를 누른 시각
  bool  vbrakeOn = false;
  bool  missionOn = false;          // 자동 비행(M) 중
  float missionT = 0;               // 자동 이륙이 끝난 뒤 흐른 시간 (초)
  bool  missionLanding = false;     // 자동 비행이 시작한 착륙 중 (흐름 보정 계속 적용)

  while (true) {
    server.handleClient();
    ws.loop();

    unsigned long now = millis();
    if (now - tPrev < 20) { delay(1); continue; }
    float dt = (now - tPrev) / 1000.0f;
    tPrev = now;

    // 안전: 드론이 너무 기울어 자동 정지했으면 조종도 정지 상태로
    DroneStatus ds = drone_getStatus();
    if (ds.crashed) { thr = 0; takeoffState = 0; landingOn = false; missionOn = false; }
    // 자동 착륙 완료 → 스로틀 0
    if (ds.landed) { thr = 0; landingOn = false; }

    int m = keyMask;
    bool alive = (now - lastCmdMs) < CMD_TIMEOUT_MS;
    // 명령이 0.15초 넘게 안 오면 "키를 뗀 것"으로 처리
    // (예전엔 마지막 키 상태를 0.5초간 계속 적용 → ↑를 누른 채 끊기면 스로틀이 계속 올라갔음)
    if (now - lastCmdMs > KEY_STALE_MS) m &= K_STOP;
    float pitch = 0, roll = 0;

    // Enter: 바닥이면 자동 이륙, 떠 있으면 자동 착륙
    // 자동 이륙 중에 Enter → 이미 떴으면 자동 착륙, 아직 바닥이면 이륙 취소(모터 끔)
    if (takeoffReq != takeoffSeen) {
      takeoffSeen = takeoffReq;
      if (alive && !landingOn) {
        if (takeoffState == 1) {
          takeoffState = 0;
          if (ds.flying) landingOn = true;
          else thr = 0;
        } else if (thr < 1.0f) takeoffState = 1;
        else if (ds.flying) landingOn = true;
      }
    }
    // M: 자동 비행 시작 (바닥에 있을 때만) → 먼저 자동 이륙
    if (missionReq != missionSeen) {
      missionSeen = missionReq;
      if (alive && thr < 1.0f && takeoffState == 0 && !landingOn && !missionOn) {
        takeoffState = 1;
        missionOn = true;
        missionT = 0;
      }
    }
    // 자동 비행 취소: Space / ↑↓ / Enter(→ 자동 착륙) / 통신 끊김
    if (missionOn && landingOn) missionLanding = true;   // Enter로 착륙해도 흐름 보정은 유지
    if (missionOn && (!alive || landingOn || (m & (K_UP | K_DN | K_STOP)))) missionOn = false;
    // 자동 착륙 취소: ↑ → 지금 스로틀에서 수동 조종 / Space → 정지 / 통신 끊김 → 안전장치
    if (landingOn && (!alive || (m & (K_UP | K_STOP)))) {
      landingOn = false;
      if (!(m & K_STOP)) thr = ds.thrOut;
    }
    // 자동 이륙 취소: Space, ↑, ↓, 통신 끊김 → 수동 조종으로
    if (takeoffState == 1 && (!alive || (m & (K_STOP | K_DN | K_UP)))) takeoffState = 0;

    if (!alive) {
      // 통신 끊김: 수평 유지. 처음 1초는 스로틀 유지(잠깐 끊긴 거면 그대로 계속 비행),
      // 그 뒤로는 천천히 하강
      if (now - lastCmdMs > CMD_TIMEOUT_MS + FAILSAFE_HOLD_MS) thr -= THR_FAILSAFE;
    } else if (m & K_STOP) {
      thr = 0;
    } else {
      if (takeoffState == 1) {
        // 자동 이륙: 호버링 값 -80까지 빠르게 → +15까지 천천히 → 수동 조종으로
        float hover = drone_getStatus().hoverThr;
        if (hover <= 0) hover = TAKEOFF_DEFAULT_HOVER;
        float stopAt = min(hover + TAKEOFF_ABOVE, (float)THR_MAX);
        thr += (thr < hover - TAKEOFF_BELOW) ? THR_STEP_UP : TAKEOFF_STEP_FINE;
        if (thr >= stopAt) {
          thr = stopAt;
          takeoffState = 0;
        }
      } else if (landingOn) {
        // 자동 착륙 중: 스로틀은 드론이 직접 조절 (↓는 무시, WASD는 그대로)
      } else {
        if (m & K_UP) thr += (thr < THR_FINE_FROM) ? THR_STEP_UP : THR_STEP_UP_FINE;
        if (m & K_DN) thr -= (thr > THR_FINE_FROM) ? THR_STEP_DN_FINE : THR_STEP_DN;
      }
      if (m & K_W) pitch += TILT_DEG;
      if (m & K_S) pitch -= TILT_DEG;
      if (m & K_A) roll  -= TILT_DEG;
      if (m & K_D) roll  += TILT_DEG;
      if (m & K_Q) yaw -= YAW_RATE_DPS * dt;
      if (m & K_E) yaw += YAW_RATE_DPS * dt;

      // 자동 비행: 이륙이 끝나면 순서대로 기울임 (WASD 기울기에 더해짐), 다 끝나면 자동 착륙
      if (missionOn && takeoffState == 0) {
        if (!ds.flying) missionOn = false;   // 이륙이 안 된 채 끝남 → 중단
        else {
          missionT += dt;
          float t = missionT - MISSION_FIRST;
          // 지금 몇 번째 방향인지 (방향마다 시간이 다름)
          int leg = -1;
          float lt = t;
          if (t >= 0) {
            leg = 0;
            while (leg < MISSION_LEG_COUNT) {
              const MissionLeg& L = MISSION_LEGS[leg];
              float len = L.move + L.brake + L.hold;
              if (lt < len) break;
              lt -= len;
              leg++;
            }
          }
          if (leg >= MISSION_LEG_COUNT) {
            landingOn = true;
            missionLanding = true;
            missionOn = false;
          } else if (leg >= 0) {
            const MissionLeg& L = MISSION_LEGS[leg];
            // 이동 → 반대로 살짝(브레이크) → 호버링
            float s = lt < L.move ? 1.0f : (lt < L.move + L.brake ? -1.0f : 0.0f);
            pitch += s * MISSION_LEGS[leg].pitch * MISSION_TILT;
            roll  += s * MISSION_LEGS[leg].roll  * MISSION_TILT;
          }
          if (missionOn) missionStep = 3 + leg;   // leg -1 → 2 (첫 호버링)
        }
      }
      // 흐름 보정 (자동 이륙 중 ~ 자동 착륙 끝까지)
      if (!landingOn) missionLanding = false;
      if (missionOn || missionLanding) pitch += MISSION_DRIFT_PITCH;
    }
    if (!missionOn) missionStep = 0;
    else if (takeoffState == 1) missionStep = 1;

    thr = constrain(thr, 0.0f, (float)THR_MAX);
    if (thr < 1.0f) yaw = 0;          // 착륙 상태에서는 요 기준 초기화

    DroneCommand c;
    c.throttle = (int)thr;
    // WASD 기울기를 부드럽게: 목표 쪽으로 초당 TILT_RATE만큼만 변화 (누를 때도, 뗄 때도)
    float stepA = TILT_RATE * dt;
    smRoll  += constrain(roll  - smRoll,  -stepA, stepA);
    smPitch += constrain(pitch - smPitch, -stepA, stepA);
    c.angleX = ROLL_SIGN  * (smRoll  + trimRoll);
    c.angleY = PITCH_SIGN * (smPitch + trimPitch);
    c.trimX = ROLL_SIGN  * trimRoll;
    c.trimY = PITCH_SIGN * trimPitch;
    c.angleZ = yaw;
    c.landing = landingOn;
    // 위아래 브레이크: 떠 있고, ↑↓에서 손 뗀 지 0.2초 지났고, 자동 이륙/착륙 중이 아닐 때
    if (m & (K_UP | K_DN)) lastUpDnMs = now;
    bool vb = ds.flying && alive && !landingOn && takeoffState == 0 && !(m & K_STOP)
              && (now - lastUpDnMs > VBRAKE_DELAY_MS);
    if (vbrakeOn && !vb && ds.flying) {
      // 브레이크가 꺼지는 순간: 브레이크가 보정하던 실제 스로틀에서 이어가기 (덜컥하지 않게)
      thr = constrain((float)ds.thrOut, 0.0f, (float)THR_MAX);
      c.throttle = (int)thr;
    }
    vbrakeOn = vb;
    c.vbrake = vb;
    // 모터 테스트는 착륙 상태 + 통신 정상 + STOP 아님 일 때만
    bool testOk = alive && c.throttle == 0 && !(m & K_STOP);
    c.testMotor = testOk ? testMotor : -1;
    c.testValue = testOk ? testValue : 0;
    setCommand(c);
  }
}

// 주변 WiFi를 검색해서 1/6/11 채널 중 가장 한산한 채널 선택
// (집 공유기와 같은 채널을 쓰면 패킷이 사라지기 쉬움)
static int pickQuietChannel() {
  if (AP_CHANNEL > 0) return AP_CHANNEL;   // 고정 채널을 지정했으면 그대로
  WiFi.mode(WIFI_STA);
  WiFi.disconnect();
  int n = WiFi.scanNetworks();
  float load[14] = {0};
  for (int i = 0; i < n; i++) {
    int ch = WiFi.channel(i);
    float w = constrain((WiFi.RSSI(i) + 100) / 10.0f, 0.5f, 7.0f);  // 가까울수록 큰 간섭
    // 2.4GHz 채널은 앞뒤 4채널까지 겹침
    for (int c = 1; c <= 13; c++) if (abs(c - ch) <= 4) load[c] += w * (1.0f - abs(c - ch) / 5.0f);
  }
  WiFi.scanDelete();
  const int cands[3] = {1, 6, 11};
  int best = 1;
  for (int c : cands) if (load[c] < load[best]) best = c;
  Serial.printf("[WiFi] 주변 AP %d개, 혼잡도 ch1=%.1f ch6=%.1f ch11=%.1f → ch%d 선택\n",
                n, load[1], load[6], load[11], best);
  return best;
}

void wifi_begin() {
  int ch = pickQuietChannel();
  WiFi.mode(WIFI_AP);
  WiFi.softAP(AP_SSID, AP_PASS, ch, 0, 2);   // 채널, SSID 숨김 안 함, 최대 접속 2대
  WiFi.setSleep(false);                       // WiFi 절전 끄기 → 응답 지연이 짧고 일정해짐
  apChannel = ch;
  Serial.printf("[WiFi] AP \"%s\" 시작 (채널 %d), http://%s\n",
                AP_SSID, ch, WiFi.softAPIP().toString().c_str());

  server.on("/", handleRoot);
  server.on("/log.csv", handleLogCsv);
  server.on("/logclear", handleLogClear);
  server.on("/levelcal", handleLevelCal);
  server.on("/gains", handleGains);
  server.on("/setgains", handleSetGains);
  server.on("/resetgains", handleResetGains);
  server.begin();

  ws.begin();
  ws.onEvent(wsEvent);
  Serial.println("[WS] 조종 WebSocket 포트 81");

  // 코어 0에서 실행 (비행 제어 loop()는 코어 1)
  xTaskCreatePinnedToCore(wifiTask, "wifiTask", 10000, NULL, 1, &wifiTaskHandle, 0);
}
