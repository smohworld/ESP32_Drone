#include "drone_control.h"
#include "gy91.h"
#include "pid.h"
#include "wifi_control.h"
#include "logger.h"
#include <Preferences.h>

// ---- 모터 ----
static const int MOTOR_PINS[4] = {23, 19, 18, 26};  // A, B, C, D
static const int MOTOR_FREQ = 5000;
static const int MOTOR_RESOLUTION = 10;             // 0 ~ 1023

// ---- PID 게인 (kp, ki, kd, 적분 제한) ----
static PID pidRoll (4.0f, 10.0f, 2.5f, 60.0f);  // X축 (좌우 기울기)
static PID pidPitch(3.5f,  8.0f, 1.0f, 60.0f);  // Y축 (앞뒤 기울기) - 느린 출렁임 줄이려고 Kp↑ Ki↓
static PID pidYaw  (4.0f, 0.0f, 4.0f, 60.0f);   // Z축 (회전)

// 이 스로틀 미만에서는 PID를 끄고 모터 4개를 같은 세기로 (바닥에서 덜컹거림 방지)
static const int PID_ACTIVE_THROTTLE = 250;
// 이 스로틀 이상일 때만 I항 누적 (드론이 거의 뜨는 값보다 조금 낮게)
static const int I_ACTIVE_THROTTLE = 280;   // 뜨는 값은 배터리에 따라 약 320~450 (완충 시 낮음)
// PID 보정량 최대치 (모터가 0↔1000으로 튀는 것 방지)
static const float BAL_MAX_RP  = 250.0f;   // 롤/피치
static const float BAL_MAX_YAW = 80.0f;    // 요 (자세 유지가 우선이라 작게)
static const float BAL_MAX_RATIO = 0.6f;   // 보정량 ≤ 스로틀 x 0.6
static const int   MOTOR_MIN = 30;         // 비행 중 모터 최저 출력 (꺼지지 않게)
// 기울기 계산에서 가속도로 바로잡는 시간(초). 비행 중엔 길게 → 공기저항 착각 방지
static const float FILTER_TAU_GROUND = 0.5f;
static const float FILTER_TAU_FLIGHT = 5.0f;

// ---- 비행 상태 ----
// 한 번 뜨면(스로틀 280 이상) 스로틀이 0이 될 때까지 자세 제어 유지
// (예전엔 내려오다 250 아래가 되면 공중에서 자세 제어가 꺼져서 착륙할 때 뒤집혔음)
static bool flying = false;

// ---- 자동 착륙 (비행 중 Enter) ----
// 가속도로 하강 속도를 재서 천천히(0.3m/s) 내려오게 스로틀 조절 → 바닥에 닿으면 모터 끔
static const float LAND_SINK     = 0.10f;   // 목표 하강 속도 (m/s) - 더 천천히 (1m 내려오는 데 약 10초, 예전 0.15)
static const float LAND_SINK_RAMP = 2.0f;   // 이 시간(초)에 걸쳐 목표 하강 속도까지 부드럽게 (예전 1초)
static const float LAND_KV       = 120.0f;  // 속도 오차 1m/s 당 스로틀 보정
static const float LAND_CORR_DN  = 30.0f;   // 기준보다 최대 이만큼만 낮춤 (확 떨어지지 않게, 예전 40)
static const float LAND_CORR_UP  = 40.0f;   // 기준보다 최대 이만큼 높임
static const float LAND_TIMEOUT  = 20.0f;   // 이 시간 안에 착지 감지가 안 되면 그냥 끔 (느려진 만큼 15→20)
static const float LAND_BUMP     = 4.0f;    // 이만큼(m/s²) 위로 튀는 충격 = 바닥에 닿음
static float accBias = 0;     // 비행 중 가속도 영점 (호버링 중에 학습)
static float landVz = 0;      // 하강 속도 (아래 vz 값을 씀)

// ---- 위아래 브레이크 (↑↓에서 손 떼면 위아래 움직임을 멈춤) ----
// 가속도로 위아래 속도를 재서 0이 되게 스로틀 보정. 높이를 직접 재는 건 아니라 몇 초 뒤엔 천천히 오르내릴 수 있음
static const float VB_KP    = 120.0f;  // 속도 1m/s 당 스로틀 보정
static const float VB_LIMIT = 60.0f;   // 보정 최대치 (±)
static const float VB_BASE_TAU = 0.5f; // 기준 스로틀이 호버링 값으로 옮겨가는 시간 (초)
static const float VB_PULL_S  = 1.0f;   // 브레이크 건 뒤 이 시간 동안만 기준을 호버링 기억값 쪽으로
static const float VB_KI      = 80.0f;  // 높이 유지: 1m/s로 1초 올라가면(=1m) 기준 스로틀 80 낮춤
static const float VB_BASE_RANGE = 80.0f; // 기준 스로틀은 호버링 기억값 ±80 안에서만 (안전)
static float vbBase = 0;
static float vbTime = 0;
static bool  vbActive = false;
static float vz = 0;          // 위아래 속도 추정 (m/s, 위 +)
static float cmdSteadyT = 0;  // 조종기 스로틀이 그대로였던 시간 (↑↓ 안 누름)
static int   prevCmdThr = -1;
static float landTime = 0, landBase = 0, landStill = 0;
static bool  landSawDescent = false;
static bool  landed = false;

static DroneStatus status = {};
static int thrOut = 0;   // 실제 스로틀

// ---- 안전: 너무 기울면 자동 정지 ----
static const float CRASH_ANGLE = 35.0f;   // 이 각도(deg)를 넘으면 (정상 비행은 10° 이내)
static const float CRASH_TIME  = 0.15f;   // 이 시간(초) 넘게 계속되면 모터 정지
static bool  crashed = false;
static float tiltTime = 0;
static int   crashCount = 0;
static volatile bool levelCalReq = false;

void drone_requestLevelCal() { levelCalReq = true; }
static portMUX_TYPE statusMux = portMUX_INITIALIZER_UNLOCKED;

// 바닥에 있을 때 공통 처리: PID 초기화
// ---- I항 기억 (이륙 직후 흐름 줄이기) ----
// 착륙할 때 롤/피치 I값을 저장 → 다음 이륙 때 그 값으로 시작 (뜨자마자 트림이 제대로 먹힘)
static const float IMEM_MIN_AIR_S = 2.0f;   // 이만큼 이상 떠 있었던 비행만 저장
static const float IMEM_MAX_ANGLE = 10.0f;  // 비행 중 이보다 크게 기울면(충돌 등) 저장 안 함
static float iMemRoll = 0, iMemPitch = 0;   // 기억한 I값
static float hoverThr = 0;                  // 기억한 호버링 스로틀 (자동 이륙 기준, 0 = 아직 모름)
static float airTime = 0;
static float thrSum = 0;                    // 스로틀이 일정했던 구간의 스로틀 x 시간 합 (평균 = 호버링 값)
static float steadyAir = 0;                 // 스로틀이 일정했던 시간 (↑↓ 안 누른 구간)

static float lastIRoll = 0, lastIPitch = 0;
static bool  flightBad = false;

static void iMemLoad() {
  Preferences pr;
  pr.begin("drone", true);
  iMemRoll  = pr.getFloat("iR", 0);
  iMemPitch = pr.getFloat("iP", 0);
  hoverThr  = pr.getFloat("hov", 0);
  pr.end();
  Serial.printf("[호버] 기억된 스로틀 %.0f\n", hoverThr);
  Serial.printf("[I기억] 롤 %.1f, 피치 %.1f\n", iMemRoll, iMemPitch);
}

static void iMemSave() {
  Preferences pr;
  pr.begin("drone", false);
  pr.putFloat("iR", iMemRoll);
  pr.putFloat("iP", iMemPitch);
  pr.putFloat("hov", hoverThr);
  pr.end();
}

// 착륙했을 때: 정상 비행이었으면 이번 I값을 기억 (지난 값과 반반 섞음)
static void endFlight() {
  if (airTime >= IMEM_MIN_AIR_S && !flightBad) {
    iMemRoll  = 0.5f * iMemRoll  + 0.5f * lastIRoll;
    iMemPitch = 0.5f * iMemPitch + 0.5f * lastIPitch;
    if (steadyAir >= 1.0f) {                  // 스로틀을 1초 이상 그대로 둔 구간이 있을 때만
      float avgThr = thrSum / steadyAir;      // ↑↓ 안 누르고 떠 있던 스로틀 평균
      hoverThr = (hoverThr > 0) ? 0.5f * hoverThr + 0.5f * avgThr : avgThr;
    }
    iMemSave();
    Serial.printf("[호버] 저장: %.0f\n", hoverThr);
    Serial.printf("[I기억] 저장 (비행 %.1f초): 롤 %.1f, 피치 %.1f\n", airTime, iMemRoll, iMemPitch);
  }
  airTime = 0;
  thrSum = 0;
  steadyAir = 0;
  flightBad = false;
}

static void onGround() {
  if (airTime > 0) endFlight();
  gy91_setFilterTau(FILTER_TAU_GROUND);
  gy91_resetYaw();
  pidRoll.reset(iMemRoll);     // 기억한 I값으로 시작
  pidPitch.reset(iMemPitch);
  pidYaw.reset();
}

#if defined(ESP_ARDUINO_VERSION_MAJOR) && ESP_ARDUINO_VERSION_MAJOR >= 3
  #define MOTOR_WRITE(i, v) ledcWrite(MOTOR_PINS[i], (v))
#else
  #define MOTOR_WRITE(i, v) ledcWrite((i), (v))   // 채널 번호 = 모터 번호
#endif

static int motorOut[4] = {0, 0, 0, 0};

static void motorsWrite(int a, int b, int c, int d) {
  motorOut[0] = constrain(a, 0, 1000);
  motorOut[1] = constrain(b, 0, 1000);
  motorOut[2] = constrain(c, 0, 1000);
  motorOut[3] = constrain(d, 0, 1000);
  for (int i = 0; i < 4; i++) MOTOR_WRITE(i, motorOut[i]);
}

static void saveStatus(const ImuData& imu) {
  portENTER_CRITICAL(&statusMux);
  status.roll  = imu.angleX;
  status.pitch = imu.angleY;
  status.yaw   = imu.angleZ;
  for (int i = 0; i < 4; i++) status.motor[i] = motorOut[i];
  status.hoverThr = (int)hoverThr;
  status.thrOut = thrOut;
  status.levelSaved = gy91_levelSaved();
  status.levelBusy  = levelCalReq;
  status.crashed    = crashed;
  status.crashCount = crashCount;
  status.landed     = landed;
  status.flying     = flying;
  portEXIT_CRITICAL(&statusMux);
}

DroneStatus drone_getStatus() {
  portENTER_CRITICAL(&statusMux);
  DroneStatus s = status;
  portEXIT_CRITICAL(&statusMux);
  return s;
}

// ---- PID 값 웹 조정 ----
// 기본값 = 위의 pidRoll / pidPitch 선언 값 (웹에서 바꾸면 ESP32에 저장돼서 그 값이 우선)
static const float DEF_GAINS[GAIN_COUNT] = {4.0f, 10.0f, 2.5f,   3.5f, 8.0f, 1.0f};
static const float GAIN_MAX[GAIN_COUNT]  = {15, 40, 10,  15, 40, 10};   // 안전 범위
static PID* const GAIN_PID[2] = {&pidRoll, &pidPitch};
static const char* GAIN_KEY = "gains6";

void drone_getGains(float g[GAIN_COUNT]) {
  for (int i = 0; i < 2; i++) {
    g[i * 3]     = GAIN_PID[i]->kp;
    g[i * 3 + 1] = GAIN_PID[i]->ki;
    g[i * 3 + 2] = GAIN_PID[i]->kd;
  }
}

static void applyGains(const float g[GAIN_COUNT]) {
  for (int i = 0; i < 2; i++) {
    GAIN_PID[i]->kp = g[i * 3];
    GAIN_PID[i]->ki = g[i * 3 + 1];
    GAIN_PID[i]->kd = g[i * 3 + 2];
  }
}

bool drone_setGains(const float g[GAIN_COUNT]) {
  for (int i = 0; i < GAIN_COUNT; i++)
    if (isnan(g[i]) || g[i] < 0 || g[i] > GAIN_MAX[i]) return false;
  applyGains(g);
  Preferences pr;
  pr.begin("drone", false);
  pr.putBytes(GAIN_KEY, g, sizeof(float) * GAIN_COUNT);
  pr.end();
  Serial.printf("[PID] 저장: 롤 %.2f/%.2f/%.2f 피치 %.2f/%.2f/%.2f\n",
                g[0], g[1], g[2], g[3], g[4], g[5]);
  return true;
}

void drone_resetGains() {
  applyGains(DEF_GAINS);
  Preferences pr;
  pr.begin("drone", false);
  pr.remove(GAIN_KEY);
  pr.end();
  Serial.println("[PID] 기본값으로 되돌림");
}

static void loadGains() {
  float g[GAIN_COUNT];
  Preferences pr;
  pr.begin("drone", true);
  size_t n = pr.getBytes(GAIN_KEY, g, sizeof(g));
  pr.end();
  if (n == sizeof(g)) {
    bool ok = true;
    for (int i = 0; i < GAIN_COUNT; i++) if (isnan(g[i]) || g[i] < 0 || g[i] > GAIN_MAX[i]) ok = false;
    if (ok) { applyGains(g); Serial.println("[PID] 저장된 값 사용"); return; }
  }
  Serial.println("[PID] 코드 기본값 사용");
}

void drone_begin() {
  for (int i = 0; i < 4; i++) {
#if defined(ESP_ARDUINO_VERSION_MAJOR) && ESP_ARDUINO_VERSION_MAJOR >= 3
    ledcAttach(MOTOR_PINS[i], MOTOR_FREQ, MOTOR_RESOLUTION);
#else
    ledcSetup(i, MOTOR_FREQ, MOTOR_RESOLUTION);
    ledcAttachPin(MOTOR_PINS[i], i);
#endif
  }
  motorsWrite(0, 0, 0, 0);
  iMemLoad();
  loadGains();
}

void drone_update() {
  static unsigned long tPrev = micros();
  unsigned long now = micros();
  float dt = (now - tPrev) / 1000000.0f;
  tPrev = now;
  if (dt <= 0 || dt > 0.05f) dt = 0.002f;   // 비정상 dt 방지

  ImuData imu;
  gy91_update(dt, imu);

  DroneCommand cmd = wifi_getCommand();

  thrOut = cmd.throttle;
  if (thrOut >= I_ACTIVE_THROTTLE) flying = true;
  if (thrOut == 0) flying = false;

  // 조종기 스로틀이 그대로인 시간 (↑↓ 안 누름)
  if (cmd.throttle == prevCmdThr) cmdSteadyT += dt; else cmdSteadyT = 0;
  prevCmdThr = cmd.throttle;

  // 위아래 속도 추정: 가속도 적분 (오차가 쌓이지 않게 3초에 걸쳐 조금씩 0으로)
  if (flying) vz = (vz + (imu.accUp - accBias) * dt) * (1.0f - dt / 3.0f);
  else vz = 0;

  // 자동 착륙: 끝나면 조종기 스로틀이 0이 될 때까지 모터 꺼둠
  if (landed) {
    if (cmd.throttle == 0) landed = false;
    else {
      flying = false;
      onGround();
      motorsWrite(0, 0, 0, 0);
      saveStatus(imu);
      return;
    }
  }
  if (cmd.landing && flying) {
    if (landTime == 0) {          // 착륙 시작
      landBase = cmd.throttle;     // 지금 떠 있는 스로틀에서 시작 (호버 기억값보다 지금 상태가 더 정확)
      landSawDescent = false;
      landStill = 0;
    }
    landTime += dt;
    float a = imu.accUp - accBias;
    landVz = vz;
    float sink = LAND_SINK * min(landTime / LAND_SINK_RAMP, 1.0f);   // 부드럽게 목표 하강 속도로
    float corr = constrain(LAND_KV * (-sink - landVz), -LAND_CORR_DN, LAND_CORR_UP);
    thrOut = (int)(landBase + corr);
    // 하강 속도가 느려졌으니 "내려오는 중" 기준도 목표 속도에 맞춤 (-0.15 고정이면 0.10으로는 감지가 안 됨)
    if (landVz < -LAND_SINK * 0.7f) landSawDescent = true;
    // 착지 판단: 위로 튀는 충격, 또는 내려오다가 멈춰서 스로틀을 올려도 안 움직임
    if (landSawDescent && landVz > -0.03f && corr > LAND_CORR_UP * 0.7f) landStill += dt; else landStill = 0;
    bool touch = (landTime > 0.5f && a > LAND_BUMP) || landStill > 0.25f || landTime > LAND_TIMEOUT;
    if (touch) {
      landed = true;
      landTime = 0;
      Serial.printf("[착륙] 완료 (하강속도 %.2f m/s)\n", landVz);
      flying = false;
      onGround();
      motorsWrite(0, 0, 0, 0);
      saveStatus(imu);
      return;
    }
  } else {
    landTime = 0;
    // 위아래 브레이크
    if (cmd.vbrake && flying) {
      // 기준 스로틀을 0.5초에 걸쳐 기억한 호버링 값으로 (손 뗄 때 스로틀이 높았어도 계속 올라가지 않게)
      if (!vbActive) { vbBase = cmd.throttle; vbActive = true; vbTime = 0; }
      vbTime += dt;
      // 처음 잠깐만 기억한 호버링 값 쪽으로 (그 뒤에도 계속 끌어당기면 기억값이 틀렸을 때 계속 오르내림)
      if (hoverThr > 0 && vbTime < VB_PULL_S) vbBase += (hoverThr - vbBase) * (dt / (VB_BASE_TAU + dt));
      // 올라가는 중이면 기준을 조금씩 낮추고, 내려가는 중이면 높임
      // → 올라간 만큼 다시 내려와서, 브레이크를 건 높이 근처를 유지 (속도를 적분 = 움직인 높이)
      vbBase -= VB_KI * vz * dt;
      if (hoverThr > 0) vbBase = constrain(vbBase, hoverThr - VB_BASE_RANGE, hoverThr + VB_BASE_RANGE);
      // + 위아래 속도에 반대로 보정 (브레이크)
      float corr = constrain(VB_KP * (0.0f - vz), -VB_LIMIT, VB_LIMIT);
      thrOut = constrain((int)(vbBase + corr), 1, 1000);
    } else {
      vbActive = false;
    }
    // 떠 있고 ↑↓를 1초 넘게 안 눌렀을 때 가속도 영점을 천천히 학습 (위아래 속도 계산 기준)
    if (flying && cmdSteadyT > 1.0f) accBias += (imu.accUp - accBias) * (dt / (5.0f + dt));
  }

  // 안전: 너무 기울면 정지. 조종기에서 스로틀이 0으로 돌아올 때까지 모터를 꺼 둠
  if (crashed) {
    if (cmd.throttle == 0) crashed = false;
    else {
      onGround();
      motorsWrite(0, 0, 0, 0);
      saveStatus(imu);
      return;
    }
  }
  if ((thrOut >= PID_ACTIVE_THROTTLE || flying) &&
      (fabsf(imu.angleX) > CRASH_ANGLE || fabsf(imu.angleY) > CRASH_ANGLE)) tiltTime += dt;
  else tiltTime = 0;
  if (tiltTime > CRASH_TIME) {
    crashed = true;
    crashCount++;
    tiltTime = 0;
    Serial.printf("[안전] 기울기 롤 %.0f° 피치 %.0f° → 모터 정지\n", imu.angleX, imu.angleY);
    onGround();
    motorsWrite(0, 0, 0, 0);
    saveStatus(imu);
    return;
  }

  // 착륙(스로틀 0): PID 정지. 롤/피치 각도는 계속 계산 (화면 표시용)
  if (thrOut == 0) {
    onGround();

    // 수평 보정 저장 (요청이 있을 때, 모터 정지 상태에서만)
    if (levelCalReq) {
      motorsWrite(0, 0, 0, 0);
      gy91_saveLevel(500);
      iMemRoll = iMemPitch = 0;   // 수평 기준이 바뀌었으니 기억한 I값도 초기화
      iMemSave();
      levelCalReq = false;
      tPrev = micros();   // 보정하느라 멈춘 시간이 dt에 들어가지 않게
      return;
    }

    // 모터 테스트: 선택한 모터 하나만 돌림
    int v[4] = {0, 0, 0, 0};
    if (cmd.testMotor >= 0 && cmd.testMotor < 4) v[cmd.testMotor] = cmd.testValue;
    motorsWrite(v[0], v[1], v[2], v[3]);
    saveStatus(imu);
    return;
  }

  float balX = 0, balY = 0, balZ = 0; 

  if (thrOut < PID_ACTIVE_THROTTLE && !flying) {
    // 낮은 스로틀(이륙 전 바닥): PID 끄고 모터 4개 같은 세기
    onGround();
  } else {
    gy91_setFilterTau(FILTER_TAU_FLIGHT);
    bool airborne = thrOut >= I_ACTIVE_THROTTLE;
    if (airborne) {
      airTime += dt;
      // 호버링 값 학습: 위아래로 거의 안 움직일 때만 (올라가던 스로틀을 배우면 다음 비행에 더 올라감)
      if (cmdSteadyT > 0.3f && !cmd.landing && fabsf(vz) < 0.1f) { thrSum += thrOut * dt; steadyAir += dt; }
      if (fabsf(imu.angleX) > IMEM_MAX_ANGLE || fabsf(imu.angleY) > IMEM_MAX_ANGLE) flightBad = true;
      else { lastIRoll = pidRoll.getI(); lastIPitch = pidPitch.getI(); }
    }

    balX = pidRoll .update(cmd.angleX, imu.angleX, imu.rateX, dt, airborne);
    balY = pidPitch.update(cmd.angleY, imu.angleY, imu.rateY, dt, airborne);
    balZ = pidYaw  .update(cmd.angleZ, imu.angleZ, imu.rateZ, dt, airborne);
    float limRP = min(BAL_MAX_RP, thrOut * BAL_MAX_RATIO);
    balX = constrain(balX, -limRP, limRP);
    balY = constrain(balY, -limRP, limRP);
    balZ = constrain(balZ, -BAL_MAX_YAW, BAL_MAX_YAW);
  }

  // 모터 믹싱
  float thr = thrOut;
  float m[4] = {
    thr + balX - balY + balZ,   // A
    thr - balX - balY - balZ,   // B
    thr - balX + balY + balZ,   // C
    thr + balX + balY - balZ,   // D
  };

  // 포화 처리: 어떤 모터가 최저치 아래로 계산되면 4개를 함께 올림
  // (모터 간 차이 = 자세 보정은 유지하고, 모터가 꺼지는 것을 막음)
  if (thrOut >= PID_ACTIVE_THROTTLE || flying) {
    float lo = min(min(m[0], m[1]), min(m[2], m[3]));
    float hi = max(max(m[0], m[1]), max(m[2], m[3]));
    float shift = 0;
    if (lo < MOTOR_MIN) shift = MOTOR_MIN - lo;
    if (hi + shift > 1000) shift = 1000 - hi;   // 위로도 넘치면 위 기준으로
    for (int i = 0; i < 4; i++) m[i] += shift;
  }

  motorsWrite((int)m[0], (int)m[1], (int)m[2], (int)m[3]);
  saveStatus(imu);

  // 비행 로그 (100Hz)
  static unsigned long lastLogMs = 0;
  unsigned long nowMs = millis();
  if (nowMs - lastLogMs >= LOG_INTERVAL_MS) {
    lastLogMs = nowMs;
    LogEntry e;
    auto c16 = [](float v) { return (int16_t)constrain(v, -32000.0f, 32000.0f); };
    e.t         = nowMs;
    e.thr       = thrOut;
    e.trimRoll  = c16(cmd.trimX * 100);
    e.trimPitch = c16(cmd.trimY * 100);
    e.tgtRoll   = c16(cmd.angleX * 100);
    e.tgtPitch  = c16(cmd.angleY * 100);
    e.roll      = c16(imu.angleX * 100);
    e.pitch     = c16(imu.angleY * 100);
    e.rateX     = c16(imu.rateX * 10);
    e.rateY     = c16(imu.rateY * 10);
    e.pRoll     = c16(pidRoll.lastP * 10);
    e.iRoll     = c16(pidRoll.getI() * 10);
    e.dRoll     = c16(pidRoll.lastD * 10);
    e.pPitch    = c16(pidPitch.lastP * 10);
    e.iPitch    = c16(pidPitch.getI() * 10);
    e.dPitch    = c16(pidPitch.lastD * 10);
    for (int i = 0; i < 4; i++) e.motor[i] = motorOut[i];
    logger_add(e);
  }
}
