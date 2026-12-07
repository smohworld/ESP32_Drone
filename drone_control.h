// 모터 출력 + 자세 제어 루프
#pragma once
#include <Arduino.h>

// 웹페이지 표시용 상태
struct DroneStatus {
  float roll, pitch, yaw;   // 현재 각도 (deg)
  int   motor[4];           // 모터 출력 A, B, C, D (0~1000)
  int   thrOut;             // 실제 스로틀
  int   hoverThr;           // 기억한 호버링 스로틀 (자동 이륙 기준)
  bool  levelSaved;         // 수평 보정이 저장돼 있음
  bool  levelBusy;          // 수평 보정 중
  bool  crashed;            // 너무 기울어서 자동 정지됨 (스로틀 0이 될 때까지 모터 꺼둠)
  int   crashCount;         // 자동 정지 횟수 (웹페이지 알림용)
  bool  landed;             // 자동 착륙 완료 (스로틀 0이 될 때까지 모터 꺼둠)
  bool  flying;             // 떠 있음 (스로틀 280 이상을 한 번 넘은 뒤 0이 될 때까지)
};

// 모터 PWM 초기화 (모터 정지 상태로 시작)
void drone_begin();

// 센서 읽기 → PID → 모터 출력. loop()에서 계속 호출
void drone_update();

// 현재 상태 (스레드 안전)
DroneStatus drone_getStatus();

// 수평 보정 저장 요청 (스로틀 0일 때 제어 루프에서 실행, 약 0.5초)
void drone_requestLevelCal();

// PID 값 읽기/바꾸기 (웹페이지에서 조정, ESP32에 저장)
// 순서: 롤 Kp Ki Kd, 피치 Kp Ki Kd
static const int GAIN_COUNT = 6;
void drone_getGains(float g[GAIN_COUNT]);
bool drone_setGains(const float g[GAIN_COUNT]);   // 범위 밖 값이면 false
void drone_resetGains();                           // 코드의 기본값으로
