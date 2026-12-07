// GY-91 (MPU6500/9250 + BMP280) - 자이로/가속도만 사용 (기압센서는 오차가 커서 안 씀)
#pragma once
#include <Arduino.h>

struct ImuData {
  float angleX, angleY, angleZ;  // 각도 (deg)  X=롤, Y=피치, Z=요
  float rateX, rateY, rateZ;     // 각속도 (deg/s)
  float accUp;                   // 위쪽 방향 가속도 (m/s², 중력 제외) - 자동 착륙용
};

// I2C 시작 + MPU 깨우기. 센서 응답이 없으면 false
bool gy91_begin();

// 켤 때 영점 보정 (blocking). 움직이지 않게만 두면 됨
//  - 자이로 영점은 매번 측정
//  - 수평 기준은 저장된 값(gy91_saveLevel)이 있으면 그걸 쓰고, 없으면 지금 자세를 수평으로
void gy91_calibrate(int samples = 1000);

// 수평 보정 저장: 확실히 평평한 곳에 두고 호출 → 수평 기준을 ESP32에 저장 (blocking)
bool gy91_saveLevel(int samples = 500);
bool gy91_levelSaved();

// 센서 읽고 상보필터로 각도 계산
void gy91_update(float dt, ImuData& out);

// 각도 추정값을 0으로 초기화
void gy91_resetAngles();

// 요(회전) 각도만 0으로 초기화 (착륙 상태에서 사용)
void gy91_resetYaw();

// 상보필터 시간상수(초) 변경: 바닥 0.5, 비행 중 5 (drone_control에서 설정)
void gy91_setFilterTau(float tau);
