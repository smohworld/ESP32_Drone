// 각도 PID 제어기
#pragma once
#include <Arduino.h>

class PID {
public:
  // dCutoffHz: D항에 쓰는 각속도의 저역통과 필터 (빠른 진동에 D가 반응하지 않게)
  PID(float kp, float ki, float kd, float iLimit, float dCutoffHz = 25.0f);

  // target/angle: 목표/현재 각도(deg), rate: 현재 각속도(deg/s)
  // D항은 각속도(자이로)를 바로 사용 (D on measurement)
  // integrate=false 이면 I항을 더 쌓지 않고 유지 (이륙 전 바닥에서 쌓이는 것 방지)
  float update(float target, float angle, float rate, float dt, bool integrate = true);
  // i0: I항 시작값 (자동 트림: 지난 비행에서 쌓인 값으로 시작)
  void reset(float i0 = 0.0f);

  float kp, ki, kd;

  // 마지막 계산의 각 항 (로그용)
  float lastP = 0, lastD = 0;
  float getI() const { return integral; }

private:
  float iLimit;
  float integral;
  float dRC;          // 1 / (2π · 차단주파수)
  float rateFilt;     // 필터 거친 각속도
};
