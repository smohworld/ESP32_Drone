#include "pid.h"

PID::PID(float kp, float ki, float kd, float iLimit, float dCutoffHz)
  : kp(kp), ki(ki), kd(kd), iLimit(iLimit), integral(0),
    dRC(1.0f / (2.0f * PI * dCutoffHz)), rateFilt(0) {}

float PID::update(float target, float angle, float rate, float dt, bool integrate) {
  float error = target - angle;            // 오차 = 목표 - 현재

  // P: 지금 오차에 비례
  float p = kp * error;

  // I: 오차를 시간에 따라 누적 → 계속 남는 오차(모터 힘 차이 등)를 없앰
  if (integrate) {
    integral += ki * error * dt;
    integral = constrain(integral, -iLimit, iLimit);  // 너무 커지지 않게 제한
  }

  // D: 회전 속도에 반대로 → 흔들림/오버슈트 억제
  // 모터 진동 같은 빠른 떨림은 걸러낸 각속도를 사용
  float a = dt / (dRC + dt);
  rateFilt += a * (rate - rateFilt);
  float d = -kd * rateFilt;

  lastP = p;
  lastD = d;
  return p + integral + d;
}

void PID::reset(float i0) {
  integral = constrain(i0, -iLimit, iLimit);
  rateFilt = 0;
  lastP = lastD = 0;
}
