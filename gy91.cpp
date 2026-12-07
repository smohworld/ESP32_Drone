#include "gy91.h"
#include <Wire.h>
#include <Preferences.h>

static const uint8_t MPU_ADDR = 0x68;   // AD0 = LOW
static const float GYRO_LSB_PER_DPS = 32.8f;    // ±1000 dps
static const float ACC_LSB_PER_G    = 16384.0f; // ±2 g
// 상보필터 시간상수(초): 가속도로 기울기를 바로잡는 데 걸리는 시간
// 작을수록 가속도를 많이 믿음 → 모터 진동이 각도 노이즈로 들어옴
// (예전 ALPHA 0.96을 1kHz로 돌리면 약 0.025초 → 너무 작았음)
// 바닥: 0.5초 (가속도가 정확)  /  비행 중: 5초 (가속도가 공기저항을 기울기로 착각 → 거의 자이로만 믿음)
static float filterTau = 0.5f;
// 가속도 크기가 1g에서 이만큼 벗어나면 그 순간 가속도 보정을 끔 (진동/기동 중)
static const float ACC_REJECT_G = 0.25f;
static const float RAD2DEG = 180.0f / PI;

static float acXOff = 0, acYOff = 0, acZOff = 0;
static float gyXOff = 0, gyYOff = 0, gyZOff = 0;
static float cmAngleX = 0, cmAngleY = 0, gyAngleZ = 0;

static void writeReg(uint8_t reg, uint8_t val) {
  Wire.beginTransmission(MPU_ADDR);
  Wire.write(reg);
  Wire.write(val);
  Wire.endTransmission(true);
}

static void readRaw(int16_t& ax, int16_t& ay, int16_t& az,
                    int16_t& gx, int16_t& gy, int16_t& gz) {
  Wire.beginTransmission(MPU_ADDR);
  Wire.write(0x3B);
  Wire.endTransmission(false);
  Wire.requestFrom((uint16_t)MPU_ADDR, (uint8_t)14, true);

  uint8_t b[14];
  for (int i = 0; i < 14; i++) b[i] = Wire.read();

  ax = (int16_t)(b[0] << 8 | b[1]);
  ay = (int16_t)(b[2] << 8 | b[3]);
  az = (int16_t)(b[4] << 8 | b[5]);
  // b[6], b[7] = 온도 (미사용)
  gx = (int16_t)(b[8] << 8 | b[9]);
  gy = (int16_t)(b[10] << 8 | b[11]);
  gz = (int16_t)(b[12] << 8 | b[13]);
}

bool gy91_begin() {
  Wire.begin();
  Wire.setClock(400000);

  writeReg(0x6B, 0x00);  // PWR_MGMT_1: 슬립 해제
  delay(100);
  writeReg(0x1A, 0x02);  // CONFIG      : 자이로 저역통과 필터 92Hz (모터 진동 노이즈 감소)
  writeReg(0x1B, 0x10);  // GYRO_CONFIG : ±1000 dps (±250은 진동 시 한계에 붙음)
  writeReg(0x1C, 0x00);  // ACCEL_CONFIG: ±2 g
  writeReg(0x1D, 0x02);  // ACCEL_CONFIG2: 가속도 저역통과 필터 99Hz (MPU9250)

  // WHO_AM_I 확인 (MPU9250=0x71, MPU9255=0x73, MPU6500=0x70)
  Wire.beginTransmission(MPU_ADDR);
  Wire.write(0x75);
  if (Wire.endTransmission(false) != 0) return false;
  Wire.requestFrom((uint16_t)MPU_ADDR, (uint8_t)1, true);
  if (!Wire.available()) return false;
  uint8_t who = Wire.read();
  Serial.printf("[GY91] WHO_AM_I = 0x%02X\n", who);
  return true;
}

// 센서 값 평균 (ax, ay, az, gx, gy, gz)
static void readAverage(int samples, float avg[6]) {
  int32_t s[6] = {0, 0, 0, 0, 0, 0};
  for (int i = 0; i < samples; i++) {
    int16_t v[6];
    readRaw(v[0], v[1], v[2], v[3], v[4], v[5]);
    for (int k = 0; k < 6; k++) s[k] += v[k];
    delay(1);
  }
  for (int k = 0; k < 6; k++) avg[k] = (float)s[k] / samples;
}

// 가속도 값으로 기울기 계산 (영점 보정 반영)
static void accelTilt(float ax, float ay, float az, float& tiltX, float& tiltY) {
  float x = ax - acXOff, y = ay - acYOff, z = az - acZOff + ACC_LSB_PER_G;
  tiltX = atanf(y / sqrtf(x * x + z * z)) * RAD2DEG;
  tiltY = atanf(-x / sqrtf(y * y + z * z)) * RAD2DEG;
}

static bool levelSaved = false;

void gy91_calibrate(int samples) {
  float avg[6];
  readAverage(samples, avg);

  // 자이로 영점: 가만히만 있으면 됨 (기울어져 있어도 OK)
  gyXOff = avg[3];
  gyYOff = avg[4];
  gyZOff = avg[5];

  // 수평 기준: 저장된 값이 있으면 사용, 없으면 지금 자세를 수평으로
  Preferences pr;
  pr.begin("drone", true);
  float sx = pr.getFloat("axo", NAN), sy = pr.getFloat("ayo", NAN), sz = pr.getFloat("azo", NAN);
  pr.end();
  levelSaved = !isnan(sx) && !isnan(sy) && !isnan(sz);
  if (levelSaved) {
    acXOff = sx; acYOff = sy; acZOff = sz;
  } else {
    acXOff = avg[0]; acYOff = avg[1]; acZOff = avg[2];
  }

  // 시작 각도 = 지금 실제 기울기 (저장된 수평 기준 대비)
  accelTilt(avg[0], avg[1], avg[2], cmAngleX, cmAngleY);
  gyAngleZ = 0;

  Serial.printf("[GY91] gyro offset: %.1f %.1f %.1f\n", gyXOff, gyYOff, gyZOff);
  Serial.printf("[GY91] 수평 기준: %s, 지금 기울기 롤 %.2f° 피치 %.2f°\n",
                levelSaved ? "저장된 값" : "켤 때 자세 (저장 안 됨)", cmAngleX, cmAngleY);
}

bool gy91_saveLevel(int samples) {
  float avg[6];
  readAverage(samples, avg);
  acXOff = avg[0]; acYOff = avg[1]; acZOff = avg[2];
  gyXOff = avg[3]; gyYOff = avg[4]; gyZOff = avg[5];   // 가만히 있으니 자이로 영점도 같이 갱신

  Preferences pr;
  pr.begin("drone", false);
  bool ok = pr.putFloat("axo", acXOff) && pr.putFloat("ayo", acYOff) && pr.putFloat("azo", acZOff);
  pr.end();
  levelSaved = ok;
  gy91_resetAngles();
  Serial.printf("[GY91] 수평 보정 저장 %s (%.1f, %.1f, %.1f)\n", ok ? "완료" : "실패", acXOff, acYOff, acZOff);
  return ok;
}

bool gy91_levelSaved() { return levelSaved; }

void gy91_resetAngles() {
  cmAngleX = cmAngleY = gyAngleZ = 0;
}

void gy91_setFilterTau(float tau) {
  filterTau = tau;
}

void gy91_resetYaw() {
  gyAngleZ = 0;
}

void gy91_update(float dt, ImuData& out) {
  int16_t ax, ay, az, gx, gy, gz;
  readRaw(ax, ay, az, gx, gy, gz);

  // 영점 보정 (Z축은 중력 1g 유지)
  float acX = ax - acXOff;
  float acY = ay - acYOff;
  float acZ = az - acZOff + ACC_LSB_PER_G;

  float rateX = (gx - gyXOff) / GYRO_LSB_PER_DPS;
  float rateY = (gy - gyYOff) / GYRO_LSB_PER_DPS;
  float rateZ = (gz - gyZOff) / GYRO_LSB_PER_DPS;

  // 가속도로 구한 기울기
  float acAngleX = atanf(acY / sqrtf(acX * acX + acZ * acZ)) * RAD2DEG;
  float acAngleY = atanf(-acX / sqrtf(acY * acY + acZ * acZ)) * RAD2DEG;

  // 가속도 신뢰도: 크기가 1g에 가까울수록 1, 많이 벗어나면 0
  float accMag = sqrtf(acX * acX + acY * acY + acZ * acZ) / ACC_LSB_PER_G;
  float trust = 1.0f - fabsf(accMag - 1.0f) / ACC_REJECT_G;
  trust = constrain(trust, 0.0f, 1.0f);

  // 상보필터: 자이로로 따라가고, 가속도로 천천히 바로잡음
  float k = dt / (filterTau + dt) * trust;
  cmAngleX = (1.0f - k) * (cmAngleX + rateX * dt) + k * acAngleX;
  cmAngleY = (1.0f - k) * (cmAngleY + rateY * dt) + k * acAngleY;
  gyAngleZ += rateZ * dt;   // 요는 자이로 적분만 (지자기 미사용)

  out.angleX = cmAngleX;
  out.angleY = cmAngleY;
  out.angleZ = gyAngleZ;
  out.rateX = rateX;
  out.rateY = rateY;
  out.rateZ = rateZ;

  // 위쪽 방향 가속도: 측정 가속도를 현재 기울기로 수직축에 투영
  float r = cmAngleX / RAD2DEG, p = cmAngleY / RAD2DEG;
  float gxg = acX / ACC_LSB_PER_G, gyg = acY / ACC_LSB_PER_G, gzg = acZ / ACC_LSB_PER_G;
  float upG = -gxg * sinf(p) + gyg * sinf(r) * cosf(p) + gzg * cosf(r) * cosf(p);
  out.accUp = (upG - 1.0f) * 9.81f;
}
