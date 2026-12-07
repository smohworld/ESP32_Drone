#include "gy91.h"
#include "pid.h"
#include "wifi_control.h"
#include "drone_control.h"
#include "logger.h"

void setup() {
  Serial.begin(115200);

  drone_begin();                 // 모터 정지 상태로 초기화

  if (!gy91_begin()) {
    Serial.println("[GY91] 센서 응답 없음! 배선 확인");
    while (true) delay(1000);
  }

  Serial.println("영점 보정 중... 기체를 수평으로 두고 움직이지 마세요");
  delay(1000);
  gy91_calibrate(1000);
  Serial.println("보정 완료");


  wifi_begin();                  // 보정이 끝난 뒤에 조종 시작 가능
  logger_begin();               // 비행 로그 버퍼 (WiFi 다음에 남은 메모리로)
}

void loop() {
  drone_update();
}
