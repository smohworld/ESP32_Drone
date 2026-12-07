// WiFi(AP) + 브라우저 키보드(WASD) 제어
// PC/폰을 WiFi "MyDrone"에 연결 → http://192.168.4.1
//
//  W / S              : 전진 / 후진 (피치)
//  A / D              : 왼쪽 / 오른쪽 (롤)
//  ↑ / ↓ (또는 I / K) : 스로틀 올리기 / 내리기
//  Q / E              : 좌회전 / 우회전 (요)
//  Space              : 비상정지 (스로틀 0)
//  Enter              : 자동 이륙 (기억한 호버링 스로틀까지 올리고 수동 조종으로)
//                       이륙 중/비행 중에 다시 누르면 자동 착륙 (아직 안 떴으면 모터 끔)
//
// 0.5초 이상 명령이 끊기면 수평 유지 + 스로틀 서서히 감소
#pragma once
#include <Arduino.h>

struct DroneCommand {
  int   throttle;                 // 0 ~ 1000
  float angleX, angleY, angleZ;   // 목표 각도 (deg)
  int   testMotor;                // 모터 테스트: -1=없음, 0~3=A~D (스로틀 0일 때만)
  int   testValue;                // 모터 테스트 세기
  float trimX, trimY;             // 롤/피치 트림 (deg, 로그용)
  bool  landing;                  // 자동 착륙 중 (비행 중 Enter)
  bool  vbrake;                   // 위아래 브레이크 (↑↓ 안 누를 때 위아래 움직임 멈춤)
};

// AP 시작 + 웹서버 태스크 실행 (코어 0)
void wifi_begin();

// 현재 조종 명령 (스레드 안전)
DroneCommand wifi_getCommand();

