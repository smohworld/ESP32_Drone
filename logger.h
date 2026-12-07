// 비행 로그 (RAM 링버퍼). 스로틀 > 0 인 동안 100Hz로 기록
// 웹페이지에서 CSV로 다운로드 → analyze_log.py 로 그래프 분석
#pragma once
#include <Arduino.h>

struct LogEntry {
  uint32_t t;                    // ms
  int16_t  thr;                  // 스로틀
  int16_t  trimRoll, trimPitch;  // 트림 x100
  int16_t  tgtRoll, tgtPitch;    // 목표 각도 (트림 + WASD) x100
  int16_t  roll, pitch;          // 현재 각도 x100
  int16_t  rateX, rateY;         // 각속도 x10
  int16_t  pRoll, iRoll, dRoll;  // 롤 PID 각 항 x10
  int16_t  pPitch, iPitch, dPitch; // 피치 PID 각 항 x10
  uint16_t motor[4];             // 모터 A~D
};

static const int LOG_INTERVAL_MS = 10;   // 100Hz
static const int LOG_SECONDS     = 30;   // 최근 30초 보관

bool logger_begin();                     // 메모리 할당
void logger_add(const LogEntry& e);      // 제어 루프에서 호출
int  logger_count();
bool logger_get(int i, LogEntry& out);   // 0 = 가장 오래된 것
void logger_pause(bool p);               // 다운로드 중 기록 일시정지
void logger_clear();
