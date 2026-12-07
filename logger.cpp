#include "logger.h"

static LogEntry* buf = nullptr;
static int capacity = 0;
static volatile int head = 0;      // 다음에 쓸 위치
static volatile int count = 0;
static volatile bool paused = false;
static portMUX_TYPE logMux = portMUX_INITIALIZER_UNLOCKED;

bool logger_begin() {
  int want = LOG_SECONDS * 1000 / LOG_INTERVAL_MS;
  // 메모리가 부족하면 절반씩 줄여서 시도
  while (want >= 500) {
    buf = (LogEntry*)malloc(sizeof(LogEntry) * want);
    if (buf) { capacity = want; break; }
    want /= 2;
  }
  Serial.printf("[LOG] %d개 (%.1f초) 버퍼, %u bytes\n",
                capacity, capacity * LOG_INTERVAL_MS / 1000.0f,
                (unsigned)(sizeof(LogEntry) * capacity));
  return buf != nullptr;
}

void logger_add(const LogEntry& e) {
  if (!buf || paused) return;
  portENTER_CRITICAL(&logMux);
  buf[head] = e;
  head = (head + 1) % capacity;
  if (count < capacity) count++;
  portEXIT_CRITICAL(&logMux);
}

int logger_count() { return count; }

bool logger_get(int i, LogEntry& out) {
  if (!buf || i < 0 || i >= count) return false;
  portENTER_CRITICAL(&logMux);
  int start = (head - count + capacity) % capacity;
  out = buf[(start + i) % capacity];
  portEXIT_CRITICAL(&logMux);
  return true;
}

void logger_pause(bool p) { paused = p; }

void logger_clear() {
  portENTER_CRITICAL(&logMux);
  head = 0;
  count = 0;
  portEXIT_CRITICAL(&logMux);
}
