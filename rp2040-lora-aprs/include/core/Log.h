#pragma once

#include <Arduino.h>
#include <time.h>

enum LogLevel : uint8_t {
  LOG_NONE  = 0,
  LOG_ERROR = 1,
  LOG_WARN  = 2,
  LOG_INFO  = 3,
  LOG_DEBUG = 4,
  LOG_TRACE = 5
};

extern LogLevel g_log_level;
inline time_t currentTime = 0;

inline const char* logLevelPrefix(LogLevel lvl) {
  switch (lvl) {
    case LOG_ERROR: return "E";
    case LOG_WARN:  return "W";
    case LOG_INFO:  return "I";
    case LOG_DEBUG: return "D";
    case LOG_TRACE: return "T";
    default:        return "?";
  }
}

// Basé sur millis() et non l'heure RTC : dépendre de rtc_clock créerait un cycle d'include (Log.h est inclus partout, y compris par le code RTC).
// Tampon fourni par l'appelant et gmtime_r : réentrant (plusieurs tâches sur 2 cœurs).
inline const char* logUptime(char* buf, size_t len) {
  tm tmv;
  gmtime_r(&currentTime, &tmv);
  const auto n = strftime(buf, len, "%Y-%m-%dT%H:%M:%S", &tmv);
  const unsigned long ms = millis();
  const unsigned int hh = ms / 3600000UL;
  const unsigned int mm = (ms / 60000UL) % 60;
  const unsigned int ss = (ms / 1000UL) % 60;
  snprintf(buf + n, len - n, " up %02u:%02u:%02u", hh, mm, ss);
  return buf;
}

#ifdef NATIVE_BUILD
void nativeLogTee(const char* prefix, const char* uptime, const char* tag, const char* fmt, ...);
#define NATIVE_LOG_TEE(lvl, tag, fmt, ...) nativeLogTee(logLevelPrefix(lvl), logUptime(_ts, sizeof(_ts)), tag, fmt, ##__VA_ARGS__);
#else
#define NATIVE_LOG_TEE(lvl, tag, fmt, ...)
#endif

#define LOG_MSG(lvl, tag, fmt, ...) \
  do { \
    if ((lvl) <= g_log_level) { \
      char _ts[32]; \
      Serial.printf("%s [%s] [%-8s] " fmt "\n", logLevelPrefix(lvl), logUptime(_ts, sizeof(_ts)), tag, ##__VA_ARGS__); \
      NATIVE_LOG_TEE(lvl, tag, fmt, ##__VA_ARGS__) \
    } \
  } while(0)

#define LOG_E(tag, fmt, ...) LOG_MSG(LOG_ERROR, tag, fmt, ##__VA_ARGS__)
#define LOG_W(tag, fmt, ...) LOG_MSG(LOG_WARN,  tag, fmt, ##__VA_ARGS__)
#define LOG_I(tag, fmt, ...) LOG_MSG(LOG_INFO,  tag, fmt, ##__VA_ARGS__)
#define LOG_D(tag, fmt, ...) LOG_MSG(LOG_DEBUG, tag, fmt, ##__VA_ARGS__)
#define LOG_T(tag, fmt, ...) LOG_MSG(LOG_TRACE, tag, fmt, ##__VA_ARGS__)

inline LogLevel parseLogLevel(const char* s) {
  if (strcmp(s, "error") == 0 || strcmp(s, "1") == 0) {
    return LOG_ERROR;
  }
  if (strcmp(s, "warn") == 0 || strcmp(s, "2") == 0) {
    return LOG_WARN;
  }
  if (strcmp(s, "info") == 0 || strcmp(s, "3") == 0) {
    return LOG_INFO;
  }
  if (strcmp(s, "debug") == 0 || strcmp(s, "4") == 0) {
    return LOG_DEBUG;
  }
  if (strcmp(s, "trace") == 0 || strcmp(s, "5") == 0) {
    return LOG_TRACE;
  }
  if (strcmp(s, "none") == 0 || strcmp(s, "0") == 0) {
    return LOG_NONE;
  }
  return LOG_INFO;
}

inline const char* logLevelName(LogLevel lvl) {
  switch (lvl) {
    case LOG_NONE:  return "none";
    case LOG_ERROR: return "error";
    case LOG_WARN:  return "warn";
    case LOG_INFO:  return "info";
    case LOG_DEBUG: return "debug";
    case LOG_TRACE: return "trace";
    default:        return "?";
  }
}
