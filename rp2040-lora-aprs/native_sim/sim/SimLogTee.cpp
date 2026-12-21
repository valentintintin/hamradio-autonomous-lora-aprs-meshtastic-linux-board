#include "SimWorld.h"

#include <cstdarg>
#include <cstdio>
#include <string>

void logTee(const char* prefix, const char* uptime, const char* tag, const char* fmt, ...) {
  char msg[256];
  va_list args;
  va_start(args, fmt);
  vsnprintf(msg, sizeof(msg), fmt, args);
  va_end(args);

  char line[300];
  snprintf(line, sizeof(line), "%s [%s] [%-8s] %s", prefix, uptime, tag, msg);

  auto& w = SimWorld::instance();
  std::lock_guard<std::mutex> lock(w.mutex);
  w.pushLogLine(line);
}
