// Sortie de Serial en simulation : stdout, et chaque ligne complète recopiée dans le journal du tableau de bord.
// Le firmware n'en sait rien (aucun code ajouté sur la carte) ; les réponses CLI y figurent donc aussi.
#include "SimWorld.h"
#include <Arduino.h>

#include <cstdio>
#include <mutex>
#include <string>

static std::mutex g_line_mutex;  // plusieurs tâches (threads) écrivent sur Serial
static std::string g_line;

static void teeByte(uint8_t c) {
  if (c == '\r') return;
  if (c != '\n') {
    g_line += (char)c;
    return;
  }
  auto& w = SimWorld::instance();
  std::lock_guard<std::mutex> lock(w.mutex);
  w.pushLogLine(g_line);
  g_line.clear();
}

size_t SerialClass::write(uint8_t c) {
  return write(&c, 1);
}

size_t SerialClass::write(const uint8_t* buf, size_t len) {
  fwrite(buf, 1, len, stdout);
  if (this == &Serial) {
    std::lock_guard<std::mutex> lock(g_line_mutex);
    for (size_t i = 0; i < len; i++) teeByte(buf[i]);
  }
  return len;
}
