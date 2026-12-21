#include "config/SettingsCodec.h"
#include "config/SettingsRegistry.h"
#include "core/Log.h"
#include "core/StringPrint.h"
#include <LittleFS.h>
#include <memory>

#define SETTINGS_FILE "/settings.txt"
#define SETTINGS_TMP  "/settings.tmp"

// Registre à part (~4 Ko, le temps de l'opération) sur la struct traitée : le registre global de la CLI
// reste pointé sur `settings`.
int settingsToText(const Settings& s, char* buf, size_t cap) {
  std::unique_ptr<SettingsRegistry> reg(new SettingsRegistry);
  reg->init(const_cast<Settings&>(s));  // writeText ne fait que lire
  StringPrint out(buf, cap);
  return reg->writeText(out) ? (int)strlen(buf) : -1;
}

bool settingsFromText(Settings& s, char* text) {
  std::unique_ptr<SettingsRegistry> reg(new SettingsRegistry);
  getDefaultSettings(s);
  reg->init(s);
  int applied = 0;
  const bool empty = text[0] == '\0';
  char* save = nullptr;
  for (char* line = strtok_r(text, "\n", &save); line; line = strtok_r(nullptr, "\n", &save)) {
    if (reg->applyLine(line)) {
      applied++;
    } else if (line[0] != '\0') {
      LOG_W("CONFIG", "Ligne ignorée : %s", line);
    }
  }
  return applied > 0 || empty;
}

bool settingsLoadFromLittleFS(Settings& s) {
  File f = LittleFS.open(SETTINGS_FILE, "r");
  if (!f) {
    return false;
  }
  const size_t size = f.size();
  if (size > SETTINGS_TEXT_MAX) {
    f.close();
    return false;
  }
  std::unique_ptr<char[]> text(new char[size + 1]);
  const bool ok = f.read((uint8_t*)text.get(), size) == size;
  f.close();
  text[size] = '\0';
  return ok && settingsFromText(s, text.get());
}

// Écrit à côté puis renomme (atomique dans LittleFS) : une coupure laisse l'ancien fichier entier.
bool settingsSaveToLittleFS(const char* text, size_t len) {
  File f = LittleFS.open(SETTINGS_TMP, "w");
  if (!f) {
    return false;
  }
  bool ok = f.write((const uint8_t*)text, len) == len;
  f.close();
  ok = ok && LittleFS.rename(SETTINGS_TMP, SETTINGS_FILE);
  if (ok) {
    LittleFS.remove("/settings.bin");  // ancien format binaire
  } else {
    LittleFS.remove(SETTINGS_TMP);
  }
  return ok;
}
