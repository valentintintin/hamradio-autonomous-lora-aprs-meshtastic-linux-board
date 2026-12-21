#include "config/SettingsCodec.h"
#include "config/SettingsRegistry.h"
#include "core/Log.h"
#include "core/StringPrint.h"
#include <LittleFS.h>

#define SETTINGS_FILE "/settings.txt"
#define SETTINGS_TMP  "/settings.tmp"

// Registre à part (~4 Ko) pointé sur la struct traitée : le registre global de la CLI reste pointé sur `settings`.
// Statique, pas sur la pile (2 Ko par tâche) ni en tas (fragmentation) : non réentrant, appelé au boot puis sous le
// verrou de CommandHandler::execute (commande save).
static SettingsRegistry s_reg;

int settingsToText(const Settings& s, char* buf, size_t cap) {
  s_reg.init(const_cast<Settings&>(s));  // writeText ne fait que lire
  StringPrint out(buf, cap);
  return s_reg.writeText(out) ? (int)strlen(buf) : -1;
}

bool settingsFromText(Settings& s, char* text) {
  getDefaultSettings(s);
  s_reg.init(s);
  int applied = 0;
  const bool empty = text[0] == '\0';
  char* save = nullptr;
  for (char* line = strtok_r(text, "\n", &save); line; line = strtok_r(nullptr, "\n", &save)) {
    if (s_reg.applyLine(line)) {
      applied++;
    } else if (line[0] != '\0') {
      LOG_W("CONFIG", "Ligne ignorée : %s", line);
    }
  }
  return applied > 0 || empty;
}

bool settingsLoadFromLittleFS(Settings& s, char* buf, size_t cap) {
  File f = LittleFS.open(SETTINGS_FILE, "r");
  if (!f) {
    return false;
  }
  const size_t size = f.size();
  if (size >= cap) {
    f.close();
    return false;
  }
  const bool ok = f.read((uint8_t*)buf, size) == size;
  f.close();
  buf[size] = '\0';
  return ok && settingsFromText(s, buf);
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
