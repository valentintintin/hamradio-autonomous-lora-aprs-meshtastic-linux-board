#pragma once

#include "Settings.h"
#include "SettingsCodec.h"
#include "core/Log.h"
#include "hal/eeprom/M24M01Hal.h"
#include "hal/eeprom/MeshcoreBackup.h"
#include <crc32.h>
#include <string.h>

// Priorité de chargement : LittleFS → EEPROM → défauts. Les deux copies contiennent le même texte (SettingsCodec.h).
// EEPROM [0, MESHCORE_BACKUP_ADDR) : en-tête (magic, longueur, CRC32) puis le texte.
#define SETTINGS_EEPROM_ADDR 0
#define SETTINGS_EEPROM_MAGIC 0x54584653  // "SFXT"

struct __attribute__((packed)) SettingsEepromHeader {
  uint32_t magic;
  uint16_t len;
  uint32_t crc;
};
static_assert(SETTINGS_EEPROM_ADDR + sizeof(SettingsEepromHeader) + SETTINGS_TEXT_MAX <= MESHCORE_BACKUP_ADDR,
              "les réglages débordent sur la copie MeshCore");

class SettingsManager {
public:
  SettingsManager(M24M01Hal* eeprom = nullptr)
    : _eeprom(eeprom) {}

  void load(Settings &s) {
    if (settingsLoadFromLittleFS(s, text(), SETTINGS_TEXT_MAX + 1)) {
      LOG_I("CONFIG", "Chargée depuis LittleFS");
      if (eepromReady()) {
        const int len = encode(s);
        if (len >= 0) saveToEeprom(len);
      }
      return;
    }

    if (eepromReady() && loadFromEeprom(s)) {
      LOG_I("CONFIG", "Chargée depuis EEPROM (copie vers LittleFS)");
      const int len = encode(s);
      if (len >= 0) settingsSaveToLittleFS(text(), len);
      return;
    }

    LOG_W("CONFIG", "Aucune config trouvée, défauts chargés");
    getDefaultSettings(s);
    save(s);
  }

  bool save(const Settings& s) {
    const int len = encode(s);
    if (len < 0) {
      LOG_E("CONFIG", "Réglages trop longs (> %d octets) : non sauvés", SETTINGS_TEXT_MAX);
      return false;
    }
    bool ok = settingsSaveToLittleFS(text(), len);
    if (eepromReady()) {
      ok &= saveToEeprom(len);
    }
    return ok;
  }

  void setEeprom(M24M01Hal* eeprom) { _eeprom = eeprom; }

private:
  M24M01Hal* _eeprom;

  // En-tête EEPROM suivi du texte, en un seul tampon : une seule écriture EEPROM. Membre (instance globale, donc
  // mémoire statique) : ni pile (2 Ko par tâche) ni tas. Non réentrant : load() au boot, save() sous le verrou de
  // CommandHandler::execute.
  uint8_t _buf[sizeof(SettingsEepromHeader) + SETTINGS_TEXT_MAX + 1];

  char* text() { return (char*)_buf + sizeof(SettingsEepromHeader); }
  int encode(const Settings& s) { return settingsToText(s, text(), SETTINGS_TEXT_MAX + 1); }

  bool eepromReady() const { return _eeprom && _eeprom->isInitialized(); }

  bool loadFromEeprom(Settings& s) {
    SettingsEepromHeader h;
    if (!_eeprom->read(SETTINGS_EEPROM_ADDR, (uint8_t*)&h, sizeof(h)) || h.magic != SETTINGS_EEPROM_MAGIC ||
        h.len > SETTINGS_TEXT_MAX) {
      return false;
    }
    if (!_eeprom->read(SETTINGS_EEPROM_ADDR + sizeof(h), (uint8_t*)text(), h.len) ||
        crc32_ieee(0, (const uint8_t*)text(), h.len) != h.crc) {
      return false;
    }
    text()[h.len] = '\0';
    return settingsFromText(s, text());
  }

  // Comparaison octet à octet (par morceaux) plutôt que sur le seul CRC : évite l'usure si rien n'a changé.
  // Le texte (len octets) est déjà dans _buf (encode) : on pose l'en-tête devant.
  bool saveToEeprom(int len) {
    SettingsEepromHeader h{SETTINGS_EEPROM_MAGIC, (uint16_t)len, crc32_ieee(0, (const uint8_t*)text(), len)};
    memcpy(_buf, &h, sizeof(h));
    const size_t total = sizeof(h) + len;
    uint8_t chunk[64];
    size_t i = 0;
    while (i < total) {
      const size_t n = total - i < sizeof(chunk) ? total - i : sizeof(chunk);
      if (!_eeprom->read(SETTINGS_EEPROM_ADDR + i, chunk, n) || memcmp(chunk, _buf + i, n) != 0) break;
      i += n;
    }
    return i == total || _eeprom->write(SETTINGS_EEPROM_ADDR, _buf, total);
  }
};
