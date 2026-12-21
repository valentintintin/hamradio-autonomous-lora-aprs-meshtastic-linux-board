#pragma once

#include "Settings.h"
#include "SettingsCodec.h"
#include "core/Log.h"
#include "hal/eeprom/M24M01Hal.h"
#include "hal/eeprom/MeshcoreBackup.h"
#include <memory>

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
    if (settingsLoadFromLittleFS(s)) {
      LOG_I("CONFIG", "Chargée depuis LittleFS");
      if (eepromReady()) {
        Block b(s);
        if (b.len >= 0) saveToEeprom(b);
      }
      return;
    }

    if (eepromReady() && loadFromEeprom(s)) {
      LOG_I("CONFIG", "Chargée depuis EEPROM (copie vers LittleFS)");
      Block b(s);
      if (b.len >= 0) settingsSaveToLittleFS(b.text(), b.len);
      return;
    }

    LOG_W("CONFIG", "Aucune config trouvée, défauts chargés");
    getDefaultSettings(s);
    save(s);
  }

  bool save(const Settings& s) {
    Block b(s);
    if (b.len < 0) {
      LOG_E("CONFIG", "Réglages trop longs (> %d octets) : non sauvés", SETTINGS_TEXT_MAX);
      return false;
    }
    bool ok = settingsSaveToLittleFS(b.text(), b.len);
    if (eepromReady()) {
      ok &= saveToEeprom(b);
    }
    return ok;
  }

  void setEeprom(M24M01Hal* eeprom) { _eeprom = eeprom; }

private:
  M24M01Hal* _eeprom;

  // En-tête EEPROM suivi du texte, en un seul tampon : une seule écriture.
  struct Block {
    std::unique_ptr<uint8_t[]> buf{new uint8_t[sizeof(SettingsEepromHeader) + SETTINGS_TEXT_MAX + 1]};
    int len;
    explicit Block(const Settings& s) : len(settingsToText(s, text(), SETTINGS_TEXT_MAX + 1)) {}
    char* text() const { return (char*)buf.get() + sizeof(SettingsEepromHeader); }
  };

  bool eepromReady() const { return _eeprom && _eeprom->isInitialized(); }

  bool loadFromEeprom(Settings& s) {
    SettingsEepromHeader h;
    if (!_eeprom->read(SETTINGS_EEPROM_ADDR, (uint8_t*)&h, sizeof(h)) || h.magic != SETTINGS_EEPROM_MAGIC ||
        h.len > SETTINGS_TEXT_MAX) {
      return false;
    }
    std::unique_ptr<char[]> text(new char[h.len + 1]);
    if (!_eeprom->read(SETTINGS_EEPROM_ADDR + sizeof(h), (uint8_t*)text.get(), h.len) ||
        mcBackupCrc32((const uint8_t*)text.get(), h.len) != h.crc) {
      return false;
    }
    text[h.len] = '\0';
    return settingsFromText(s, text.get());
  }

  // Comparaison octet à octet (par morceaux) plutôt que sur le seul CRC : évite l'usure si rien n'a changé.
  bool saveToEeprom(const Block& b) {
    SettingsEepromHeader h{SETTINGS_EEPROM_MAGIC, (uint16_t)b.len, mcBackupCrc32((const uint8_t*)b.text(), b.len)};
    memcpy(b.buf.get(), &h, sizeof(h));
    const size_t total = sizeof(h) + b.len;
    uint8_t chunk[64];
    size_t i = 0;
    while (i < total) {
      const size_t n = total - i < sizeof(chunk) ? total - i : sizeof(chunk);
      if (!_eeprom->read(SETTINGS_EEPROM_ADDR + i, chunk, n) || memcmp(chunk, b.buf.get() + i, n) != 0) break;
      i += n;
    }
    return i == total || _eeprom->write(SETTINGS_EEPROM_ADDR, b.buf.get(), total);
  }
};
