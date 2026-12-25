#pragma once

#include "M24M01Hal.h"
#include "EepromDumpHeader.h"
#include "core/Log.h"
#include "core/LockGuard.h"
#include "tasks/task_heartbeat.h"
#include <stdint.h>

// En-tête persistant d'un tampon circulaire EEPROM. Format partagé par
// TelemetryHistory et EventLogHistory (ne pas le modifier sans changer leur VERSION).
struct __attribute__((packed)) EepromRingHeader {
  uint32_t magic;
  uint16_t version;
  uint16_t write_index;
  uint16_t count;
  uint16_t max_records;
};

// Tampon circulaire de `Record` dans [addr, region_end) de l'EEPROM : en-tête
// puis records. Le plan mémoire d'ensemble est décrit dans EventLogHistory.h.
template <typename Record>
class EepromRing {
public:
  EepromRing(M24M01Hal& eeprom, uint32_t addr, uint32_t region_end, uint32_t magic, uint16_t version,
             const char* label)
    : _eeprom(&eeprom), _addr(addr), _region_end(region_end), _magic(magic), _version(version), _label(label),
      _mutex(xSemaphoreCreateMutex())
  {
  }

  bool begin() {
    if (!_eeprom->isInitialized()) {
      return false;
    }

    uint32_t data_start = _addr + sizeof(EepromRingHeader);
    _max_records = (_region_end - data_start) / sizeof(Record);
    if (_max_records == 0) {
      return false;
    }

    EepromRingHeader hdr;
    if (!_eeprom->read(_addr, (uint8_t*)&hdr, sizeof(hdr))) {
      return false;
    }

    if (hdr.magic == _magic && hdr.version == _version && hdr.max_records == _max_records) {
      _write_index = hdr.write_index % _max_records;
      _count = hdr.count > _max_records ? _max_records : hdr.count;
    } else {
      _write_index = 0;
      _count = 0;
      if (!saveHeader()) {
        return false;
      }
      LOG_I("EEPROM", "%s initialisé, %d slots", _label, _max_records);
    }

    _initialized = true;
    LOG_I("EEPROM", "%s: %d/%d records", _label, _count, _max_records);
    return true;
  }

  void setEnabled(bool enabled) { _enabled = enabled; }
  bool isEnabled() const { return _enabled; }

  // index 0 = record le plus ancien
  bool readRecord(uint16_t index, Record& rec) const {
    if (!_initialized || index >= _count) {
      return false;
    }

    uint16_t actual = (_write_index + _max_records - _count + index) % _max_records;
    return _eeprom->read(recordAddr(actual), (uint8_t*)&rec, sizeof(rec));
  }

  void dumpBinary(Print& out, uint16_t last_n = 0) const {
    uint16_t start, n;
    lastRange(last_n, start, n);

    EepromDumpHeader hdr{ _magic, (uint16_t)sizeof(Record), n };
    out.write((const uint8_t*)&hdr, sizeof(hdr));

    Record rec{};
    for (uint16_t i = start; i < _count; i++) {
      heartbeat(HB_CLI);  // dump long (~13 s) : appelé seulement depuis le CLI ou une commande distante
      if (readRecord(i, rec)) {
        out.write((const uint8_t*)&rec, sizeof(rec));
      }
    }
  }

  // false : en-tête non écrit, les records restent (sinon ils reviendraient au prochain reboot).
  bool clear() {
    LockGuard lock(_mutex);
    const uint16_t old_index = _write_index;
    const uint16_t old_count = _count;
    _write_index = 0;
    _count = 0;
    if (!saveHeader()) {
      _write_index = old_index;
      _count = old_count;
      LOG_W("EEPROM", "Effacement impossible (%s)", _label);
      return false;
    }
    return true;
  }

  uint16_t getCount() const { return _count; }
  uint16_t getMaxRecords() const { return _max_records; }
  bool isInitialized() const { return _initialized; }

protected:
  bool append(const Record& rec) {
    LockGuard lock(_mutex);  // appelée par watchdog, énergie, CLI, APRS, mesh
    if (!_initialized || !_enabled) {
      return false;
    }

    if (!_eeprom->write(recordAddr(_write_index), (const uint8_t*)&rec, sizeof(rec))) {
      LOG_W("EEPROM", "Erreur écriture record %d (%s)", _write_index, _label);
      return false;
    }

    _write_index = (_write_index + 1) % _max_records;
    if (_count < _max_records) {
      _count++;
    }

    return saveHeader();
  }

  // last_n = 0 : tout. Sinon les last_n plus récents : records [start, _count).
  void lastRange(uint16_t last_n, uint16_t& start, uint16_t& n) const {
    n = (last_n > 0 && last_n < _count) ? last_n : _count;
    start = _count - n;
  }

  void printDumpHeader(Print& out, const char* columns) const {
    out.printf("--- Historique: %d/%d records ---\n", _count, _max_records);
    out.println(columns);
  }

private:
  M24M01Hal* _eeprom;
  uint32_t _addr;
  uint32_t _region_end;
  uint32_t _magic;
  uint16_t _version;
  const char* _label;
  SemaphoreHandle_t _mutex;

  bool _initialized = false;
  bool _enabled = true;
  uint16_t _max_records = 0;
  uint16_t _write_index = 0;
  uint16_t _count = 0;

  uint32_t recordAddr(uint16_t index) const {
    return _addr + sizeof(EepromRingHeader) + (uint32_t)index * sizeof(Record);
  }

  bool saveHeader() {
    EepromRingHeader hdr{};
    hdr.magic = _magic;
    hdr.version = _version;
    hdr.write_index = _write_index;
    hdr.count = _count;
    hdr.max_records = _max_records;
    return _eeprom->write(_addr, (const uint8_t*)&hdr, sizeof(hdr));
  }
};
