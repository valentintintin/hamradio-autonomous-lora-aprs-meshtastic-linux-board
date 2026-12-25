#pragma once

#include "M24M01Hal.h"
#include "EepromRing.h"
#include "core/Log.h"
#include <stdint.h>

#include "target.h"

// Plan mémoire EEPROM (128KB) : [0,3072) réglages en texte (SettingsManager.h) · [3072,5632) copie de secours MeshCore
// (MeshcoreBackup.h) · [5632,114688) TelemetryHistory · [114688=EVENT_LOG_ADDR, 131072) EventLogHistory.
// Les tailles réservées doivent rester cohérentes avec TELEMETRY_HISTORY_RESERVED_TAIL_BYTES
// (static_assert dans TelemetryHistory.h).

#define EVENT_LOG_MAGIC            0x45564C47  // "EVLG"
#define EVENT_LOG_VERSION          1
#define EVENT_LOG_RESERVED_BYTES   (16 * 1024)
#define EVENT_LOG_ADDR             (M24M01_SIZE_BYTES - EVENT_LOG_RESERVED_BYTES)

// Ne pas renuméroter : les records déjà en EEPROM référencent ces valeurs.
enum EventCode : uint16_t {
  EVENT_NONE = 0,
  EVENT_WATCHDOG_REBOOT,           // data0 = nb de reboots watchdog consécutifs
  EVENT_WATCHDOG_TOO_MANY_REBOOTS, // data0 = nb de reboots watchdog consécutifs (essais espacés d'une heure)
  EVENT_MPPT_SHUTDOWN_ALERT,       // data0 = source (1=I2C ALERT ; 0=GPIO, anciens firmwares)
  EVENT_LOW_VOLTAGE_CUTOFF,        // data0 = numéro de relais (1..RELAY_COUNT), data1 = tension mV
  EVENT_LOW_VOLTAGE_RESTORE,       // data0 = numéro de relais (1..RELAY_COUNT), data1 = tension mV
  EVENT_RELAY_MANUAL_SET,          // data0 = numéro de relais (1..RELAY_COUNT), data1 = 1 (on) / 0 (off)
  EVENT_RELAY_MANUAL_CLEARED,      // data0 = numéro de relais (1..RELAY_COUNT) — "relay N auto"
  EVENT_RADIO_RX_RESTARTED,        // data0 = radio (1=868 MeshCore, 2=433 APRS) : puce hors RX, remise en réception
  EVENT_RADIO_REINIT,              // data0 = radio : puce muette, reset matériel + reconfiguration
  EVENT_RADIO_DEAD_REBOOT,         // data0 = radio : 3 réinitialisations en échec, reboot
  EVENT_I2C_DEAD_REBOOT,           // data0 = secondes sans réponse d'un composant I2C détecté au boot, data1 = bus (0 Wire, 1 Wire1), reboot
  EVENT_MESHCORE_RESTORED,         // data0 = nb de fichiers MeshCore (identité, prefs, régions) recréés depuis l'EEPROM au boot
  EVENT_LITTLEFS_FAILED,           // LittleFS ni monté ni formaté au boot : rien ne s'enregistre plus en flash
};

inline const char* eventCodeName(uint16_t code) {
  switch (code) {
    case EVENT_WATCHDOG_REBOOT:           return "WDT_REBOOT";
    case EVENT_WATCHDOG_TOO_MANY_REBOOTS: return "WDT_TOO_MANY_REBOOTS";
    case EVENT_MPPT_SHUTDOWN_ALERT:       return "MPPT_SHUTDOWN";
    case EVENT_LOW_VOLTAGE_CUTOFF:        return "LOW_VOLTAGE_CUTOFF";
    case EVENT_LOW_VOLTAGE_RESTORE:       return "LOW_VOLTAGE_RESTORE";
    case EVENT_RELAY_MANUAL_SET:          return "RELAY_MANUAL_SET";
    case EVENT_RELAY_MANUAL_CLEARED:      return "RELAY_MANUAL_CLEARED";
    case EVENT_RADIO_RX_RESTARTED:        return "RADIO_RX_RESTARTED";
    case EVENT_RADIO_REINIT:              return "RADIO_REINIT";
    case EVENT_RADIO_DEAD_REBOOT:         return "RADIO_DEAD_REBOOT";
    case EVENT_I2C_DEAD_REBOOT:           return "I2C_DEAD_REBOOT";
    case EVENT_MESHCORE_RESTORED:         return "MESHCORE_RESTORED";
    case EVENT_LITTLEFS_FAILED:           return "LITTLEFS_FAILED";
    default:                              return "?";
  }
}

struct __attribute__((packed)) EventLogRecord {
  uint32_t timestamp;
  uint16_t code;   // EventCode
  int32_t data0;
  int32_t data1;
  int32_t data2;
  int32_t data3;
  int32_t data4;
};

using EventLogHeader = EepromRingHeader;

class EventLogHistory : public EepromRing<EventLogRecord> {
public:
  EventLogHistory(M24M01Hal& eeprom)
    : EepromRing(eeprom, EVENT_LOG_ADDR, M24M01_SIZE_BYTES, EVENT_LOG_MAGIC, EVENT_LOG_VERSION, "Log événements")
  {
  }

  bool log(uint16_t code, int32_t data0 = 0, int32_t data1 = 0,
           int32_t data2 = 0, int32_t data3 = 0, int32_t data4 = 0) {
    EventLogRecord rec{};
    rec.timestamp = rtc_clock.getCurrentTime();
    rec.code = code;
    rec.data0 = data0;
    rec.data1 = data1;
    rec.data2 = data2;
    rec.data3 = data3;
    rec.data4 = data4;
    return append(rec);
  }

  void dump(Print& out, uint16_t last_n = 0, bool includeHeader = true) const {
    if (includeHeader) {
      printDumpHeader(out, "date,code,data0,data1,data2,data3,data4");
    }

    uint16_t start, n;
    lastRange(last_n, start, n);

    EventLogRecord rec{};
    for (uint16_t i = start; i < getCount(); i++) {
      heartbeat(HB_CLI);  // idem EepromRing::dumpBinary
      if (readRecord(i, rec)) {
        out.printf("%lu,%s,%ld,%ld,%ld,%ld,%ld\n",
        (unsigned long)rec.timestamp, eventCodeName(rec.code),
        (long)rec.data0, (long)rec.data1, (long)rec.data2, (long)rec.data3, (long)rec.data4);
      }
    }
  }
};
