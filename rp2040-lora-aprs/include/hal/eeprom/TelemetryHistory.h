#pragma once

#include "M24M01Hal.h"
#include "hal/Telemetry.h"
#include "EepromRing.h"
#include "EventLogHistory.h"
#include "MeshcoreBackup.h"
#include "core/Log.h"
#include <stdint.h>

#include "target.h"

// ~5049 records à 22 bytes/record dans les ~110KB disponibles, soit ~17,5 jours
// d'historique à 5min/record (la copie MeshCore, 2560 octets, en a pris 117 = ~9,75 h).
// Plan mémoire EEPROM : cf. hal/eeprom/EventLogHistory.h.

#define TELEMETRY_HISTORY_MAGIC     0x54454C48  // "TELH"
#define TELEMETRY_HISTORY_VERSION   1

// Juste après la copie MeshCore. Un changement d'adresse invalide l'ancien en-tête : l'historique repart à zéro.
#define TELEMETRY_HISTORY_ADDR      (MESHCORE_BACKUP_ADDR + MESHCORE_BACKUP_BYTES)

// Doit rester cohérent avec EVENT_LOG_RESERVED_BYTES (hal/eeprom/EventLogHistory.h).
#define TELEMETRY_HISTORY_RESERVED_TAIL_BYTES (16 * 1024)

static_assert(M24M01_SIZE_BYTES - TELEMETRY_HISTORY_RESERVED_TAIL_BYTES == EVENT_LOG_ADDR,
              "l'historique de télémétrie doit finir où commence le journal d'événements");
static_assert(TELEMETRY_HISTORY_ADDR >= MESHCORE_BACKUP_ADDR + MESHCORE_BACKUP_BYTES,
              "l'historique de télémétrie chevauche la copie MeshCore");
static_assert(TELEMETRY_HISTORY_ADDR + sizeof(EepromRingHeader) + 22 < EVENT_LOG_ADDR, "aucune place pour l'historique");

// Type compact dédié au stockage : EnergyData (Telemetry.h) est en float
// (8 bytes/champ), ferait passer TelemetryRecord de 22 à 30 bytes et créerait
// un mismatch de type avec le "%d" de dump().
struct __attribute__((packed)) CompactEnergyData {
  int16_t voltage_mv;
  int16_t current_ma;
};

// Sentinelle « pas de mesure » (station extérieure muette ou données périmées) : sans elle, un
// 0,0 °C / 0 % ressemblerait à une vraie mesure. Pas d'indicateur de validité pour le BME280 intérieur.
#define TELEMETRY_TEMP_INVALID  INT16_MIN
#define TELEMETRY_HUM_INVALID   0xFF

struct __attribute__((packed)) CompactWeatherData {
  int16_t temperature_c10; // température * 10, TELEMETRY_TEMP_INVALID si absente
  uint8_t humidity; // 0-100, TELEMETRY_HUM_INVALID si absente
};

struct __attribute__((packed)) TelemetryRecord {
  uint32_t timestamp;
  CompactEnergyData battery;
  CompactEnergyData solar;
  CompactWeatherData weather_inside;
  CompactWeatherData weather_outside;
  uint32_t uptime_s;
};

static_assert(sizeof(TelemetryRecord) == 22, "layout EEPROM : cf. kTelemetryRecSize dans native_sim/sim/M24M01HalSim.cpp");

using TelemetryHistoryHeader = EepromRingHeader;

class TelemetryHistory : public EepromRing<TelemetryRecord> {
public:
  TelemetryHistory(M24M01Hal& eeprom)
    : EepromRing(eeprom, TELEMETRY_HISTORY_ADDR, M24M01_SIZE_BYTES - TELEMETRY_HISTORY_RESERVED_TAIL_BYTES,
                 TELEMETRY_HISTORY_MAGIC, TELEMETRY_HISTORY_VERSION, "Historique")
  {
  }

  bool record(const TelemetryData& t) {
    TelemetryRecord rec{};
    rec.timestamp = rtc_clock.getCurrentTime();
    rec.battery.voltage_mv = (int16_t)t.battery_mppt.voltage_mv;
    rec.battery.current_ma = (int16_t)t.battery_mppt.current_ma;
    rec.solar.voltage_mv = (int16_t)t.solar_mppt.voltage_mv;
    rec.solar.current_ma = (int16_t)t.solar_mppt.current_ma;
    rec.weather_inside.temperature_c10 = (int16_t)(t.weather_inside.base.temperature_c * 10.0f);
    rec.weather_inside.humidity = (uint8_t)t.weather_inside.base.humidity;
    if (t.weather_outside.is_valid) {
      rec.weather_outside.temperature_c10 = (int16_t)(t.weather_outside.base.temperature_c * 10.0f);
      rec.weather_outside.humidity = (uint8_t)t.weather_outside.base.humidity;
    } else {
      rec.weather_outside.temperature_c10 = TELEMETRY_TEMP_INVALID;
      rec.weather_outside.humidity = TELEMETRY_HUM_INVALID;
    }
    rec.uptime_s = millis() / 1000;
    return append(rec);
  }

  // includeHeader=false : pour les réponses distantes APRS/mesh, dont le
  // tampon est minuscule.
  void dump(Print& out, uint16_t last_n = 0, bool includeHeader = true) const {
    if (includeHeader) {
      printDumpHeader(out, "date,bat_mV,bat_mA,sol_mV,sol_mA,temp_in,hum_in,temp_out,hum_out,uptime");
    }

    uint16_t start, n;
    lastRange(last_n, start, n);

    TelemetryRecord rec{};
    for (uint16_t i = start; i < getCount(); i++) {
      heartbeat(HB_CLI);  // idem EepromRing::dumpBinary
      if (readRecord(i, rec)) {
        // Valeurs absentes (sentinelle) : champs vides plutôt que -3276.8 / 255.
        char tout[12] = "", hout[8] = "";
        if (rec.weather_outside.temperature_c10 != TELEMETRY_TEMP_INVALID) {
          snprintf(tout, sizeof(tout), "%.1f", rec.weather_outside.temperature_c10 / 10.0f);
        }
        if (rec.weather_outside.humidity != TELEMETRY_HUM_INVALID) {
          snprintf(hout, sizeof(hout), "%d", rec.weather_outside.humidity);
        }
        out.printf("%lu,%d,%d,%d,%d,%.1f,%d,%s,%s,%lu\n",
          (unsigned long)rec.timestamp,
          rec.battery.voltage_mv, rec.battery.current_ma,
          rec.solar.voltage_mv, rec.solar.current_ma,
          rec.weather_inside.temperature_c10 / 10.0f, rec.weather_inside.humidity,
          tout, hout,
          (unsigned long)rec.uptime_s);
      }
    }
  }
};
