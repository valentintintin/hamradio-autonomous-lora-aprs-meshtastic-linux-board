#include "cli/CommandHandler.h"
#include "core/Log.h"
#include "mesh/MeshcoreRepeater.h"
#include <target.h>
#include "aprs/AprsDispatcher.h"
#include "aprs/AprsEngine.h"
#include "tasks/tasks.h"
#include "hal/Telemetry.h"
#include "hal/eeprom/TelemetryHistory.h"
#include "hal/relay/RelayHal.h"

extern AprsDispatcher aprs_dispatcher;
extern AprsEngine aprs_engine;
extern TelemetryData telemetry;
extern Settings settings;
extern TelemetryHistory telemetry_history;
extern EventLogHistory event_log_history;
extern MeshcoreRepeater the_mesh;
extern RelayHal relay_hal;

// NaN (mesure absente) n'existe pas en JSON : null.
// sep : ',' entre deux champs, '{' pour le premier d'un objet.
static void jsonFloat(Print& out, char sep, const char* key, float v) {
  if (isfinite(v)) {
    out.printf("%c\"%s\":%.2f", sep, key, v);
  } else {
    out.printf("%c\"%s\":null", sep, key);
  }
}

static void jsonUint(Print& out, char sep, const char* key, unsigned long v) {
  out.printf("%c\"%s\":%lu", sep, key, v);
}

static void jsonEnergy(Print& out, const char* name, const EnergyData& e) {
  out.printf(",\"%s\":", name);
  jsonFloat(out, '{', "mv", e.voltage_mv);
  jsonFloat(out, ',', "ma", e.current_ma);
  out.print("}");
}

// Texte reçu par radio (indicatif, nom) : ASCII imprimable seulement, le reste devient '?', sinon un `"`,
// un `\` ou un octet UTF-8 invalide casserait le JSON.
static void jsonStr(Print& out, const char* s) {
  out.print("\"");
  for (; *s; s++) {
    const bool safe = *s >= 0x20 && *s < 0x7F && *s != '"' && *s != '\\';
    out.print(safe ? *s : '?');
  }
  out.print("\"");
}

// Stations entendues : âge de la dernière trame (et de la dernière directe), trames par heure (heure en cours d'abord).
static void jsonHeard(Print& out) {
  out.print(",\"heard\":[");
  const uint32_t now = millis();
  HeardStation h;
  bool first = true;
  for (uint8_t i = 0; i < APRS_HEARD_MAX; i++) {
    if (!aprs_engine.getHeard(i, h)) {
      continue;
    }
    out.print(first ? "{\"call\":" : ",{\"call\":");
    first = false;
    jsonStr(out, h.call);
    jsonUint(out, ',', "age_s", (now - h.last_ms) / 1000);
    if (h.last_direct_ms) {
      jsonUint(out, ',', "direct_age_s", (now - h.last_direct_ms) / 1000);
    } else {
      out.print(",\"direct_age_s\":null");
    }
    out.print(",\"hours\":[");
    for (uint8_t k = 0; k < APRS_HEARD_HOURS; k++) {
      out.printf(k ? ",%u" : "%u", h.hours[k]);
    }
    out.print("]");
    if (h.has_pos) {
      out.printf(",\"lat\":%.4f,\"lon\":%.4f}", h.latitude, h.longitude);
    } else {
      out.print(",\"lat\":null,\"lon\":null}");
    }
  }
  out.print("]");
}

// Compteurs et plancher de bruit en cache, lus sans toucher la radio.
static void jsonAprs(Print& out) {
  if (!settings.system.aprs_enabled) {
    out.print(",\"aprs\":null");
    return;
  }
  out.print(",\"aprs\":");
  jsonUint(out, '{', "tx", aprs_dispatcher.getPacketsSent());
  jsonUint(out, ',', "rx", aprs_dispatcher.getPacketsReceived());
  jsonUint(out, ',', "tx_air_ms", aprs_dispatcher.getTotalAirTimeTx());
  jsonUint(out, ',', "rx_air_ms", aprs_dispatcher.getTotalAirTimeRx());
  out.printf(",\"noise_floor\":%d", aprs_dispatcher.getNoiseFloor());
  jsonUint(out, ',', "err_flags", aprs_dispatcher.getErrFlags());
  jsonHeard(out);
  out.print("}");
}

// Répéteurs entendus en zéro saut : SNR, âge de la dernière écoute, position annoncée.
static void jsonNeighbours(Print& out) {
  out.print(",\"neighbours\":[");
  const uint32_t now = millis();
  MeshNeighbour n;
  bool first = true;
  for (uint8_t i = 0; i < MESH_NEIGHBOURS_MAX; i++) {
    if (!the_mesh.getNeighbour(i, n)) {
      continue;
    }
    out.printf("%s{\"id\":\"%02x%02x%02x%02x\",\"name\":", first ? "" : ",", n.key[0], n.key[1], n.key[2], n.key[3]);
    first = false;
    jsonStr(out, n.name);
    out.printf(",\"snr\":%.2f", n.snr4 / 4.0f);
    jsonUint(out, ',', "age_s", (now - n.heard_ms) / 1000);
    if (n.has_pos) {
      out.printf(",\"lat\":%.4f,\"lon\":%.4f}", n.lat / 1e6f, n.lon / 1e6f);
    } else {
      out.print(",\"lat\":null,\"lon\":null}");
    }
  }
  out.print("]");
}

// Compteurs MeshCore lus depuis la tâche cli : entiers alignés écrits par la tâche mesh, lecture seule, sans effet sur la boucle.
// Compteurs recopiés par la tâche mesh (publishStats) : jamais d'accès direct à MeshCore depuis cette tâche.
static void jsonMesh(Print& out) {
  if (!settings.system.mesh_enabled) {
    out.print(",\"mesh\":null");
    return;
  }
  MeshStats m;
  the_mesh.getStats(m);
  out.print(",\"mesh\":");
  jsonUint(out, '{', "tx_flood", m.tx_flood);
  jsonUint(out, ',', "tx_direct", m.tx_direct);
  jsonUint(out, ',', "rx_flood", m.rx_flood);
  jsonUint(out, ',', "rx_direct", m.rx_direct);
  jsonUint(out, ',', "pkt_tx", m.pkt_tx);
  jsonUint(out, ',', "pkt_rx", m.pkt_rx);
  jsonUint(out, ',', "rx_errors", m.rx_errors);
  jsonUint(out, ',', "tx_air_ms", m.tx_air_ms);
  jsonUint(out, ',', "rx_air_ms", m.rx_air_ms);
  out.printf(",\"noise_floor\":%d", m.noise_floor);
  jsonUint(out, ',', "err_flags", m.err_flags);
  jsonNeighbours(out);
  out.print("}");
}

// Toute la télémétrie sur une ligne, pour le PC. Champs ajoutés à la fin seulement.
void CommandHandler::cmdJson(Print& out) {
  const TelemetryData& t = telemetry;
  out.printf("{\"uptime_s\":%lu,\"age_ms\":%lu,\"heap_free\":%u,\"rtc\":%lu,\"mppt_status\":%u",
             (unsigned long)(millis() / 1000), (unsigned long)(millis() - t.last_update_ms),
             (unsigned)rp2040.getFreeHeap(), (unsigned long)rtc_clock.getCurrentTime(), (unsigned)t.mppt_status);
  jsonFloat(out, ',', "victron_soc", t.victron_soc);
  jsonEnergy(out, "battery_ina", t.battery_ina);
  jsonEnergy(out, "ch2_ina", t.ch2_ina);
  jsonEnergy(out, "board_5v", t.board_5v);
  jsonEnergy(out, "battery_mppt", t.battery_mppt);
  jsonEnergy(out, "solar_mppt", t.solar_mppt);
  out.print(",\"inside\":");
  jsonFloat(out, '{', "temp_c", t.weather_inside.base.temperature_c);
  jsonFloat(out, ',', "hum", t.weather_inside.base.humidity);
  jsonFloat(out, ',', "pressure_hpa", t.weather_inside.pressure_hpa);
  out.print("}");
  const WeatherDataExtended& w = t.weather_outside;
  if (w.is_valid) {
    out.print(",\"outside\":");
    jsonFloat(out, '{', "temp_c", w.base.temperature_c);
    jsonFloat(out, ',', "hum", w.base.humidity);
    jsonFloat(out, ',', "wind_avg_ms", w.wind_avg_ms);
    jsonFloat(out, ',', "wind_max_ms", w.wind_max_ms);
    jsonFloat(out, ',', "wind_dir_deg", (float)w.wind_dir_deg);
    jsonFloat(out, ',', "rain_mm", w.rain_mm);
    jsonFloat(out, ',', "light_lux", w.light_lux);
    jsonFloat(out, ',', "uv_index", (float)w.uv_index);
    out.print("}");
  } else {
    out.print(",\"outside\":null");
  }
  jsonAprs(out);
  jsonMesh(out);
  out.print(",\"events\":");
  jsonUint(out, '{', "count", event_log_history.getCount());
  jsonUint(out, ',', "max", event_log_history.getMaxRecords());
  out.print("},\"history\":");
  jsonUint(out, '{', "count", telemetry_history.getCount());
  jsonUint(out, ',', "max", telemetry_history.getMaxRecords());
  out.print("},\"logs\":");
  jsonUint(out, '{', "error", g_log_count[LOG_ERROR]);
  jsonUint(out, ',', "warn", g_log_count[LOG_WARN]);
  jsonUint(out, ',', "info", g_log_count[LOG_INFO]);
  jsonUint(out, ',', "debug", g_log_count[LOG_DEBUG]);
  jsonUint(out, ',', "trace", g_log_count[LOG_TRACE]);
  out.print("}");
  jsonUint(out, ',', "wdt_reboots", g_wdt_reboot_count);
  out.print(",\"relays\":[");
  for (uint8_t i = 0; i < RELAY_COUNT; i++) {
    out.print(relay_hal.getState(i) ? (i ? ",1" : "1") : (i ? ",0" : "0"));
  }
  out.println("]}");
}
