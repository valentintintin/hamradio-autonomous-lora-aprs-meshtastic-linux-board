#include "cli/CommandHandler.h"
#include "core/Log.h"
#include "core/LockGuard.h"
#include "core/Reboot.h"
#include "core/StringPrint.h"
#include "mesh/MeshcoreRepeater.h"
#include <target.h>
#include <RTClib.h>
#include <cstring>
#include <cstdio>
#include <AbSlot.h>

#include "aprs/AprsDispatcher.h"
#include "aprs/AprsEngine.h"
#include "aprs/ImageFsk.h"
#include "net/Eth.h"
#include "tasks/tasks.h"
#include "aprs/Radio433Jobs.h"
#include "config/SettingsManager.h"
#include "config/SettingsRegistry.h"
#include "hal/Telemetry.h"
#include "hal/chargers/MpptChargerHal.h"
#include "hal/eeprom/TelemetryHistory.h"
#include "hal/relay/RelayHal.h"

extern AprsDispatcher aprs_dispatcher;
extern AprsEngine aprs_engine;
extern TelemetryData telemetry;
extern Settings settings;
extern SettingsRegistry settings_registry;
extern TelemetryHistory telemetry_history;
extern EventLogHistory event_log_history;
extern MpptChargerHal mppt;
extern MeshcoreRepeater the_mesh;
extern RelayHal relay_hal;
extern SettingsManager settings_manager;

static bool aprsOff(Print& out) {
  if (settings.system.aprs_enabled) {
    return false;
  }
  out.println("Radio 433 désactivée (aprs.enabled=false)");
  return true;
}

// Verrou récursif (partagé avec AprsEngine::getMutex()) : un message APRS reçu
// tient déjà ce verrou quand il appelle execute(), qui peut lui-même rappeler
// AprsEngine ("beacon"/"wx"/"send aprs") — sans récursivité, interblocage.
bool CommandHandler::execute(const char* input, Print& out, bool isLocal) {
  RecursiveLockGuard lock(aprs_engine.getMutex());

  char buf[220];
  strncpy(buf, input, sizeof(buf) - 1);
  buf[sizeof(buf) - 1] = '\0';

  char* cmd = buf;
  while (*cmd == ' ') {
    cmd++;
  }

  if (strncmp(cmd, "get ", 4) == 0) {
    cmdGet(cmd + 4, out);
    return true;
  }

  if (strncmp(cmd, "set ", 4) == 0) {
    char* key = cmd + 4;
    while (*key == ' ') {
      key++;
    }
    char* value = strchr(key, ' ');
    if (value) {
      *value = '\0';
      value++;
      while (*value == ' ') {
        value++;
      }
      cmdSet(key, value, out);
    } else {
      out.println("Usage: set <key> <value>");
    }
    return true;
  }

  // "clockdate" et non "clock"/"time" : évite une collision avec les commandes CLI MeshCore homonymes.
  if (strncmp(cmd, "clockdate ", 10) == 0) {
    cmdSetClockDate(cmd + 10, out);
    return true;
  }

  if (strcmp(cmd, "list") == 0) {
    cmdList(out, isLocal);
    return true;
  }

  if (strcmp(cmd, "save") == 0) {
    cmdSave(out);
    return true;
  }

  if (strcmp(cmd, "version") == 0) {
    cmdVersion(out);
    return true;
  }

  if (strcmp(cmd, "uptime") == 0) {
    out.printf("Uptime: %lu s\n", millis() / 1000);
    return true;
  }

  if (strcmp(cmd, "json") == 0) {
    // ~4 Ko : ne tient pas dans une réponse radio.
    if (!isLocal) {
      out.println("Série uniquement");
      return true;
    }
    cmdJson(out);
    return true;
  }

  if (strcmp(cmd, "freemem") == 0) {
    out.printf("Heap: %u\n", (unsigned)rp2040.getFreeHeap());
    return true;
  }

  if (strcmp(cmd, "beacon") == 0) {
    if (aprsOff(out)) {
      return true;
    }
    out.println(aprs_engine.sendPosition(settings.aprs.comment) ? "Position envoyée" : "Échec envoi position");
    return true;
  }

  if (strcmp(cmd, "wx") == 0) {
    if (aprsOff(out)) {
      return true;
    }
    out.println(aprs_engine.sendWeather() ? "Météo envoyée" : "Échec envoi météo");
    return true;
  }

  if (strncmp(cmd, "send aprs ", 10) == 0) {
    cmdSendAprs(cmd + 10, out);
    return true;
  }

  if (strncmp(cmd, "history", 7) == 0 && (cmd[7] == '\0' || cmd[7] == ' ')) {
    const char* args = (cmd[7] == ' ') ? cmd + 8 : "";
    cmdHistory(args, out, isLocal);
    return true;
  }

  if (strncmp(cmd, "eventlog", 8) == 0 && (cmd[8] == '\0' || cmd[8] == ' ')) {
    const char* args = (cmd[8] == ' ') ? cmd + 9 : "";
    cmdEventLog(args, out, isLocal);
    return true;
  }

  if (strncmp(cmd, "relay ", 6) == 0) {
    cmdRelay(cmd + 6, out);
    return true;
  }

  if (strcmp(cmd, "eth on") == 0 || strcmp(cmd, "eth off") == 0) {
    if (!settings.eth.enabled) {
      out.println("Ethernet désactivé (eth.enabled=false)");
      return true;
    }
    const bool on = strcmp(cmd, "eth on") == 0;
    ethRequestPower(on);
    out.println(on ? "Ethernet allumé" : "Ethernet en veille (eth on par USB ou radio, ou reboot)");
    return true;
  }
  if (strcmp(cmd, "eth") == 0 || strncmp(cmd, "eth ", 4) == 0) {
    ethPrintStat(out);
    return true;
  }

  if (strcmp(cmd, "img") == 0 || strncmp(cmd, "img ", 4) == 0) {
    cmdImg(cmd[3] ? cmd + 4 : cmd + 3, out, isLocal);
    return true;
  }

  // `ota <taille>`/`ota info` (flux série) sont traités par task_cli ; ici la réception par la radio 433, possible à distance.
  if (strncmp(cmd, "ota ", 4) == 0) {
    cmdOta(cmd + 4, out, isLocal);
    return true;
  }

  if (strcmp(cmd, "reboot") == 0 || strcmp(cmd, "dfu") == 0) {
    const bool dfu = strcmp(cmd, "dfu") == 0;
    // À distance, la carte resterait dans le bootloader jusqu'à une coupure d'alimentation.
    if (dfu && !isLocal) {
      out.println("dfu refusée hors USB");
      return true;
    }
    switch (requestReboot(dfu, isLocal ? REBOOT_DELAY_LOCAL_MS : REBOOT_DELAY_RADIO_MS)) {
      case RebootResult::Scheduled:
        out.printf("Redémarrage%s...\n", dfu ? " bootloader USB" : "");
        break;
      case RebootResult::AlreadyPending:
        out.println("Redémarrage déjà prévu");
        break;
      case RebootResult::Failed:
        out.println("Erreur: tâche de redémarrage non créée");
        break;
    }
    out.flush();
    return true;
  }

  if (strcmp(cmd, "defaults") == 0) {
    cmdDefaults(out);
    return true;
  }

  if (strcmp(cmd, "help") == 0) {
    // Pas de texte d'aide à distance : gaspillerait l'airtime radio.
    if (isLocal) {
      out.println("Commandes: get <key>, set <key> <value>, clockdate JJ/MM/AA HH:MM:SS,");
      out.println("  list, save, version, uptime, freemem, json, beacon, wx,");
      out.println("  send aprs <texte>, history [n]/clear/dump [n], eventlog [n]/clear/dump [n],");
      out.println("  img info/send/get/rm/put <o> (put, rm : USB ; get : USB, réseau),");
      out.println("  ota <n> (firmware binaire série, slot inactif), ota fsk/lora/stat (écoute 433, set ota.*),");
      out.println("  relay <n> on/off/auto, eth on/off/stat, defaults, reboot, dfu, help");
    }
    return true;
  }

  return false;
}

bool CommandHandler::execute(const char* input, char* outBuf, size_t outLen, bool isLocal) {
  StringPrint sp(outBuf, outLen);
  return execute(input, sp, isLocal);
}

void CommandHandler::cmdGet(const char* key, Print& out) {
  char val[64];
  if (settings_registry.get(key, val, sizeof(val))) {
    out.printf("%s = %s\n", key, val);
  } else {
    out.printf("Inconnue: %s\n", key);
  }
}

// Largeurs acceptées par le SX126x. Une autre laisse la radio sourde : RadioLib la refuse avant de régler la fréquence,
// et la tâche aprs applique le réglage trop tard pour le signaler dans la réponse.
static bool loraBandwidthSupported(float khz) {
  static const float supported[] = {7.8f, 10.4f, 15.6f, 20.8f, 31.25f, 41.7f, 62.5f, 125.0f, 250.0f, 500.0f};
  for (float bw : supported) {
    if (fabsf(khz - bw) < 0.05f) {
      return true;
    }
  }
  return false;
}

void CommandHandler::cmdSet(const char* key, const char* value, Print& out) {
  if ((strcmp(key, "radio.aprs.bw") == 0 || strcmp(key, "ota.lora.bw") == 0) && !loraBandwidthSupported(atof(value))) {
    out.println("Largeur LoRa invalide (7.8 10.4 15.6 20.8 31.25 41.7 62.5 125 250 500)");
    return;
  }
  if (settings_registry.set(key, value, &out)) {
    char readback[64];
    settings_registry.get(key, readback, sizeof(readback));
    out.printf("%s=%s (non sauvé)\n", key, readback);

    if (strcmp(key, "system.log_level") == 0) {
      g_log_level = (LogLevel)settings.system.log_level;
      out.printf("Log: %s\n", logLevelName(g_log_level));
    }

    if (strcmp(key, "aprs.enabled") == 0 || strcmp(key, "mesh.enabled") == 0 || strncmp(key, "eth.", 4) == 0) {
      out.println("Reboot requis");
    }

    if (strcmp(key, "system.telemetry_log.enabled") == 0) {
      telemetry_history.setEnabled(settings.system.telemetry_log_enabled);
    }
    if (strcmp(key, "system.event_log.enabled") == 0) {
      event_log_history.setEnabled(settings.system.event_log_enabled);
    }

    if (strcmp(key, "energy.mppt_pwr_off_mv") == 0) {
      if (settings.energy.mppt_pwr_off_mv > 0 && !mppt.setPowerOffThreshold(settings.energy.mppt_pwr_off_mv)) {
        out.printf("MPPT: non détecté/échec\n");
      }
    }
    if (strcmp(key, "energy.mppt_pwr_on_mv") == 0) {
      if (settings.energy.mppt_pwr_on_mv > 0 && !mppt.setPowerOnThreshold(settings.energy.mppt_pwr_on_mv)) {
        out.printf("MPPT: non détecté/échec\n");
      }
    }

    // Appliqué par la tâche aprs, seule à toucher la radio, après l'émission en cours.
    if (strncmp(key, "radio.aprs.", 11) == 0 && settings.system.aprs_enabled) {
      aprs_dispatcher.requestReconfig();
    }

    // If meshcore channel have changed, we need to recompute the hash
    if (strncmp(key, "mesh.channel.", 13) == 0 && settings.system.mesh_enabled) {
      the_mesh.requestChannelReload();
    }
  } else {
    if (!settings_registry.find(key)) {
      out.printf("Inconnue: %s\n", key);
    }
  }
}

void CommandHandler::cmdRelay(const char* args, Print& out) {
  int relayNum = 0;
  char verb[16] = {0};
  if (sscanf(args, "%d %15s", &relayNum, verb) != 2 ||
      relayNum < 1 || relayNum > RELAY_COUNT) {
    out.printf("Usage: relay <n>(1-%d) on|off|auto\n", RELAY_COUNT);
    return;
  }

  uint8_t idx = relayNum - 1;

  if (strcmp(verb, "on") == 0 || strcmp(verb, "off") == 0) {
    bool on = strcmp(verb, "on") == 0;
    // timeout 0 = override sans expiration (0 côté HAL signifierait « pas d'override »)
    const uint32_t timeout_ms = settings.energy.relay_manual_timeout_ms
                                  ? settings.energy.relay_manual_timeout_ms : RELAY_OVERRIDE_FOREVER;
    if (!relay_hal.setState(idx, on, timeout_ms)) {
      out.printf("Relais: échec de l'impulsion (TCA9555 absent ou en erreur)\n");
      return;
    }
    out.printf("Relais %d=%s (manuel)\n", relayNum, on ? "ON" : "OFF");
    event_log_history.log(EVENT_RELAY_MANUAL_SET, relayNum, on ? 1 : 0);
    return;
  }

  if (strcmp(verb, "auto") != 0) {
    out.println("Usage: relay <n> on|off|auto");
    return;
  }

  if (!relay_hal.setState(idx, relay_hal.getState(idx))) {
    out.printf("Relais: échec de l'impulsion (TCA9555 absent ou en erreur)\n");
    return;
  }
  out.printf("Relais %d=auto\n", relayNum);
  event_log_history.log(EVENT_RELAY_MANUAL_CLEARED, relayNum, 0);
}

void CommandHandler::cmdSetClockDate(const char* value, Print& out) {
  int day, month, year, hour, minute, second;
  if (sscanf(value, "%d/%d/%d %d:%d:%d", &day, &month, &year, &hour, &minute, &second) != 6) {
    out.println("Usage: clockdate JJ/MM/AA HH:MM:SS");
    return;
  }
  if (year < 100) {
    year += 2000;
  }
  static const uint8_t kDaysInMonth[] = {31, 28, 31, 30, 31, 30, 31, 31, 30, 31, 30, 31};
  const bool leap = (year % 4 == 0 && year % 100 != 0) || year % 400 == 0;
  const int maxDay = (month == 2 && leap) ? 29 : (month >= 1 && month <= 12 ? kDaysInMonth[month - 1] : 0);
  if (year < 2000 || year > 2099 || day < 1 || day > maxDay || hour < 0 || hour > 23 ||
      minute < 0 || minute > 59 || second < 0 || second > 59) {
    out.println("Usage: clockdate JJ/MM/AA HH:MM:SS");
    return;
  }

  DateTime dt(year, month, day, hour, minute, second);
  rtc_clock.setCurrentTime(dt.unixtime());
  externalRtc.writeTime(dt.unixtime());

  out.printf("RTC: %02d/%02d/%04d %02d:%02d:%02d UTC\n",
    day, month, year, hour, minute, second);
}

void CommandHandler::cmdList(Print& out, bool isLocal) {
  if (isLocal) {
    out.println("--- Configuration ---");
  }
  settings_registry.listAll(out);
}

void CommandHandler::cmdSave(Print& out) {
  if (settings_manager.save(settings)) {
    out.println("Sauvegardé");
  } else {
    out.println("Erreur save");
  }
}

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

void CommandHandler::cmdVersion(Print& out) {
  out.printf("%s | %s | %s\n", the_mesh.getFirmwareVer(), the_mesh.getBuildDate(), board.getManufacturerName());
  out.printf("Up %lus Heap %u\n", telemetry.uptime_s, (unsigned)rp2040.getFreeHeap());
  AbSlot::printStatus(out);  // slot courant et état (OK / TRIAL), visible aussi à distance
}

void CommandHandler::cmdDefaults(Print& out) {
  getDefaultSettings(settings);
  settings_registry.init(settings);  // le registre pointe dans l'ancienne struct, il faut re-pointer
  out.println("Défauts chargés (non sauvé)");
}

void CommandHandler::cmdHistory(const char* args, Print& out, bool isLocal) {
  if (!telemetry_history.isInitialized()) {
    out.println("Historique indisponible");
    return;
  }

  if (strcmp(args, "clear") == 0) {
    telemetry_history.clear();
    out.println("Historique effacé");
    return;
  }

  // Dump binaire brut : casserait le tampon texte APRS/mesh, réservé au port série local.
  if (strcmp(args, "dump") == 0 || strncmp(args, "dump ", 5) == 0) {
    if (!isLocal) {
      out.println("Série uniquement");
      return;
    }
    uint16_t n = 0;
    const char* nArg = (args[4] == ' ') ? args + 5 : "";
    if (nArg[0] >= '0' && nArg[0] <= '9') {
      n = strtol(nArg, nullptr, 10);
    }
    telemetry_history.dumpBinary(out, n);
    return;
  }

  uint16_t n = 1;
  if (args[0] >= '0' && args[0] <= '9') {
    n = strtol(args, nullptr, 10);
  }

  // Tampon de réponse distant minuscule (~100-160 octets) : seul le dernier tient.
  if (!isLocal) {
    if (n != 1) {
      out.println("Distant: dernier seul");
      return;
    }
    telemetry_history.dump(out, 1, false);
    return;
  }

  telemetry_history.dump(out, n);
}

void CommandHandler::cmdEventLog(const char* args, Print& out, bool isLocal) {
  if (!event_log_history.isInitialized()) {
    out.println("Eventlog indisponible");
    return;
  }

  if (strcmp(args, "clear") == 0) {
    event_log_history.clear();
    out.println("Eventlog effacé");
    return;
  }

  if (strcmp(args, "dump") == 0 || strncmp(args, "dump ", 5) == 0) {
    if (!isLocal) {
      out.println("Série uniquement");
      return;
    }
    uint16_t n = 0;
    const char* nArg = (args[4] == ' ') ? args + 5 : "";
    if (nArg[0] >= '0' && nArg[0] <= '9') {
      n = strtol(nArg, nullptr, 10);
    }
    event_log_history.dumpBinary(out, n);
    return;
  }

  uint16_t n = 1;
  if (args[0] >= '0' && args[0] <= '9') {
    n = strtol(args, nullptr, 10);
  }

  // Tampon de réponse distant minuscule (~100-160 octets) : seul le dernier tient.
  if (!isLocal) {
    if (n != 1) {
      out.println("Distant: dernier seul");
      return;
    }
    event_log_history.dump(out, 1, false);
    return;
  }

  event_log_history.dump(out, n);
}

void CommandHandler::cmdSendAprs(const char* content, Print& out) {
  if (aprsOff(out)) {
    return;
  }
  if (aprs_engine.sendRaw(content)) {
    out.println("Envoyé");
  } else {
    out.println("Échec envoi");
  }
}

// Réception OTA par la radio 433, réglages ota.* (set) : comptage des trames, avant l'écriture du firmware en flash.
void CommandHandler::cmdOta(const char* args, Print& out, bool isLocal) {
  if (strcmp(args, "stat") == 0) {
    otaPrintStat(out);
    return;
  }
  if (strcmp(args, "fsk") != 0 && strcmp(args, "lora") != 0) {
    out.println(isLocal ? "ota <taille> | info | fsk | lora | stat" : "ota fsk | lora | stat");
    return;
  }
  // Même délai que `img send` : l'ack radio part avant que la radio 433 change de mode.
  const uint32_t delayMs = isLocal ? REBOOT_DELAY_LOCAL_MS : REBOOT_DELAY_RADIO_MS;
  const char* err = otaRequestReceive(args[0] == 'l', delayMs);
  if (err) {
    out.println(err);
  } else {
    out.printf("Écoute OTA dans %lu s, %.3f MHz, %lu s pour la 1re trame\n", (unsigned long)(delayMs / 1000),
               settings.ota.freq_mhz, (unsigned long)(OTA_RX_FIRST_WAIT_MS / 1000));
  }
}

// Image FSK. Émission possible à distance seulement depuis la ROM ; put (flux binaire) reste sur l'USB (task_cli).
// Le CRC repère une ligne de log tombée au milieu des octets (USB).
static void printImageHeader(Print& out, uint32_t size, uint32_t crc) {
  out.printf("IMG %lu %08lx\n", (unsigned long)size, (unsigned long)crc);
}

void CommandHandler::cmdImg(const char* args, Print& out, bool isLocal) {
  uint32_t size = 0;
  if (strcmp(args, "info") == 0) {
    if (!imageRomSize(size)) {
      out.println("Pas d'image en ROM");
      return;
    }
    out.printf("ROM %lu o, %u paquets, %u kbit/s : ~%lu s\n", (unsigned long)size, (unsigned)imageFskPacketCount(size),
               settings.image.speed_kbps, (unsigned long)(imageFskDurationMs(size, settings.image.speed_kbps) / 1000));
    return;
  }
  if (strcmp(args, "send") == 0) {
    // Par radio, l'ack n'est mis en file qu'au retour de la commande : même délai que le reboot avant de prendre la radio.
    const uint32_t delayMs = isLocal ? REBOOT_DELAY_LOCAL_MS : REBOOT_DELAY_RADIO_MS;
    const char* err = imageRequestSend(delayMs);
    if (err) {
      out.println(err);
    } else if (isLocal) {
      out.println("Émission image lancée");
    } else {
      out.printf("Émission image dans %lu s\n", (unsigned long)(delayMs / 1000));
    }
    return;
  }
  if (strcmp(args, "get") == 0) {
    const char* err = isLocal ? imageRomRead(out, printImageHeader) : "img get : USB ou réseau seulement";
    if (err) {
      out.println(err);
    }
    return;
  }
  if (strcmp(args, "rm") == 0) {
    if (!isLocal) {
      out.println("img rm refusée hors USB");
    } else {
      out.println(imageRomRemove() ? "Image supprimée" : "Rien à supprimer ou émission en cours");
    }
    return;
  }
  out.println(isLocal ? "img info | send | get | rm | put <taille>" : "img info | send");
}
