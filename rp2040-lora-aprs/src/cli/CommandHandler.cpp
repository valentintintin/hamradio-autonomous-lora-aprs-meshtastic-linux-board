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
#ifndef NATIVE_BUILD
#include <AbSlot.h>
#endif

#include "aprs/AprsDispatcher.h"
#include "aprs/AprsEngine.h"
#include "aprs/ImageFsk.h"
#include "tasks/tasks.h"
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

  if (strcmp(cmd, "status") == 0) {
    cmdStatus(out);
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

  if (strcmp(cmd, "img") == 0 || strncmp(cmd, "img ", 4) == 0) {
    cmdImg(cmd[3] ? cmd + 4 : cmd + 3, out, isLocal);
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
      out.println("  list, save, status, version, uptime, freemem, beacon, wx,");
      out.println("  send aprs <texte>, history [n]/clear/dump [n], eventlog [n]/clear/dump [n],");
      out.println("  img info/send [kbit/s]/rm/put <o>/stream <o> [kbit/s] (put, stream, rm : USB),");
      out.println("  ota <n> (firmware binaire série, slot inactif), relay <n> on/off/auto, defaults, reboot, dfu, help");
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

void CommandHandler::cmdSet(const char* key, const char* value, Print& out) {
  if (settings_registry.set(key, value, &out)) {
    char readback[64];
    settings_registry.get(key, readback, sizeof(readback));
    out.printf("%s=%s (non sauvé)\n", key, readback);

    if (strcmp(key, "system.log_level") == 0) {
      g_log_level = (LogLevel)settings.system.log_level;
      out.printf("Log: %s\n", logLevelName(g_log_level));
    }

    if (strcmp(key, "aprs.enabled") == 0 || strcmp(key, "mesh.enabled") == 0) {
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

    // pause()/resume() : un re-begin() du modem à froid pourrait corrompre un paquet en cours d'émission.
    if (strncmp(key, "radio.aprs.", 11) == 0 && settings.system.aprs_enabled) {
      if (aprs_dispatcher.pause(pdMS_TO_TICKS(2000))) {
        bool ok = radio_433_hw.switchToLora();
        aprs_dispatcher.resume();
        if (!ok) {
          out.printf("Radio: échec reconfig\n");
        }
      } else {
        out.printf("Radio occupée : réglage pris en compte au prochain reboot\n");
      }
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

void CommandHandler::cmdStatus(Print& out) {
  out.printf("Uptime: %lu s\n", telemetry.uptime_s);
}

void CommandHandler::cmdVersion(Print& out) {
  out.printf("%s | %s | %s\n", the_mesh.getFirmwareVer(), the_mesh.getBuildDate(), board.getManufacturerName());
  out.printf("Up %lus Heap %u\n", telemetry.uptime_s, (unsigned)rp2040.getFreeHeap());
#ifndef NATIVE_BUILD
  AbSlot::printStatus(out);  // slot courant et état (OK / TRIAL), visible aussi à distance
#endif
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

// Image FSK. Émission possible à distance seulement depuis la ROM ; put/stream (flux binaire) restent sur l'USB (task_cli).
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
  if (strncmp(args, "send", 4) == 0 && (args[4] == '\0' || args[4] == ' ')) {
    // Par radio, l'ack n'est mis en file qu'au retour de la commande : même délai que le reboot avant de prendre la radio.
    const uint32_t delayMs = isLocal ? REBOOT_DELAY_LOCAL_MS : REBOOT_DELAY_RADIO_MS;
    const char* err = imageRequestSend((uint16_t)atoi(args + 4), delayMs);
    if (err) {
      out.println(err);
    } else if (isLocal) {
      out.println("Émission image lancée");
    } else {
      out.printf("Émission image dans %lu s\n", (unsigned long)(delayMs / 1000));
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
  out.println(isLocal ? "img info | send [kbit/s] | rm | put <taille> | stream <taille> [kbit/s]" : "img info | send [kbit/s]");
}
