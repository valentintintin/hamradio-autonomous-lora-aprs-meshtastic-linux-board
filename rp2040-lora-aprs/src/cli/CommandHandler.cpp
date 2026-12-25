#include "cli/CommandHandler.h"
#include "core/LockGuard.h"
#include "core/Reboot.h"
#include "core/StringPrint.h"
#include "mesh/MeshcoreRepeater.h"
#include <target.h>
#include <RTClib.h>
#include <cstring>
#include <cstdio>
#include <AbSlot.h>

#include "radio/aprs/AprsEngine.h"
#include "net/Eth.h"
#include "tasks/tasks.h"
#include "hal/Telemetry.h"
#include "hal/eeprom/TelemetryHistory.h"
#include "hal/relay/RelayHal.h"

extern AprsEngine aprs_engine;
extern TelemetryData telemetry;
extern Settings settings;
extern EventLogHistory event_log_history;
extern MeshcoreRepeater the_mesh;
extern RelayHal relay_hal;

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

  // Un relais coupé par sous-tension garde sa marque : sans elle, le retour de la tension ne le rallumerait pas.
  if (!relay_hal.setState(idx, relay_hal.getState(idx), 0, relays[idx].isLowVoltageCut())) {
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

void CommandHandler::cmdVersion(Print& out) {
  out.printf("%s | %s | %s\n", the_mesh.getFirmwareVer(), the_mesh.getBuildDate(), board.getManufacturerName());
  out.printf("Up %lus Heap %u\n", telemetry.uptime_s, (unsigned)rp2040.getFreeHeap());
  AbSlot::printStatus(out);  // slot courant et état (OK / TRIAL), visible aussi à distance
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
