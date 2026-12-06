#include "cli/CommandHandler.h"
#include "core/Log.h"
#include "core/Version.h"
#include "core/LockGuard.h"
#include "core/StringPrint.h"
#include "mesh/MeshcoreRepeater.h"
#include <target.h>
#include <FreeRTOS.h>
#include <task.h>
#include <RTClib.h>
#include <cstring>
#include <cstdio>

#include "aprs/AprsDispatcher.h"
#include "aprs/AprsEngine.h"
#include "aprs/SstvTransmitter.h"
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
extern SstvTransmitter sstv_transmitter;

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
    out.println(aprs_engine.sendPosition(settings.aprs.comment) ? "Position envoyée" : "Échec envoi position");
    return true;
  }

  if (strcmp(cmd, "wx") == 0) {
    out.println(aprs_engine.sendWeather() ? "Météo envoyée" : "Échec envoi météo");
    return true;
  }

  if (strncmp(cmd, "send aprs ", 10) == 0) {
    cmdSendAprs(cmd + 10, out);
    return true;
  }

  // L'upload binaire "image <n>" est intercepté en amont par tasks/task_cli.cpp et n'atteint jamais ce dispatch.
  if (strncmp(cmd, "image", 5) == 0 && (cmd[5] == '\0' || cmd[5] == ' ')) {
    const char* args = (cmd[5] == ' ') ? cmd + 6 : "";
    cmdImage(args, out, isLocal);
    return true;
  }

  if (strncmp(cmd, "history", 7) == 0) {
    const char* args = (cmd[7] == ' ') ? cmd + 8 : "";
    cmdHistory(args, out, isLocal);
    return true;
  }

  if (strncmp(cmd, "eventlog", 8) == 0) {
    const char* args = (cmd[8] == ' ') ? cmd + 9 : "";
    cmdEventLog(args, out, isLocal);
    return true;
  }

  if (strncmp(cmd, "relay ", 6) == 0) {
    cmdRelay(cmd + 6, out);
    return true;
  }

  if (strcmp(cmd, "reboot") == 0) {
    scheduleReboot(false, out, isLocal);
    return true;
  }

  if (strcmp(cmd, "dfu") == 0) {
    scheduleReboot(true, out, isLocal);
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
      out.println("  image <n> (upload binaire série)/send/cancel, relay <n> on/off/auto, defaults, reboot, dfu, help");
    }
    return true;
  }

  return false;
}

bool CommandHandler::execute(const char* input, char* outBuf, size_t outLen, bool isLocal) {
  StringPrint sp(outBuf, outLen);
  return execute(input, sp, isLocal);
}

// Délai avant redémarrage : la réponse n'est mise en file qu'au retour de execute(), puis
// attend CAD (jusqu'à ~4 s) + temps d'antenne. Redémarrer plus tôt la ferait perdre.
#define REBOOT_DELAY_LOCAL_MS  100
#define REBOOT_DELAY_RADIO_MS  10000

struct RebootRequest {
  bool dfu;
  uint32_t delay_ms;
};

static RebootRequest reboot_request; // lue par la tâche après le retour d'execute()
static bool reboot_pending = false;

static void rebootTask(void* params) {
  (void)params;
  auto req = reboot_request;
  vTaskDelay(pdMS_TO_TICKS(req.delay_ms));
  if (req.dfu) {
    rp2040.rebootToBootloader();
  } else {
    rp2040.reboot();
  }
  // Atteint seulement en natif (le reboot matériel ne revient pas).
  reboot_pending = false;
  vTaskDelete(nullptr);
}

void CommandHandler::scheduleReboot(bool dfu, Print& out, bool isLocal) {
  if (reboot_pending) {
    out.println("Redémarrage déjà prévu");
    return;
  }

  reboot_request = { dfu, isLocal ? REBOOT_DELAY_LOCAL_MS : REBOOT_DELAY_RADIO_MS };
  if (xTaskCreate(rebootTask, "reboot", 512, nullptr, 1, nullptr) != pdTRUE) {
    out.println("Erreur: tâche de redémarrage non créée");
    return;
  }

  reboot_pending = true;
  out.printf("Redémarrage%s...\n", dfu ? " bootloader USB" : "");
  out.flush();
}

bool CommandHandler::isPrivilegedCommand(const char* cmd)
{
  return strncmp(cmd, "set ", 4) == 0 ||
         strncmp(cmd, "clockdate ", 10) == 0 ||
         strcmp(cmd, "save") == 0 ||
         strcmp(cmd, "reboot") == 0 ||
         strcmp(cmd, "dfu") == 0 ||
         strcmp(cmd, "defaults") == 0 ||
         strcmp(cmd, "history clear") == 0 ||
         strcmp(cmd, "eventlog clear") == 0 ||
         strncmp(cmd, "send aprs ", 10) == 0 ||
         strcmp(cmd, "beacon") == 0 ||
         strcmp(cmd, "wx") == 0 ||
         strcmp(cmd, "image send") == 0 ||
         strncmp(cmd, "relay ", 6) == 0;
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

    if (strcmp(key, "system.mode") == 0) {
      out.printf("Mode: %s (reboot requis)\n", modeName(settings.system.mode));
    }

    if (strcmp(key, "system.telemetry_log.enabled") == 0) {
      telemetry_history.setEnabled(settings.system.telemetry_log_enabled);
    }
    if (strcmp(key, "system.event_log.enabled") == 0) {
      event_log_history.setEnabled(settings.system.event_log_enabled);
    }

    if (strcmp(key, "energy.mppt_pwr_off_mv") == 0) {
      if (!mppt.setPowerOffThreshold(settings.energy.mppt_pwr_off_mv)) {
        out.printf("MPPT: non détecté/échec\n");
      }
    }
    if (strcmp(key, "energy.mppt_pwr_on_mv") == 0) {
      if (!mppt.setPowerOnThreshold(settings.energy.mppt_pwr_on_mv)) {
        out.printf("MPPT: non détecté/échec\n");
      }
    }

    // pause()/resume() : un re-begin() du modem à froid pourrait corrompre un paquet en cours d'émission.
    if ((strcmp(key, "radio.aprs_engine.freq") == 0 || strcmp(key, "radio.aprs_engine.bw") == 0 ||
         strcmp(key, "radio.aprs_engine.sf") == 0 || strcmp(key, "radio.aprs_engine.cr") == 0 ||
         strcmp(key, "radio.aprs_engine.power") == 0 || strcmp(key, "radio.aprs_engine.cad") == 0) &&
        modeHasAprs(settings.system.mode)) {
      aprs_dispatcher.pause();
      bool ok = aprs_radio_hw.switchToLora();
      aprs_dispatcher.resume();
      if (!ok) {
        out.printf("Radio: échec reconfig\n");
      }
    }

    // If meshcore channel have changed, we need to recompute the hash
    if (strncmp(key, "mesh.channel.", 13) == 0 && modeHasMeshcore(settings.system.mode)) {
      the_mesh.loadChannelsFromSettings();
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
    out.printf("Usage: relay <n>(1-%d) on|off|auto", RELAY_COUNT);
    return;
  }

  uint8_t idx = relayNum - 1;

  if (strcmp(verb, "on") == 0 || strcmp(verb, "off") == 0) {
    bool on = strcmp(verb, "on") == 0;
    if (!relay_hal.setState(idx, on, settings.energy.relay_manual_timeout_ms)) {
      out.printf("Relais: TCA9555 non détecté\n");
    }
    out.printf("Relais %d=%s (manuel)\n", relayNum, on ? "ON" : "OFF");
    event_log_history.log(EVENT_RELAY_MANUAL_SET, relayNum, on ? 1 : 0);
    return;
  }

  if (strcmp(verb, "auto") != 0) {
    out.println("Usage: relay <n> on|off|auto");
    return;
  }

  relay_hal.setState(idx, relay_hal.getState(idx));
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
  out.printf("%s %s (%s)\n", FIRMWARE_VERSION, FIRMWARE_BUILD_DATE, board.getManufacturerName());
  out.printf("Up %lus Heap %u\n", telemetry.uptime_s, (unsigned)rp2040.getFreeHeap());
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
  if (aprs_engine.sendRaw(content)) {
    out.println("Envoyé");
  } else {
    out.println("Échec envoi");
  }
}

void CommandHandler::cmdImage(const char* args, Print& out, bool isLocal) {
  if (!modeHasAprs(settings.system.mode)) {
    out.println("Radio 433 inactive");
    return;
  }

  // N'arme qu'une demande, l'émission tourne dans tasks/task_sstv.cpp.
  if (strcmp(args, "send") == 0) {
    sstv_transmitter.requestTransmit(&out);
    return;
  }

  if (strcmp(args, "cancel") == 0) {
    sstv_transmitter.cancelUpload();
    out.println("Upload annulé");
    return;
  }

  out.println("Usage: image <n>/send/cancel");
}
