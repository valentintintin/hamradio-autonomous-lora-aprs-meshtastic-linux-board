#include "cli/CommandHandler.h"
#include "core/Log.h"
#include "mesh/MeshcoreRepeater.h"
#include "radio/aprs/AprsDispatcher.h"
#include "config/SettingsManager.h"
#include "config/SettingsRegistry.h"
#include "hal/chargers/MpptChargerHal.h"
#include "hal/eeprom/TelemetryHistory.h"
#include <cstring>

extern AprsDispatcher aprs_dispatcher;
extern Settings settings;
extern SettingsRegistry settings_registry;
extern TelemetryHistory telemetry_history;
extern EventLogHistory event_log_history;
extern MpptChargerHal mppt;
extern MeshcoreRepeater the_mesh;
extern SettingsManager settings_manager;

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

// Écrit le seuil dans le chargeur puis le relit : le réglage doit dire ce que le chargeur applique vraiment.
static void applyMpptThreshold(uint16_t& setting, bool power_on, Print& out) {
  if (setting == 0) {
    return;  // 0 = laisser le réglage usine
  }
  uint16_t actual = 0;
  const bool ok = power_on ? mppt.setPowerOnThreshold(setting) && mppt.getPowerOnThreshold(actual)
                           : mppt.setPowerOffThreshold(setting) && mppt.getPowerOffThreshold(actual);
  if (!ok) {
    out.printf("MPPT: non détecté/échec\n");
    return;
  }
  if (actual != setting) {
    LOG_E("MPPT", "Seuil %u mV refusé, le chargeur garde %u mV", setting, actual);
    out.printf("MPPT: erreur, le chargeur garde %u mV\n", actual);
    setting = actual;
  }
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
      applyMpptThreshold(settings.energy.mppt_pwr_off_mv, false, out);
    }
    if (strcmp(key, "energy.mppt_pwr_on_mv") == 0) {
      applyMpptThreshold(settings.energy.mppt_pwr_on_mv, true, out);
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

void CommandHandler::cmdDefaults(Print& out) {
  getDefaultSettings(settings);
  settings_registry.init(settings);  // le registre pointe dans l'ancienne struct, il faut re-pointer
  out.println("Défauts chargés (non sauvé)");
}
