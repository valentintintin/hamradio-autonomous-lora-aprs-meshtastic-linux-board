#include "core/Boot.h"

#include <Arduino.h>
#include <LittleFS.h>

#include "target.h"
#include "tasks/tasks.h"

#include <helpers/ArduinoHelpers.h>
#include <helpers/IdentityStore.h>

#include "mesh/MeshcoreRepeater.h"
#include "aprs/AprsDispatcher.h"
#include "aprs/AprsEngine.h"
#include "aprs/AprsEventHandler.h"
#include "hal/i2c/I2CBus.h"
#include "hal/sensors/Ina3221Hal.h"
#include "hal/chargers/MpptChargerHal.h"
#include "hal/sensors/Bme280Hal.h"
#include "hal/chargers/VictronHal.h"
#include "hal/chargers/InaChargerHal.h"
#include "hal/chargers/ChargeControllerHal.h"
#include "hal/eeprom/M24M01Hal.h"
#include "hal/eeprom/TelemetryHistory.h"
#include "hal/eeprom/EventLogHistory.h"
#include "hal/eeprom/MeshcoreBackup.h"
#include "hal/relay/RelayHal.h"
#include "core/Log.h"
#include "config/Settings.h"
#include "config/SettingsManager.h"
#include "config/SettingsRegistry.h"

#ifdef NATIVE_BUILD
#include "SimWebBridge.h"
#endif

extern StdRNG fast_rng;
extern Settings settings;
extern MeshcoreRepeater the_mesh;
extern AprsDispatcher aprs_dispatcher;
extern AprsEngine aprs_engine;
extern AprsEventHandler aprs_event_handler;
extern I2CBus i2c_bus;
extern I2CBus i2c_bus1;
extern Ina3221Hal ina3221;
extern MpptChargerHal mppt;
extern Bme280Hal bme280;
extern VictronHal victron;
extern InaChargerHal ina_charger;
extern M24M01Hal eeprom;
extern MeshcoreBackup meshcore_backup;
extern ChargeControllerHal* active_charger;
extern TelemetryHistory telemetry_history;
extern EventLogHistory event_log_history;
extern RelayHal relay_hal;
extern SettingsManager settings_manager;
extern SettingsRegistry settings_registry;

// Radio 868 initialisée ? Sinon BUSY peut rester bloqué : randomByte() attendrait ~1 s par commande SPI
// (identité > 8 s, reboots watchdog en boucle). Source d'aléa sans radio dans ce cas.
static bool g_mesh_radio_ok = false;

// Fichiers MeshCore recréés depuis l'EEPROM : l'événement est journalisé plus tard, quand le journal est ouvert.
static int g_mesh_files_restored = 0;

class HwRng : public mesh::RNG {
public:
  void random(uint8_t* dest, size_t sz) override {
    for (size_t i = 0; i < sz; i++) {
      dest[i] = rp2040.hwrand32() & 0xFF;
    }
  }
};

void bootInitCore() {
  Serial.begin(115200);
  delay(2000); // laisse le temps à l'USB CDC de s'énumérer avant les premiers logs

  board.begin();
  LittleFS.begin();

#ifdef NATIVE_BUILD
  startSimWebBridge();
#endif
}

// Toujours exécuté avant bootLoadConfig() : celui-ci peut retomber sur l'EEPROM si LittleFS est vide/corrompu.
void bootInitEeprom() {
  i2c_bus.begin();
  i2c_bus1.begin();  // tôt : son verrou doit exister avant tout accès aux relais
  LOG_I("I2C", "Bus initialisés");

  if (eeprom.begin()) {
    LOG_I("I2C", "EEPROM M24M01 OK");
  } else {
    LOG_W("I2C", "EEPROM non détectée");
  }
}

bool bootInitRtc() {
  if (!externalRtc.begin()) {
    LOG_W("RTC", "Puce RX8025T non détectée sur le bus I2C");
    return false;
  }

  uint32_t chipTime;
  if (!externalRtc.readTime(&chipTime)) {
    LOG_W("RTC", "Puce RX8025T présente mais heure non fiable (VLF) — horloge RP2040 non synchronisée");
    return false;
  }

  rtc_clock.setCurrentTime(chipTime);
  currentTime = chipTime;
  LOG_I("RTC", "Horloge RP2040 synchronisée depuis la puce RX8025T");
  return true;
}

void bootLoadConfig() {
  settings_manager.load(settings);
  settings_registry.init(settings);
  g_log_level = (LogLevel)settings.system.log_level;
  LOG_I("CONFIG", "%d paramètres, log=%s, aprs=%s, mesh=%s", settings_registry.count(), logLevelName(g_log_level),
    settings.system.aprs_enabled ? "on" : "off", settings.system.mesh_enabled ? "on" : "off");
}

void bootInitRadios() {
  if (settings.system.mesh_enabled) {
    g_mesh_radio_ok = mesh_radio_init();
    if (!g_mesh_radio_ok) {
      LOG_E("RADIO", "Init radio 868 FAIL");
    } else {
      LOG_I("RADIO", "Init radio 868 OK");
    }
  }

  if (settings.system.aprs_enabled) {
    if (!aprs_radio_init()) {
      LOG_E("RADIO", "Init radio 433 FAIL");
    } else {
      LOG_I("RADIO", "Init radio 433 OK");
    }
  }
}

// RNG initialisé depuis le bruit RF de la radio 868 (cf. variant/target.cpp: radio_get_rng_seed).
void bootSeedRng() {
  if (!settings.system.mesh_enabled) {
    return;
  }
  fast_rng.begin(g_mesh_radio_ok ? radio_get_rng_seed() : (long)(rp2040.hwrand32() >> 1));
}

void bootInitIdentity() {
  if (!settings.system.mesh_enabled) {
    return;
  }

  // Avant que MeshCore charge identité, prefs et régions : LittleFS reformaté au boot n'est pas une nouvelle identité.
  const int restored = meshcore_backup.restoreMissing(LittleFS);
  if (restored > 0) {
    g_mesh_files_restored = restored;
  }

  IdentityStore store(LittleFS, "/identity");
  store.begin();

  if (!store.load("_main", the_mesh.self_id)) {
    LOG_W("MESH", "Génération nouvelle identité");
    HwRng hw_rng;
    auto newIdentity = [&]() { return g_mesh_radio_ok ? radio_new_identity() : mesh::LocalIdentity(&hw_rng); };
    the_mesh.self_id = newIdentity();
    int count = 0;
    while (count < 10 && (the_mesh.self_id.pub_key[0] == 0x00 || the_mesh.self_id.pub_key[0] == 0xFF)) {  // 0x00/0xFF réservés par le protocole MeshCore, à éviter
      the_mesh.self_id = newIdentity();
      count++;
    }
    store.save("_main", the_mesh.self_id);
    meshcore_backup.sync(LittleFS);
  }

  Serial.println("Repeater ID: ");
  mesh::Utils::printHex(Serial, the_mesh.self_id.pub_key, PUB_KEY_SIZE);
  Serial.println();
}

void bootInitSensors() {
  if (ina3221.begin()) {
    LOG_I("I2C", "INA3221 OK");
  } else {
    LOG_W("I2C", "INA3221 non détecté");
  }

  if (mppt.begin()) {
    LOG_I("I2C", "MPPT charger OK");
  } else {
    LOG_W("I2C", "MPPT non détecté");
  }

  if (bme280.begin()) {
    LOG_I("I2C", "BME280 OK");
  } else {
    LOG_W("I2C", "BME280 non détecté");
  }

  if (eeprom.isInitialized()) {
    if (telemetry_history.begin()) {
      telemetry_history.setEnabled(settings.system.telemetry_log_enabled);
      LOG_I("I2C", "Historique EEPROM: %d slots", telemetry_history.getMaxRecords());
    }
    if (event_log_history.begin()) {
      event_log_history.setEnabled(settings.system.event_log_enabled);
      LOG_I("I2C", "Log événements EEPROM: %d slots", event_log_history.getMaxRecords());
      if (g_mesh_files_restored > 0) {
        event_log_history.log(EVENT_MESHCORE_RESTORED, g_mesh_files_restored);
      }
    }
  }

  if (victron.begin()) {
    LOG_I("VICTRON", "VE.Direct OK");
  } else {
    LOG_W("VICTRON", "VE.Direct non détecté");
  }

  // Un seul chargeur actif à la fois : MPPT, puis Victron, puis repli sur l'INA3221.
  if (mppt.isInitialized()) {
    active_charger = &mppt;
  } else if (victron.isInitialized()) {
    active_charger = &victron;
  } else if (ina_charger.isInitialized()) {
    active_charger = &ina_charger;
    LOG_W("I2C", "Ni MPPT ni Victron : repli sur l'INA3221");
  } else {
    LOG_W("I2C", "Aucun chargeur solaire détecté (ni MPPT, ni Victron, ni INA3221)");
  }
}

void bootInitRelays() {
  relay_hal.begin();
}

void bootInitMeshAndAprs() {
  if (settings.system.mesh_enabled) {
    sensors.begin();
    the_mesh.begin(&LittleFS);
    meshcore_backup.sync(LittleFS);  // première copie (carte déjà en service) et prefs créées par begin()
    the_mesh.sendSelfAdvertisement(16000, false);
  }

  if (settings.system.aprs_enabled) {
    // Re-init radio depuis les settings réels : bootInitRadios() l'a démarrée avec les defines de compile-time.
    radio_433_hw.switchToLora();

    aprs_dispatcher.begin();
    aprs_dispatcher.setRxCallback(&aprs_engine);
    aprs_engine.setEventCallback(&aprs_event_handler);
  }
}

// Tâche qui touche une radio (donc attachInterrupt() via RadioLib, pause()/resume(), switchToLora()) : épinglée sur
// le cœur 0. Une IRQ GPIO (DIO1) n'est activée que sur le cœur qui appelle attachInterrupt() ; le cœur 1 est réservé
// au moteur FM, qui y masque les interruptions pendant l'émission : aucune IRQ radio ne doit y atterrir.
static void createRadioTask(TaskFunction_t fn, const char* name, uint32_t stack, unsigned prio) {
#ifndef NATIVE_BUILD
  xTaskCreateAffinitySet(fn, name, stack, nullptr, prio, 1u << 0, nullptr);
#else
  xTaskCreate(fn, name, stack, nullptr, prio, nullptr);
#endif
}

void bootCreateTasks() {
  LOG_I("RTOS", "Création des tasks...");

  if (settings.system.mesh_enabled) {
    createRadioTask(taskMeshLoop, "mesh", TASK_STACK_MESH, TASK_PRIO_MESH_LOOP);
  }

  if (settings.system.aprs_enabled) {
    createRadioTask(taskAprsLoop,   "aprs",    TASK_STACK_APRS,    TASK_PRIO_APRS_LOOP);
    xTaskCreate(taskAprsBeacon, "beacon",  TASK_STACK_BEACON,  nullptr, TASK_PRIO_BEACON,    nullptr);
    createRadioTask(taskWeather,    "weather", TASK_STACK_WEATHER, TASK_PRIO_WEATHER);
  }

  xTaskCreate(taskSensors, "sensors", TASK_STACK_SENSORS, nullptr, TASK_PRIO_SENSORS, nullptr);
  xTaskCreate(taskEnergy,  "energy",  TASK_STACK_ENERGY,  nullptr, TASK_PRIO_ENERGY,  nullptr);

  createRadioTask(taskCli,      "cli", TASK_STACK_CLI,      TASK_PRIO_CLI);
  xTaskCreate(taskWatchdog, "wdt", TASK_STACK_WATCHDOG, nullptr, TASK_PRIO_WATCHDOG, nullptr);

  LOG_I("RTOS", "Scheduler démarré");
}
