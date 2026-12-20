#include <Arduino.h>
#include <LittleFS.h>
#include <hardware/watchdog.h>

#include "target.h"
#include "tasks/tasks.h"

#include <helpers/SimpleMeshTables.h>
#include <helpers/ArduinoHelpers.h>

#include "mesh/MeshcoreRepeater.h"
#include "aprs/AprsDispatcher.h"
#include "aprs/AprsEngine.h"
#include "aprs/AprsEventHandler.h"
#include "hal/Telemetry.h"
#include "hal/i2c/I2CBus.h"
#include "hal/sensors/Ina3221Hal.h"
#include "hal/chargers/MpptChargerHal.h"
#include "hal/sensors/Bme280Hal.h"
#include "hal/chargers/VictronHal.h"
#include "hal/chargers/InaChargerHal.h"
#include "hal/chargers/ChargeControllerHal.h"
#include "hal/eeprom/TelemetryHistory.h"
#include "hal/eeprom/EventLogHistory.h"
#include "hal/eeprom/MeshcoreBackup.h"
#include "hal/gpio/Tca9555Hal.h"
#include "hal/relay/RelayHal.h"
#include "hal/relay/Relay.h"
#include "energy/MpptShutdownMonitor.h"
#include "core/Log.h"
#include "core/Boot.h"
#include "config/Settings.h"
#include "config/SettingsManager.h"
#include "config/SettingsRegistry.h"
#include "cli/CommandHandler.h"
#include "aprs/SstvTransmitter.h"

LogLevel g_log_level = LOG_INFO;

static ArduinoMillis ms_clock;
StdRNG fast_rng;

Settings settings;

#ifndef NATIVE_BUILD
// Le hook idle du 2e cœur (SMP) est vide par défaut : sans ça il tourne à vide en permanence.
void passiveIdle() { __wfe(); }
#endif

static SimpleMeshTables mesh_tables;
MeshcoreRepeater the_mesh(board, mesh_radio_driver, ms_clock, fast_rng, rtc_clock, mesh_tables);

AprsDispatcher aprs_dispatcher(aprs_radio_driver, ms_clock);
AprsEngine aprs_engine;

TelemetryData telemetry = {};

I2CBus i2c_bus(Wire, 4, 5);
Ina3221Hal ina3221(i2c_bus);
MpptChargerHal mppt(i2c_bus);
Bme280Hal bme280(i2c_bus);
VictronHal victron(Serial1);
InaChargerHal ina_charger(ina3221);
M24M01Hal eeprom(i2c_bus);
MeshcoreBackup meshcore_backup(eeprom);

// Un seul des trois (MPPT I2C / Victron VE.Direct / repli INA3221) est retenu ;
// déterminé au boot (bootInitSensors), nullptr si aucun détecté.
ChargeControllerHal* active_charger = nullptr;

TelemetryHistory telemetry_history(eeprom);
EventLogHistory event_log_history(eeprom);

Relay relays[RELAY_COUNT] = {
  Relay(0, settings.relay[0], event_log_history),
  Relay(1, settings.relay[1], event_log_history),
  Relay(2, settings.relay[2], event_log_history),
  Relay(3, settings.relay[3], event_log_history),
};
Tca9555Hal relay_expander(i2c_bus, TCA9555_RELAY_ADDR);
RelayHal relay_hal(relay_expander);

MpptShutdownMonitor mppt_shutdown_monitor;

SettingsManager settings_manager(&eeprom);
SettingsRegistry settings_registry;

SstvTransmitter sstv_transmitter;

CommandHandler command_handler;

AprsEventHandler aprs_event_handler;

// Chaque étape boot* doit tenir dans WATCHDOG_TIMEOUT_MS, pas le boot entier.
#define BOOT_STEP(call) do { call; rp2040.wdt_reset(); } while (0)

void setup() {
  watchdogEarlyInit();
  BOOT_STEP(bootInitCore());
  BOOT_STEP(bootInitEeprom());
  BOOT_STEP(bootInitRtc());
  // bootLoadConfig() doit précéder bootInitRadios (et suivantes) : avant
  // elle, aprs_enabled/mesh_enabled valent encore zéro-init, pas la config réelle.
  BOOT_STEP(bootLoadConfig());
  // Réglage "watchdog off" connu seulement ici : on désarme ce qui a été armé en tête de setup().
  if (!settings.system.watchdog_enabled) {
    watchdog_disable();
  }
  BOOT_STEP(bootInitRadios());
  BOOT_STEP(bootSeedRng());
  BOOT_STEP(bootInitIdentity());
  BOOT_STEP(bootInitSensors());
  BOOT_STEP(bootInitRelays());
  BOOT_STEP(bootInitMeshAndAprs());
  BOOT_STEP(bootCreateTasks());

  board.onBootComplete();
}

void loop() {
  vTaskDelay(pdMS_TO_TICKS(1000));
}
