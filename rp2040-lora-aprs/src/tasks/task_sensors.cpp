#include "tasks/tasks.h"
#include "target.h"
#include "core/Log.h"
#include "config/Settings.h"
#include "hal/Telemetry.h"
#include "hal/eeprom/TelemetryHistory.h"
#include "hal/sensors/Ina3221Hal.h"
#include "hal/sensors/Bme280Hal.h"
#include "hal/chargers/ChargeControllerHal.h"
#include "energy/EnergySupervisor.h"
#include "tasks/task_heartbeat.h"
#include <Timer.h>

extern TelemetryData telemetry;
extern Settings settings;
extern Ina3221Hal ina3221;
extern Bme280Hal bme280;
extern TelemetryHistory telemetry_history;
extern ChargeControllerHal* active_charger;

#define TAG "SENSORS"
void taskSensors(void* params) {
  (void)params;
  vTaskDelay(pdMS_TO_TICKS(SENSORS_BOOT_DELAY_MS));
  LOG_D(TAG, "Task démarrée");

  energyBegin();

  Timer history_timer(settings.system.telemetry_log_interval_ms);

  for (;;) {
    heartbeat(HB_SENSORS);

    if (ina3221.isInitialized() && !ina3221.query(telemetry)) {
      LOG_W(TAG, "Erreur lecture INA3221");
    }

    if (active_charger && !active_charger->query(telemetry)) {
      LOG_W(TAG, "Erreur lecture chargeur solaire");
    }

    if (bme280.isInitialized() && !bme280.query(telemetry.weather_inside)) {
      LOG_W(TAG, "Erreur lecture BME280");
    }

    telemetry.uptime_s = millis() / 1000;
    telemetry.last_update_ms = millis();

    // Avant l'historique : la coupure sous-tension n'attend pas l'EEPROM.
    heartbeat(HB_SENSORS);
    energyUpdate();
    heartbeat(HB_SENSORS);

    history_timer.setInterval(settings.system.telemetry_log_interval_ms, false);
    if (telemetry_history.isInitialized() && history_timer.hasExpired()) {
      telemetry_history.record(telemetry);
      history_timer.restart();
      LOG_T(TAG, "Historique EEPROM: %d/%d",
        telemetry_history.getCount(), telemetry_history.getMaxRecords());
    }

    LOG_T(TAG, "INA Bat:%.0fmV/%.0fmA Sol:%.0fmV/%.0fmA",
      telemetry.battery_ina.voltage_mv, telemetry.battery_ina.current_ma,
      telemetry.ch2_ina.voltage_mv, telemetry.ch2_ina.current_ma);

    LOG_T(TAG, "MPPT Bat:%.0fmV/%.0fmA Sol:%.0fmV/%.0fmA",
      telemetry.battery_mppt.voltage_mv, telemetry.battery_mppt.current_ma,
      telemetry.solar_mppt.voltage_mv, telemetry.solar_mppt.current_ma);

    sleepWithHeartbeat(HB_SENSORS, settings.energy.poll_interval_ms);
  }
}
