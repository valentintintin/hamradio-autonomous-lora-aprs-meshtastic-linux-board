#include "tasks/tasks.h"
#include "core/Log.h"
#include "config/Settings.h"
#include "hal/relay/Relay.h"
#include "hal/Telemetry.h"
#include "hal/sensors/Ina3221Hal.h"
#include "hal/sensors/Bme280Hal.h"
#include "hal/chargers/InaChargerHal.h"
#include "hal/chargers/MpptChargerHal.h"
#include "hal/chargers/ChargeControllerHal.h"
#include "hal/relay/RelayHal.h"
#include "energy/MpptShutdownMonitor.h"
#include "tasks/task_heartbeat.h"

extern TelemetryData telemetry;
extern Settings settings;
extern Ina3221Hal ina3221;
extern MpptChargerHal mppt;
extern ChargeControllerHal* active_charger;
extern MpptShutdownMonitor mppt_shutdown_monitor;
extern RelayHal relay_hal;
extern Bme280Hal bme280;
extern InaChargerHal ina_charger;

#define HAL_RETRY_PERIOD_MS (60 * 1000)

#define TAG "ENERGY"
#ifdef  NATIVE_BUILD
#define ENERGY_BOOT_DELAY_MS 0
#else
#define ENERGY_BOOT_DELAY_MS (10 * 1000)
#endif

// Prend le mini des sources dispo (plus prudent qu'une seule) ; une source
// non initialisée est ignorée plutôt que de faire chuter le mini à 0, ce qui
// couperait en permanence.
static bool getBatteryVoltageMv(float& voltage_mv) {
  bool have_reading = false;

  if (active_charger) {
    voltage_mv = telemetry.battery_mppt.voltage_mv;
    have_reading = voltage_mv > 0;
  }

  if (ina3221.isInitialized()) {
    float v = telemetry.battery_ina.voltage_mv;
    if (v > 0) {
      voltage_mv = have_reading ? min(voltage_mv, v) : v;
      have_reading = true;
    }
  }

  if (!have_reading) {
    LOG_W(TAG, "Impossible de lire la tension");
  }

  return have_reading;
}

// 0 = laisser le réglage usine
static void applyMpptThresholds() {
  if (!mppt.isInitialized()) {
    return;
  }
  if (settings.energy.mppt_pwr_off_mv > 0) {
    mppt.setPowerOffThreshold(settings.energy.mppt_pwr_off_mv);
  }
  if (settings.energy.mppt_pwr_on_mv > 0) {
    mppt.setPowerOnThreshold(settings.energy.mppt_pwr_on_mv);
  }
}

// Composants I2C absents au boot (glitch, SDA bloqué) : retentés ici, sinon ils le restent
// jusqu'au prochain reboot (relais non pilotés, plus de mesure, alerte MPPT non surveillée).
static void retryUninitializedHals() {
  if (!relay_hal.isInitialized() && relay_hal.begin()) {
    LOG_I(TAG, "Relais (TCA9555) récupérés après échec au boot");
  }
  if (!ina3221.isInitialized() && ina3221.begin()) {
    LOG_I(TAG, "INA3221 récupéré après échec au boot");
    if (!active_charger && ina_charger.isInitialized()) {
      active_charger = &ina_charger;
    }
  }
  if (!mppt.isInitialized() && mppt.begin()) {
    LOG_I(TAG, "MPPT récupéré après échec au boot");
    applyMpptThresholds();
    mppt_shutdown_monitor.begin();
    active_charger = &mppt;  // priorité au MPPT sur Victron/INA
  }
  if (!bme280.isInitialized() && bme280.begin()) {
    LOG_I(TAG, "BME280 récupéré après échec au boot");
  }
}

void taskEnergy(void* params) {
  (void)params;
  vTaskDelay(pdMS_TO_TICKS(ENERGY_BOOT_DELAY_MS));
  LOG_D(TAG, "Task démarrée");

  mppt_shutdown_monitor.begin();
  applyMpptThresholds();

  unsigned long next_retry = millis() + HAL_RETRY_PERIOD_MS;

  for (;;) {
    heartbeat(HB_ENERGY);

    if ((long)(millis() - next_retry) >= 0) {
      next_retry = millis() + HAL_RETRY_PERIOD_MS;
      retryUninitializedHals();
    }

    float voltage_mv = 0;
    getBatteryVoltageMv(voltage_mv);

    relay_hal.update(voltage_mv);

    mppt_shutdown_monitor.update();

    sleepWithHeartbeat(HB_ENERGY, settings.energy.poll_interval_ms);
  }
}
