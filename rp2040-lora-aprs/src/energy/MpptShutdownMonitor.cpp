#include "energy/MpptShutdownMonitor.h"
#include "core/Log.h"
#include <Arduino.h>

#define TAG "ENERGY"

// Alerte lue par I2C seulement : la broche ALERT de la carte MPPT n'arrive pas au Pico (GP26 = SDA de Wire1).
void MpptShutdownMonitor::update() {
  if (!mppt.isInitialized()) {
    return;
  }
  bool alert = false;
  if (!mppt.isAlertEnabled(alert)) {
    return;  // lecture ratée : état inconnu, on ne réarme pas
  }
  if (alert && !_alert_sent) {
    LOG_E(TAG, "MPPT: extinction imminente détectée");
    event_log_history.log(EVENT_MPPT_SHUTDOWN_ALERT, 1);  // data0 = 1 : source I2C
    aprs_engine.sendStatus("ALERTE MPPT: extinction imminente");
    _alert_sent = true;
  } else if (!alert) {
    _alert_sent = false;
  }
}
