#include "energy/MpptShutdownMonitor.h"
#include "core/Log.h"
#include <Arduino.h>

#define TAG "ENERGY"

// attachInterrupt exige une fonction libre ; une seule carte MPPT dans ce firmware, donc un flag global suffit.
static volatile bool g_mppt_isr_flag = false;

void MpptShutdownMonitor::onShutdownAlert() {
  g_mppt_isr_flag = true;
}

void MpptShutdownMonitor::begin() {
  // Sans carte MPPT (câblage de la broche en TODO) une broche flottante
  // déclencherait des alertes fantômes (émission APRS + EEPROM) : rien à surveiller.
  if (!mppt.isInitialized()) {
    return;
  }
  // Alerte active haut : le tirage bas évite les fronts parasites broche en l'air.
  pinMode(MPPT_ALERT_PIN, INPUT_PULLDOWN);
  attachInterrupt(digitalPinToInterrupt(MPPT_ALERT_PIN), onShutdownAlert, RISING);
}

void MpptShutdownMonitor::update() {
  if (!mppt.isInitialized()) {
    return;
  }
  bool isr_fired = g_mppt_isr_flag;
  g_mppt_isr_flag = false;

  bool alert = false;
  bool have_status = mppt.isInitialized() && mppt.isAlertEnabled(alert);
  bool i2c_says_alert = have_status && alert;

  if ((isr_fired || i2c_says_alert) && !_alert_sent) {
    LOG_E(TAG, "MPPT: extinction imminente détectée (%s)", isr_fired ? "GPIO" : "I2C");
    event_log_history.log(EVENT_MPPT_SHUTDOWN_ALERT, isr_fired ? 0 : 1);
    aprs_engine.sendStatus("ALERTE MPPT: extinction imminente");
    _alert_sent = true;
  } else if (!isr_fired && !i2c_says_alert) {
    _alert_sent = false;
  }
}
