#include "hal/relay//Relay.h"
#include "core/Log.h"

#define TAG "RELAY"

bool Relay::update(float voltage_mv, bool &wantedState) {
  if (_manual_override) {
    if (_manual_override_timer.hasExpired()) {
      LOG_W(TAG, "Relais %u : override manuel expiré, retour à l'automatisme", _index + 1);
      _event_log->log(EVENT_RELAY_MANUAL_CLEARED, _index + 1, 1 /* data1=1 : expiration auto, pas "relay N auto" */);
      _manual_override = false;
      // Pas de "return" : on continue vers les règles ci-dessous sans attendre le tick suivant.
    } else {
      return false;
    }
  }

  bool relayState = getState();
  bool cutoff = updateCutoff(voltage_mv, relayState);
  bool periodic = updatePeriodic(relayState);

  LOG_D(TAG, "R %d c %d p %d", _index + 1, cutoff, periodic);

  const Settings::Relay& cfg = *_config;
  bool newState;
  if (cfg.periodic_enabled && cfg.override_low_voltage) {
    newState = periodic;
  } else if (cfg.cutoff_enabled && cfg.periodic_enabled) {
    newState = cutoff && periodic; // règle 1 = garde-fou, coupe même pendant une fenêtre de règle périodiques
  } else if (cfg.cutoff_enabled) {
    newState = cutoff;
  } else if (cfg.periodic_enabled) {
    newState = periodic;
  } else {
    newState = relayState;
  }

  if (newState != relayState) {
    LOG_D(TAG, "R %d changement %d", _index + 1, newState);
    wantedState = newState;
    return true;
  }

  return false;
}

void Relay::setState(bool on, uint32_t timeout_ms) {
  _state = on;
  _manual_override = timeout_ms > 0;
  if (_manual_override) {
    _manual_override_timer.setInterval(timeout_ms, true);
  }
}

bool Relay::updateCutoff(float voltage_mv, bool relayState) {
  const Settings::Relay& cfg = *_config;

  if (!cfg.cutoff_enabled) {
    _cutoff_pending_valid = false;
    return true;
  }

  // Tension à 0 = pas encore de relevé capteur valide, ne pas agir dessus.
  if (voltage_mv <= 0) {
    return true;
  }

  bool desired = (voltage_mv >= cfg.min_voltage_mv) && (voltage_mv <= cfg.restore_voltage_mv);

  LOG_D(TAG, "R %d V %f desired %d state %d", _index + 1, voltage_mv, desired, relayState);

  if (desired == relayState) {
    if (_cutoff_pending_valid) {
      LOG_T(TAG, "Relais %u : tension revenue du bon côté, confirmation annulée", _index + 1);
    }
    _cutoff_pending_valid = false;
    return true;
  }

  if (!_cutoff_pending_valid || _cutoff_pending_state != desired) {
    LOG_D(TAG, "Relais %u : tension %.0fmV hors bande souhaitée (%s), début debounce %lums",
      _index + 1, voltage_mv, desired ? "veut ON" : "veut OFF", (unsigned long)cfg.debounce_ms);
    _cutoff_pending_valid = true;
    _cutoff_pending_state = desired;
    _cutoff_timer.setInterval(cfg.debounce_ms, true);
    return relayState;
  }

  if (!_cutoff_timer.hasExpired()) {
    return relayState;
  }

  _cutoff_pending_valid = false;
  if (desired) {
    LOG_I(TAG, "Tension rétablie confirmée (%.0fmV dans [%u, %u]mV depuis %lums) : reconnexion relais %u",
      voltage_mv, cfg.min_voltage_mv, cfg.restore_voltage_mv, (unsigned long)cfg.debounce_ms, _index + 1);
    _event_log->log(EVENT_LOW_VOLTAGE_RESTORE, _index + 1, (int32_t)voltage_mv);
  } else {
    LOG_W(TAG, "Sous/sur-tension confirmée (%.0fmV hors [%u, %u]mV depuis %lums) : coupure relais %u",
      voltage_mv, cfg.min_voltage_mv, cfg.restore_voltage_mv, (unsigned long)cfg.debounce_ms, _index + 1);
    _event_log->log(EVENT_LOW_VOLTAGE_CUTOFF, _index + 1, (int32_t)voltage_mv);
  }
  return desired;
}

bool Relay::updatePeriodic(bool relayState) {
  const Settings::Relay& cfg = *_config;

  if (!cfg.periodic_enabled) {
    return relayState;
  }

  if (!_periodic_initialized) {
    _periodic_initialized = true;
    _periodic_phase_on = true;
    _periodic_timer.setInterval(cfg.on_duration_ms, true);
    LOG_I(TAG, "Relais %u : cycle périodique démarré (ON %lums / OFF %lums)",
      _index + 1, (unsigned long)cfg.on_duration_ms, (unsigned long)cfg.interval_ms);
  } else if (_periodic_timer.hasExpired()) {
    _periodic_phase_on = !_periodic_phase_on;
    _periodic_timer.setInterval(_periodic_phase_on ? cfg.on_duration_ms : cfg.interval_ms, true);
    LOG_T(TAG, "Relais %u : cycle périodique -> %s", _index + 1, _periodic_phase_on ? "ON" : "OFF");
  }

  return _periodic_phase_on;
}
