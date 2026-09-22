#include "hal/relay//Relay.h"
#include "core/Log.h"

#define TAG "RELAY"

void Relay::setState(bool on, uint32_t timeout_ms) {
  _state = on;
  _manual_override = timeout_ms > 0;
  if (_manual_override) {
    _manual_override_timer.setInterval(timeout_ms, true);
  }
}

bool Relay::update(float voltage_mv, bool &wantedState) {
  if (_manual_override) {
    if (_manual_override_timer.hasExpired()) {
      LOG_W(TAG, "Relais %u : override manuel expiré, retour à l'automatisme", _index + 1);
      _event_log->log(EVENT_RELAY_MANUAL_CLEARED, _index + 1, 1 /* data1=1 : expiration auto, pas "relay N auto" */);
      _manual_override = false;
    } else {
      return false;
    }
  }

  const auto relayState = getState();

  if (!isInVoltageRange(voltage_mv, relayState)) {
    if (relayState != wantedState) {
      _periodic_should_reset = true;

      LOG_W(TAG, "Sous-tension (%.0fmV hors [%u, %u]mV depuis %lums) : coupure relais %u",
        voltage_mv, _config->min_voltage_mv, _config->restore_voltage_mv, (unsigned long)_config->debounce_ms, _index + 1);
      _event_log->log(EVENT_LOW_VOLTAGE_CUTOFF, _index + 1, (int32_t)voltage_mv);

      return true;
    }

    return false;
  }

  const auto periodic = updatePeriodic(wantedState);

  if (periodic && relayState != wantedState) {
    return true;
  }

  return false;
}

bool Relay::isInVoltageRange(float voltage_mv, bool relayState) {
  if (!_config->min_voltage_mv || !_config->restore_voltage_mv) {
    return true;
  }

  // Tension à 0 = pas encore de relevé capteur valide, ne pas agir dessus.
  if (voltage_mv <= 0) {
    return true;
  }

  _cutoff_debounce.setDelay(_config->debounce_ms, false);
  _cutoff_debounce.setMinValue(_config->min_voltage_mv);
  _cutoff_debounce.setMaxValue(_config->restore_voltage_mv);
  _cutoff_debounce.update(voltage_mv);

  switch (_cutoff_debounce.getState()) {
    case ThresholdDebounce::State::MinArmed:
      if (!relayState) {
        return false; // Si le relais est deja eteint, on empeche le systeme de l'allumer
      }
      LOG_D(TAG, "Relais %u : tension %.0fmV < %umV, debounce %lums",
            _index + 1, voltage_mv, _config->min_voltage_mv, (unsigned long)_cutoff_debounce.getTimeLeft());
      return true;
    case ThresholdDebounce::State::Min:
        return false;
    case ThresholdDebounce::State::MaxArmed:
      if (relayState) {
        return true;
      }
      LOG_D(TAG, "Relais %u : tension %.0fmV > %umV, debounce %lums",
        _index + 1, voltage_mv, _config->restore_voltage_mv, (unsigned long)_cutoff_debounce.getTimeLeft());
      return true;
    case ThresholdDebounce::State::Max:
    case ThresholdDebounce::State::Normal:
    default:
      return true;
  }
}

bool Relay::updatePeriodic(bool &relayState) {
  if (!_config->off_duration_ms && !_config->on_duration_ms) {
    return false;
  }

  if (_config->on_duration_ms && !_config->off_duration_ms) {
    if (relayState) {
      return false;
    }

    LOG_I(TAG, "Relais %u : allumage jusqu'a cutoff", _index + 1);
    relayState = true;
    return true;
  }

  if (_periodic_should_reset) {
    _periodic_should_reset = false;
    _periodic_timer.setInterval(_config->on_duration_ms, true);
    LOG_I(TAG, "Relais %u : cycle périodique reprend -> ON, %ums", _index + 1, _periodic_timer.getTimeLeft());
    return true;
  }

  if (_periodic_timer.hasExpired()) {
    relayState = !relayState;
    _periodic_timer.setInterval(relayState ? _config->on_duration_ms : _config->off_duration_ms, true);
    LOG_I(TAG, "Relais %u : cycle périodique inversé -> %s, %ums", _index + 1, relayState ? "ON" : "OFF", _periodic_timer.getTimeLeft());
    return true;
  }

  LOG_T(TAG, "Relais %u : cycle périodique état %s, %ums", _index + 1, relayState ? "ON" : "OFF", _periodic_timer.getTimeLeft());

  return false;
}
