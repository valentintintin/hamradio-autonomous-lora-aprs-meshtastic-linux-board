#include "hal/relay//Relay.h"
#include "core/Log.h"

#define TAG "RELAY"

void Relay::setState(bool on, uint32_t timeout_ms, bool low_voltage_cut) {
  _state = on;
  _low_voltage_cut = low_voltage_cut;
  _manual_override = timeout_ms > 0;
  _override_forever = timeout_ms == RELAY_OVERRIDE_FOREVER;
  if (_manual_override && !_override_forever) {
    _manual_override_timer.setInterval(timeout_ms, true);
  }
}

bool Relay::update(float voltage_mv, bool &wantedState, Change &change) {
  if (_manual_override) {
    if (!_override_forever && _manual_override_timer.hasExpired()) {
      LOG_W(TAG, "Relais %u : override manuel expiré, retour à l'automatisme", _index + 1);
      _event_log->log(EVENT_RELAY_MANUAL_CLEARED, _index + 1, 1 /* data1=1 : expiration auto, pas "relay N auto" */);
      _manual_override = false;
    } else {
      return false;
    }
  }

  // Tension à 0 = pas encore de relevé capteur valide, ne pas agir dessus.
  if (!_config->min_voltage_mv || !_config->restore_voltage_mv) {
    _low_voltage_cut = false; // plus de seuils : rien ne pourrait rallumer le relais
  } else if (voltage_mv > 0) {
    _cutoff_debounce.setDelay(_config->debounce_ms, false);
    _cutoff_debounce.setMinValue(_config->min_voltage_mv);
    _cutoff_debounce.setMaxValue(_config->restore_voltage_mv);
    _cutoff_debounce.update(voltage_mv);
    const auto level = _cutoff_debounce.getState();

    if (_state && level == ThresholdDebounce::State::Min) {
      wantedState = false;
      change = Change::LowVoltageCut;
      return true;
    }

    // Hystérésis : on ne rallume que ce que la sous-tension a coupé.
    if (_low_voltage_cut && !_state && level == ThresholdDebounce::State::Max) {
      wantedState = true;
      change = Change::LowVoltageRestore;
      return true;
    }
  }

  if (_low_voltage_cut) {
    return false; // le cycle périodique ne rallume pas un relais coupé par sous-tension
  }

  wantedState = _state;
  change = Change::Periodic;
  return updatePeriodic(wantedState) && wantedState != _state;
}

void Relay::commit(Change change, bool newState, float voltage_mv) {
  switch (change) {
    case Change::LowVoltageCut:
      LOG_W(TAG, "Sous-tension (%.0fmV <= %umV depuis %lums) : coupure relais %u",
        voltage_mv, _config->min_voltage_mv, (unsigned long)_config->debounce_ms, _index + 1);
      _event_log->log(EVENT_LOW_VOLTAGE_CUTOFF, _index + 1, (int32_t)voltage_mv);
      break;
    case Change::LowVoltageRestore:
      LOG_I(TAG, "Tension %.0fmV >= %umV : rallumage relais %u", voltage_mv, _config->restore_voltage_mv, _index + 1);
      _event_log->log(EVENT_LOW_VOLTAGE_RESTORE, _index + 1, (int32_t)voltage_mv);
      if (_config->on_duration_ms && _config->off_duration_ms) {
        _periodic_timer.setInterval(_config->on_duration_ms, true); // cycle repart en phase ON
      }
      break;
    case Change::Periodic:
      restartPeriodic(newState);
      break;
  }
}

// Le minuteur n'est relancé qu'après succès : en cas d'échec il reste expiré et
// updatePeriodic() réessaie au tour suivant.
void Relay::restartPeriodic(bool relayState) {
  if (_config->on_duration_ms && _config->off_duration_ms) {
    _periodic_timer.setInterval(relayState ? _config->on_duration_ms : _config->off_duration_ms, true);
    LOG_I(TAG, "Relais %u : cycle périodique inversé -> %s, %ums", _index + 1, relayState ? "ON" : "OFF", _periodic_timer.getTimeLeft());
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

  if (_periodic_timer.hasExpired()) {
    relayState = !relayState;
    return true;
  }

  LOG_T(TAG, "Relais %u : cycle périodique état %s, %ums", _index + 1, relayState ? "ON" : "OFF", _periodic_timer.getTimeLeft());

  return false;
}
