#pragma once

#include "config/Settings.h"
#include "hal/eeprom/EventLogHistory.h"
#include <Timer.h>

class Relay {
public:
  Relay(uint8_t index, Settings::Relay& config, EventLogHistory& eventLog)
    : _index(index), _config(&config), _event_log(&eventLog) {}

  bool update(float voltage_mv, bool &wantedState);

  void setState(bool on, uint32_t timeout_ms = 0);

  bool isManualOverride() const { return _manual_override; }
  bool getState() const { return _state; }
  uint8_t getIndex() const { return _index; }

private:
  uint8_t _index;
  Settings::Relay* _config;
  EventLogHistory* _event_log;
  bool _state;

  bool _cutoff_pending_valid = false;
  bool _cutoff_pending_state = false;
  Timer _cutoff_timer;

  // _periodic_initialized (pas Timer::isPaused()) : un Timer par défaut a
  // déjà hasExpired()==true à la construction, donc isPaused() ne détecte
  // pas "jamais armé". Gelé (pas remis à false) quand periodic_enabled
  // repasse à false, pour reprendre le cycle où il en était.
  bool _periodic_initialized = false;
  bool _periodic_phase_on = true;
  Timer _periodic_timer;

  bool _manual_override = false;
  Timer _manual_override_timer;

  bool updateCutoff(float voltage_mv, bool relayState);
  bool updatePeriodic(bool relayState);
};
