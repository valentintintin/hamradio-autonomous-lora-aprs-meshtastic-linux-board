#pragma once

#include "config/Settings.h"
#include "hal/eeprom/EventLogHistory.h"
#include "core/ThresholdDebunce.h"
#include <Timer.h>

// timeout_ms de setState() : 0 = pas d'override (automatisme), cette valeur = override sans expiration.
constexpr uint32_t RELAY_OVERRIDE_FOREVER = 0xFFFFFFFFu;

class Relay {
public:
  Relay(uint8_t index, Settings::Relay& config, EventLogHistory& eventLog)
    : _index(index), _config(&config), _event_log(&eventLog),
  _cutoff_debounce(config.min_voltage_mv, config.restore_voltage_mv, config.debounce_ms) {}

  // Cause d'un changement d'état demandé par update().
  enum class Change : uint8_t { Periodic, LowVoltageCut, LowVoltageRestore };

  // Décide seulement : n'enregistre rien. L'appelant doit appeler commit()
  // une fois l'impulsion matérielle réussie (sinon réessai au tour suivant).
  bool update(float voltage_mv, bool &wantedState, Change &change);
  void commit(Change change, bool newState, float voltage_mv);

  // low_voltage_cut : vrai seulement quand la coupure vient de la sous-tension (hystérésis).
  void setState(bool on, uint32_t timeout_ms = 0, bool low_voltage_cut = false);

  bool isManualOverride() const { return _manual_override; }
  bool getState() const { return _state; }
  bool isLowVoltageCut() const { return _low_voltage_cut; }
  uint8_t getIndex() const { return _index; }

private:
  uint8_t _index;
  Settings::Relay* _config;
  EventLogHistory* _event_log;
  bool _state = false;

  ThresholdDebounce _cutoff_debounce;

  Timer _periodic_timer;
  bool _low_voltage_cut = false; // seul cas où la tension rallume le relais

  bool _manual_override = false;
  bool _override_forever = false;
  Timer _manual_override_timer;

  bool updatePeriodic(bool &relayState);
  void restartPeriodic(bool relayState);
};
