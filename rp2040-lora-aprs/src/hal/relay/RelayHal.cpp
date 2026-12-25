#include "hal/relay/RelayHal.h"
#include "hal/gpio/Tca9555GpioHal.h"
#include "core/ScratchRegisters.h"

extern Settings settings;
#include <Arduino.h>
#include <hardware/structs/watchdog.h>

#include "hal/relay/Relay.h"

#define RELAY_PULSE_MS 150

bool RelayHal::begin() {
  // TCA9555 démarre avec les broches en entrée et le registre de sortie à
  // 0xFF (valeur usine) : écrire la sortie avant de configurer la direction,
  // sinon un échec entre les deux laisserait les 4 relais à l'état haut sans
  // retour possible.
  bool output_ok = _expander->writeOutputPort(TCA9555_RELAY_PORT, 0x00);
  _initialized = output_ok && _expander->writeConfigPort(TCA9555_RELAY_PORT, 0x00);

  if (!_initialized) {
    return false;  // expandeur absent : le scratch ne dit rien de l'état réel, retenté plus tard par la tâche sensors (energyUpdate)
  }

  // Relais bistables : le scratch n'est valide qu'après un reset logiciel/watchdog. Après une
  // coupure totale il vaut 0 alors que les relais gardent leur position : on impose boot_on.
  const auto reason = rp2040.getResetReason();
  const bool warm = reason == RP2040::WDT_RESET || reason == RP2040::SOFT_RESET;
  if (!warm) {
    for (uint8_t i = 0; i < RELAY_COUNT; i++) {
      if (!setState(i, settings.relay[i].boot_on)) {
        _initialized = false;  // position réelle inconnue : tout est repris plus tard par la tâche sensors (energyUpdate)
        return false;
      }
    }
    return _initialized;
  }

  uint32_t mask = watchdog_hw->scratch[SCRATCH_RELAY_STATE_MASK];
  for (uint8_t i = 0; i < RELAY_COUNT; i++) {
    relays[i].setState((mask & (1u << i)) != 0, 0, (mask & (1u << (8 + i))) != 0);
  }

  return _initialized;
}

bool RelayHal::setState(uint8_t index, bool on, uint32_t timeout_ms, bool low_voltage_cut) {
  if (!_initialized || index >= RELAY_COUNT) {
    return false;
  }

  uint8_t bit = index * 2 + (on ? 0 : 1); // pair = ligne "set", impair = ligne "reset"

  Tca9555GpioHal pin(*_expander, bit, /*asOutput=*/true);
  if (!pin.pulse(true, RELAY_PULSE_MS)) {
    return false;  // relais peut-être resté dans l'ancien état : rien n'est modifié, réessai au prochain tour
  }

  relays[index].setState(on, timeout_ms, low_voltage_cut);
  if (low_voltage_cut) {
    watchdog_hw->scratch[SCRATCH_RELAY_STATE_MASK] |= 1u << (8 + index);
  } else {
    watchdog_hw->scratch[SCRATCH_RELAY_STATE_MASK] &= ~(1u << (8 + index));
  }

  if (on) {
    watchdog_hw->scratch[SCRATCH_RELAY_STATE_MASK] |= 1u << index;
  } else {
    watchdog_hw->scratch[SCRATCH_RELAY_STATE_MASK] &= ~(1u << index);
  }

  return true;
}

bool RelayHal::getState(uint8_t index) const {
  return index < RELAY_COUNT && relays[index].getState();
}

void RelayHal::update(float voltage_mv) {
  if (!_initialized) {
    return;  // sans expandeur, aucune impulsion possible : ne pas journaliser à chaque tour
  }
  for (uint8_t i = 0; i < RELAY_COUNT; i++) {
    bool wanted = relays[i].getState();
    Relay::Change change;
    if (relays[i].update(voltage_mv, wanted, change)
        && setState(i, wanted, 0, change == Relay::Change::LowVoltageCut)) {
      relays[i].commit(change, wanted, voltage_mv);
    }
  }
}