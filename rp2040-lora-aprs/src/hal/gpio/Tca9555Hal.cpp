#include "hal/gpio/Tca9555Hal.h"
#include <Arduino.h>

bool Tca9555Hal::isConnected() {
  if (!_bus->lock()) {
    return false;
  }
  bool ok = _tca.isConnected();
  _bus->unlock();
  return ok;
}

bool Tca9555Hal::writeOutputPort(uint8_t port, uint8_t value) {
  if (!_bus->lock()) {
    return false;
  }
  bool ok = _tca.write8(port, value);
  _bus->unlock();
  return ok;
}

bool Tca9555Hal::writeConfigPort(uint8_t port, uint8_t configMask) {
  if (!_bus->lock()) {
    return false;
  }
  bool ok = _tca.pinMode8(port, configMask);
  _bus->unlock();
  return ok;
}

bool Tca9555Hal::setPinMode(uint8_t pin, bool asOutput) {
  if (!_bus->lock()) {
    return false;
  }
  bool ok = _tca.pinMode1(pin, asOutput ? OUTPUT : INPUT);
  _bus->unlock();
  return ok;
}

bool Tca9555Hal::writePin(uint8_t pin, bool level) {
  if (!_bus->lock()) {
    return false;
  }
  bool ok = _tca.write1(pin, level ? HIGH : LOW);
  _bus->unlock();
  return ok;
}

bool Tca9555Hal::readPin(uint8_t pin, bool& level) {
  if (!_bus->lock()) {
    return false;
  }
  uint8_t value = _tca.read1(pin);
  bool ok = (_tca.lastError() == TCA9555_OK);
  _bus->unlock();
  if (ok) {
    level = (value == HIGH);
  }
  return ok;
}

bool Tca9555Hal::pulsePin(uint8_t pin, bool level, uint16_t ms) {
  if (!_bus->lock()) {
    return false;
  }

  // On revient toujours à !level : relire un niveau "de repos" sur la broche
  // figerait une bobine alimentée si un précédent retour avait échoué.
  bool ok = _tca.write1(pin, level ? HIGH : LOW);
  if (ok) {
    delay(ms);
    ok = _tca.write1(pin, level ? LOW : HIGH);
  }

  _bus->unlock();
  return ok;
}
