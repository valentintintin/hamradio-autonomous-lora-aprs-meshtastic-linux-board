#include "hal/gpio/Tca9555Hal.h"
#include <Arduino.h>

#define PULSE_REST_TRIES 3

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
  _output = (uint16_t)((_output & ~(0xFFu << (port * 8))) | ((uint16_t)value << (port * 8)));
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

  bool ok = writeOutputBit(pin, level);
  if (ok) {
    delay(ms);
  }

  // Retour au repos tenté même si le départ a échoué (écriture peut-être passée) et réessayé :
  // sinon la bobine resterait alimentée. Pire cas : 150 + 2 x 10 ms + 4 timeouts I2C de 25 ms, sous les 500 ms du verrou.
  bool rest = false;
  for (int i = 0; i < PULSE_REST_TRIES && !rest; i++) {
    if (i > 0) {
      delay(10);
    }
    rest = writeOutputBit(pin, !level);
  }

  _bus->unlock();
  return ok && rest;
}

// Appelé seulement sous le verrou du bus. Pas de write1() : il relit d'abord le port, et une lecture ratée
// lui fait croire que rien n'est à écrire, ou allumer les autres bobines.
bool Tca9555Hal::writeOutputBit(uint8_t pin, bool level) {
  if (level) {
    _output |= 1u << pin;
  } else {
    _output &= ~(1u << pin);
  }
  const uint8_t port = pin / 8;
  return _tca.write8(port, (uint8_t)(_output >> (port * 8)));
}
