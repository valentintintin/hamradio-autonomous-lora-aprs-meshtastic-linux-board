#pragma once

#include <Wire.h>
#include <FreeRTOS.h>
#include <semphr.h>
#include "core/Log.h"

class I2CBus {
public:
  I2CBus(TwoWire& wire, int sda, int scl)
    : _wire(&wire), _sda(sda), _scl(scl), _mutex(nullptr) {}

  void begin() {
    _mutex = xSemaphoreCreateMutex();
    // MyBoard::begin() a déjà fait Wire.begin() : sans end(), le Wire.begin() ci-dessous
    // est ignoré et clearBus() laisserait SDA/SCL en GPIO (I2C mort après chaque boot).
    _wire->end();
#ifndef NATIVE_BUILD
    clearBus();
#endif
    _wire->setSDA(_sda);
    _wire->setSCL(_scl);
    _wire->begin();
  }

  // 500 ms : l'impulsion relais (150 ms) se fait sous verrou (Tca9555Hal::pulsePin)
  bool lock(TickType_t timeout = pdMS_TO_TICKS(500)) {
    return xSemaphoreTake(_mutex, timeout) == pdTRUE;
  }

  void unlock() {
    xSemaphoreGive(_mutex);
  }

  TwoWire& wire() { return *_wire; }

private:
#ifndef NATIVE_BUILD
  // Bus clear (spec I2C 3.1.16) : un reboot au milieu d'un octet lu laisse l'esclave
  // (alimenté en permanence) tenir SDA bas ; seuls des coups d'horloge le libèrent.
  // Open-drain simulé : on ne conduit jamais une broche à l'état haut.
  void clearBus() {
    pinMode(_sda, INPUT_PULLUP);
    pinMode(_scl, INPUT_PULLUP);
    delayMicroseconds(5);
    if (digitalRead(_sda)) {
      return;
    }
    for (int i = 0; i < 9 && !digitalRead(_sda); i++) {
      pinMode(_scl, OUTPUT);
      digitalWrite(_scl, LOW);
      delayMicroseconds(5);
      pinMode(_scl, INPUT_PULLUP);
      delayMicroseconds(5);
    }
    bool freed = digitalRead(_sda);
    // STOP : SDA bas -> SCL haut -> SDA haut
    pinMode(_sda, OUTPUT);
    digitalWrite(_sda, LOW);
    delayMicroseconds(5);
    pinMode(_scl, INPUT_PULLUP);
    delayMicroseconds(5);
    pinMode(_sda, INPUT_PULLUP);
    delayMicroseconds(5);
    LOG_W("I2C", "Bus bloqué (SDA bas) : déblocage %s", freed ? "réussi" : "ÉCHOUÉ");
  }
#endif

  TwoWire* _wire;
  int _sda, _scl;
  SemaphoreHandle_t _mutex;
};
