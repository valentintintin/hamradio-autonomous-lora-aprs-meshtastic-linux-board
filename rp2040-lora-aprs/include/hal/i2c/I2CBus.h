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
    restart();
  }

  // Déblocage à chaud, avant d'en venir au reboot. Sûr : tous les accès I2C passent par lock().
  bool recover() {
    if (!lock()) {
      return false;
    }
    restart();
    unlock();
    return true;
  }

  // 500 ms : l'impulsion relais (150 ms) se fait sous verrou (Tca9555Hal::pulsePin)
  bool lock(TickType_t timeout = pdMS_TO_TICKS(500)) {
    return xSemaphoreTake(_mutex, timeout) == pdTRUE;
  }

  void unlock() {
    xSemaphoreGive(_mutex);
  }

  TwoWire& wire() { return *_wire; }

  // Composants présents (ACK d'adresse), à relever une fois les HAL initialisés : seuls eux comptent
  // pour la santé du bus, un composant absent ne répond jamais. En natif Wire refuse tout : inactif.
  void scan() {
    if (!lock()) {
      return;
    }
    // La sonde d'arduino-pico (endTransmission vide) lit SDA en GPIO : un SDA tenu bas
    // répondrait « ACK » à toutes les adresses. On ne relève rien sur un bus déjà bloqué.
    if (sdaStuckLow()) {
      LOG_W("I2C", "SDA bas avant relevé : aucun composant relevé");
      unlock();
      return;
    }
    for (uint8_t addr = 0x08; addr < 0x78 && _n_detected < I2C_MAX_DETECTED; addr++) {
      _wire->beginTransmission(addr);
      uint8_t err = _wire->endTransmission();
      if (err == 0) {
        _detected[_n_detected++] = addr;
      } else if (err == 5) {
        break;  // timeout : bus bloqué, inutile d'attendre les autres adresses
      }
    }
    unlock();
    _last_ok_ms = millis();
  }

  bool hasDetected() const { return _n_detected > 0; }
  unsigned long msSinceOk() const { return millis() - _last_ok_ms; }

  // Un composant détecté répond-il encore ? Si oui, date du dernier succès rafraîchie.
  // Vraie lecture d'1 octet par le contrôleur I2C (inoffensive : lecture à l'adresse/registre courant) :
  // la sonde GPIO de endTransmission() ne voit ni un SDA coincé bas ni un contrôleur matériel bloqué.
  // busy (optionnel) : mis à vrai si le verrou n'a pas été obtenu (bus occupé, pas une panne).
  bool probe(bool* busy = nullptr) {
    if (busy) {
      *busy = false;
    }
    if (!lock()) {
      if (busy) {
        *busy = true;
      }
      return false;
    }
    bool ok = false;
    for (uint8_t i = 0; i < _n_detected && !ok; i++) {
      ok = _wire->requestFrom(_detected[i], (size_t)1) == 1;
      while (_wire->available()) {
        _wire->read();
      }
    }
    unlock();
    if (ok) {
      _last_ok_ms = millis();
    }
    return ok;
  }

private:
  bool sdaStuckLow() {
#ifdef NATIVE_BUILD
    return false;
#else
    pinMode(_sda, INPUT_PULLUP);  // le scan se fait avant tout accès : le contrôleur reprend la broche au prochain begin/transfert
    delayMicroseconds(5);
    bool low = !digitalRead(_sda);
    gpio_set_function(_sda, GPIO_FUNC_I2C);
    return low;
#endif
  }

  void restart() {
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

  static constexpr uint8_t I2C_MAX_DETECTED = 8;
  uint8_t _detected[I2C_MAX_DETECTED] = {};
  uint8_t _n_detected = 0;
  unsigned long _last_ok_ms = 0;
};
