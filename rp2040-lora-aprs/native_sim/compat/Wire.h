#pragma once

#include <cstdint>
#include <cstddef>
#include "SimWorld.h"

class TwoWire {
public:
  void begin() {}
  void end() {}
  void setSDA(int) {}
  void setSCL(int) {}

  void beginTransmission(uint8_t addr) { _addr = addr; }
  // Échec voulu: force AutoDiscoverRTCClock (MeshCore) sur son fallback logiciel
  // plutôt que de simuler un vrai bus I2C. Seul le BME280 simulé, sondé par Bme280Hal, répond.
  uint8_t endTransmission(bool = true) {
    return _addr == 0x76 && SimWorld::instance().temperature_c > -273.0f ? 0 : 1;
  }

  size_t write(uint8_t) { return 0; }
  size_t write(const uint8_t*, size_t) { return 0; }

  size_t requestFrom(uint8_t, size_t, bool = true) { return 0; }
  int available() { return 0; }
  int read() { return -1; }

private:
  uint8_t _addr = 0;
};

extern TwoWire Wire;
extern TwoWire Wire1;
