#pragma once

#include "hal/i2c/I2CBus.h"
#include "hal/Telemetry.h"
#include <Adafruit_INA3221.h>

#define INA3221_SHUNT_MOHM  33

class Ina3221Hal {
public:
  Ina3221Hal(I2CBus& bus, uint8_t addr = 0x42)  // carte interface : A0 relié à SDA
    : _bus(&bus), _addr(addr), _initialized(false) {}

  bool begin() {
    if (!_bus->lock()) {
      return false;
    }
    _initialized = _ina.begin(_addr, &_bus->wire());
    if (_initialized) {
      // La lib suppose 0,05 Ω par défaut ; le shunt réel est INA3221_SHUNT_MOHM
      for (uint8_t ch = 0; ch < 3; ch++) {
        _ina.setShuntResistance(ch, INA3221_SHUNT_MOHM / 1000.0f);
      }
    }
    _bus->unlock();
    return _initialized;
  }

  bool query(TelemetryData& telemetry) {
    if (!_initialized) {
      return false;
    }
    if (!_bus->lock()) {
      return false;
    }

    telemetry.battery_ina.voltage_mv = _ina.getBusVoltage(0) * 1000.0f;
    telemetry.battery_ina.current_ma = _ina.getCurrentAmps(0) * 1000.0f;

    telemetry.ch2_ina.voltage_mv = _ina.getBusVoltage(1) * 1000.0f;
    telemetry.ch2_ina.current_ma = _ina.getCurrentAmps(1) * 1000.0f;

    telemetry.board_5v.voltage_mv = _ina.getBusVoltage(2) * 1000.0f;
    telemetry.board_5v.current_ma = _ina.getCurrentAmps(2) * 1000.0f;

    _bus->unlock();
    return true;
  }

  bool isInitialized() const { return _initialized; }

private:
  I2CBus* _bus;
  uint8_t _addr;
  bool _initialized;
  Adafruit_INA3221 _ina;
};
