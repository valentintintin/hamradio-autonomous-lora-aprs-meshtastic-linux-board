#pragma once

#include "hal/i2c/I2CBus.h"
#include "hal/Telemetry.h"
#include <Adafruit_BME280.h>

class Bme280Hal {
public:
  Bme280Hal(I2CBus& bus, uint8_t addr = 0x76)
    : _bus(&bus), _addr(addr), _initialized(false) {}

  bool begin() {
    if (!_bus->lock()) {
      return false;
    }
    _initialized = _bme.begin(_addr, &_bus->wire());
    if (_initialized) {
      configure();
    }
    _bus->unlock();
    return _initialized;
  }

  bool query(WeatherDataBme& data) {
    if (!_initialized) {
      return false;
    }
    if (!_bus->lock()) {
      return false;
    }

    // La lib ne signale aucune erreur I2C : sonder la puce avant de croire ses valeurs.
    _bus->wire().beginTransmission(_addr);
    bool present = _bus->wire().endTransmission() == 0;
    if (present) {
      if (_lost) configure();  // débranché puis rebranché : la puce a oublié ses réglages
      _bme.takeForcedMeasurement();
      data.base.temperature_c = _bme.readTemperature();
      data.base.humidity = _bme.readHumidity();
      data.pressure_hpa = _bme.readPressure() / 100.0f;
    } else {
      data = {};  // comme un capteur absent : wx n'émet pas de vieille pression
    }
    _lost = !present;

    _bus->unlock();
    return present;
  }

  bool isInitialized() const { return _initialized; }

private:
  void configure() {
    _bme.setSampling(
      Adafruit_BME280::MODE_FORCED,
      Adafruit_BME280::SAMPLING_X1,  // temp
      Adafruit_BME280::SAMPLING_X1,  // pressure
      Adafruit_BME280::SAMPLING_X1,  // humidity
      Adafruit_BME280::FILTER_OFF,
      Adafruit_BME280::STANDBY_MS_1000
    );
  }

  I2CBus* _bus;
  uint8_t _addr;
  bool _initialized;
  bool _lost = false;
  Adafruit_BME280 _bme;
};
