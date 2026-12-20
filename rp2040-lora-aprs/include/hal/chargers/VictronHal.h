#pragma once

#include "hal/Telemetry.h"
#include "ChargeControllerHal.h"
#include <VEDirect.h>

// Protocole texte VE.Direct sur UART à 19200 baud (fixe, imposé par Victron).
class VictronHal : public ChargeControllerHal {
public:
  VictronHal(HardwareSerial& serial) : _ved(serial), _initialized(false) {}

  bool begin() override {
    _initialized = _ved.begin();
    return _initialized;
  }

  bool query(TelemetryData& telemetry) override {
    if (!_initialized) {
      return false;
    }

    _ved.update();

    if (!_ved.available()) {
      return false;
    }

    // VE_VOLTAGE est déjà en mV (pas besoin de conversion).
    int32_t v = _ved.read(VE_VOLTAGE);
    if (v > 0) {
      telemetry.battery_mppt.voltage_mv = (float)v;
    }

    int32_t i = _ved.read(VE_CURRENT);
    telemetry.battery_mppt.current_ma = (float)i;

    i = _ved.read(VE_PANEL_VOLTAGE);
    telemetry.solar_mppt.voltage_mv = (float)i;

    // Courant panneau = puissance (W) * 1e6 / tension (mV) ; 0 la nuit (tension nulle).
    int32_t pv_mv = i;
    telemetry.solar_mppt.current_ma = pv_mv > 0 ? _ved.read(VE_PANEL_POWER) * 1e6f / pv_mv : 0;

    i = _ved.read(VE_STATE_OF_OPERATION);
    telemetry.mppt_status = i;

    // VE_SOC est en dixièmes de %.
    int32_t soc = _ved.read(VE_SOC);
    if (soc >= 0) {
      telemetry.victron_soc = soc / 10.0f;
    }

    return true;
  }

  bool isInitialized() const override { return _initialized; }

  // SOC mesuré par le Victron (VE_SOC, absent sur un MPPT seul : victron_soc reste à 0).
  bool getSoc(const TelemetryData& telemetry, float& soc_pct) const override {
    if (telemetry.victron_soc <= 0) {
      return false;
    }
    soc_pct = telemetry.victron_soc;
    return true;
  }

private:
  VEDirect _ved;
  bool _initialized;
};
