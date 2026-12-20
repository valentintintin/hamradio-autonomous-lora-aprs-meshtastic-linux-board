#pragma once

#include "hal/Telemetry.h"
#include "hal/sensors/Ina3221Hal.h"
#include "ChargeControllerHal.h"
#include "LeadAcidSoc.h"

// Faux chargeur de repli (ni MPPT ni Victron) : relaie les mesures de l'INA3221
// (voie 0 = batterie, voie 1 = solaire) vers les champs *_mppt, et estime le SOC depuis la tension.
// query() relit l'INA lui-même (en plus de task_sensors) pour que la copie soit toujours fraîche.
class InaChargerHal : public ChargeControllerHal {
public:
  InaChargerHal(Ina3221Hal& ina) : _ina(&ina) {}

  bool begin() override { return _ina->isInitialized(); }

  bool query(TelemetryData& telemetry) override {
    if (!_ina->query(telemetry)) {
      return false;
    }
    telemetry.battery_mppt = telemetry.battery_ina;
    telemetry.solar_mppt = telemetry.ch2_ina;
    return true;
  }

  bool isInitialized() const override { return _ina->isInitialized(); }

  bool getSoc(const TelemetryData& telemetry, float& soc_pct) const override {
    if (telemetry.battery_ina.voltage_mv <= 0) {
      return false;
    }
    soc_pct = leadAcidSocFromMv(telemetry.battery_ina.voltage_mv);
    return true;
  }

private:
  Ina3221Hal* _ina;
};
