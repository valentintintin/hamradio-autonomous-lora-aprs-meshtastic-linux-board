#pragma once

#include "hal/Telemetry.h"

class ChargeControllerHal {
public:
  virtual ~ChargeControllerHal() = default;

  virtual bool begin() = 0;
  virtual bool query(TelemetryData& telemetry) = 0;
  virtual bool isInitialized() const = 0;

  // SOC batterie en %, à partir de la dernière télémétrie lue par query(). false si indisponible.
  virtual bool getSoc(const TelemetryData& telemetry, float& soc_pct) const = 0;
};
