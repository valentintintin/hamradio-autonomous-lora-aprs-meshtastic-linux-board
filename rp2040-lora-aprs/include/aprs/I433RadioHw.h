#pragma once

#include <stdint.h>
#include <stddef.h>

class I433RadioHw {
public:
  virtual bool switchToFskWh65bWeather() = 0;
  virtual bool switchToLora() = 0;

  virtual bool receiveWh65bFrame(uint32_t timeoutMs, uint8_t* outBuf, float* outRssi) = 0;
  virtual bool relayWh65bFrame(const uint8_t* data, size_t len, int8_t powerDbm) = 0;

  virtual void standby() = 0;
};
