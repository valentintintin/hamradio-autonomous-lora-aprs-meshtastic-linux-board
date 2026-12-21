#pragma once

#include <stdint.h>
#include <stddef.h>

class I433RadioHw {
public:
  virtual bool switchToFskWh65bWeather() = 0;
  virtual bool switchToLora() = 0;

  virtual bool receiveWh65bFrame(uint32_t timeoutMs, uint8_t* outBuf, float* outRssi) = 0;
  virtual bool relayWh65bFrame(const uint8_t* data, size_t len, int8_t powerDbm) = 0;

  // Émission CW (indicatif en Morse, `repeats` fois). Sort du mode LoRa le temps de l'émission puis y revient.
  virtual void transmitCw(const char* callsign, uint8_t repeats, uint8_t wpm, float freqMhz, int8_t powerDbm) = 0;

  virtual void standby() = 0;
};
