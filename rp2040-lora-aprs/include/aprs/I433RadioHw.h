#pragma once

#include <LittleFS.h>
#include <stdint.h>
#include <stddef.h>

class I433RadioHw {
public:
  virtual bool switchToFskWh65bWeather() = 0;
  virtual bool switchToLora() = 0;

  virtual bool receiveWh65bFrame(uint32_t timeoutMs, uint8_t* outBuf, float* outRssi) = 0;
  virtual bool relayWh65bFrame(const uint8_t* data, size_t len, int8_t powerDbm) = 0;

  // Émission CW (indicatif en Morse) puis SSTV (image RGB lue ligne par ligne dans `image`).
  // Sort du mode LoRa le temps de l'émission puis y revient.
  virtual void transmitCwSstv(const char* callsign, uint8_t cwRepeats, uint8_t cwWpm, float freqMhz,
                              int8_t powerDbm, uint8_t modeIndex, const char* modeName,
                              uint16_t width, uint16_t height, File& image) = 0;

  virtual void standby() = 0;
};
