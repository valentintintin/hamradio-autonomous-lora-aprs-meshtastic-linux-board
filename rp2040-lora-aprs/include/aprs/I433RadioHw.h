#pragma once

#include <stdint.h>
#include <stddef.h>

class I433RadioHw {
public:
  virtual bool switchToFskWh65bWeather() = 0;
  virtual bool switchToLora() = 0;

  virtual bool receiveWh65bFrame(uint32_t timeoutMs, uint8_t* outBuf, float* outRssi) = 0;
  virtual bool relayWh65bFrame(const uint8_t* data, size_t len, int8_t powerDbm) = 0;

  // Image FSK : begin configure la radio, start lance un paquet sans attendre (le suivant se prépare pendant
  // l'émission), wait attend la fin d'émission (IRQ DIO1), end rend la puce. Appeler ensuite switchToLora().
  virtual bool imageFskBegin(float kbps, float devKhz, float rxBwKhz, float freqMhz, int8_t powerDbm, uint16_t preambleBits) = 0;
  virtual bool imageFskStart(const uint8_t* pkt, size_t len) = 0;
  virtual bool imageFskWait(uint32_t timeoutMs) = 0;
  virtual void imageFskEnd() = 0;

  virtual void standby() = 0;
};
