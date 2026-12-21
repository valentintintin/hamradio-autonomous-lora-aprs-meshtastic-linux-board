#pragma once

#include "aprs/I433RadioHw.h"

class Radio433HwSim : public I433RadioHw {
public:
  bool switchToFskWh65bWeather() override;
  bool switchToLora() override;
  bool receiveWh65bFrame(uint32_t timeoutMs, uint8_t* outBuf, float* outRssi) override;
  bool relayWh65bFrame(const uint8_t* data, size_t len, int8_t powerDbm) override;
  void transmitCw(const char* callsign, uint8_t repeats, uint8_t wpm, float freqMhz, int8_t powerDbm,
                  HeartbeatTask hb) override;
  bool transmitAfsk(const uint8_t* ax25, size_t len, float freqMhz, int8_t powerDbm, HeartbeatTask hb) override;
  void standby() override {}
};
