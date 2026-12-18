#pragma once

#include "aprs/I433RadioHw.h"
#include <helpers/radiolib/CustomSX1262Wrapper.h>

class MorseClient;

class Radio433HwReal : public I433RadioHw {
public:
  explicit Radio433HwReal(CustomSX1262& hw) : _hw(hw) {}

  bool switchToFskWh65bWeather() override;
  bool switchToLora() override;
  bool receiveWh65bFrame(uint32_t timeoutMs, uint8_t* outBuf, float* outRssi) override;
  bool relayWh65bFrame(const uint8_t* data, size_t len, int8_t powerDbm) override;
  void transmitCwSstv(const char* callsign, uint8_t cwRepeats, uint8_t cwWpm, float freqMhz,
                      int8_t powerDbm, uint8_t modeIndex, const char* modeName,
                      uint16_t width, uint16_t height, File& image) override;
  void standby() override { _hw.standby(); }

private:
  CustomSX1262& _hw;

  void sendCallsignMorse(MorseClient& morse, const char* callsign, uint8_t repeats);
};
