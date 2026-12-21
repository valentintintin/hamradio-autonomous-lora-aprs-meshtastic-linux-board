#pragma once

#include "aprs/I433RadioHw.h"
#include <helpers/radiolib/CustomSX1262Wrapper.h>
#include "fm/FmGen.h"

class Radio433HwReal : public I433RadioHw {
public:
  explicit Radio433HwReal(CustomSX1262& hw) : _hw(hw) {}

  bool switchToFskWh65bWeather() override;
  bool switchToLora() override;
  bool receiveWh65bFrame(uint32_t timeoutMs, uint8_t* outBuf, float* outRssi) override;
  bool relayWh65bFrame(const uint8_t* data, size_t len, int8_t powerDbm) override;
  void transmitCw(const char* callsign, uint8_t repeats, uint8_t wpm, float freqMhz, int8_t powerDbm,
                  HeartbeatTask hb) override;
  bool transmitAfsk(const uint8_t* ax25, size_t len, float freqMhz, int8_t powerDbm, HeartbeatTask hb) override;
  void standby() override { _hw.standby(); }

private:
  CustomSX1262& _hw;

  // Porteuse + moteur FM le temps de `fill`, qui pose les événements dans le moteur.
  typedef void (*FmFill)(FmSink& out, const void* arg);
  bool emitFm(float freqMhz, int8_t powerDbm, HeartbeatTask hb, FmFill fill, const void* arg);
};
