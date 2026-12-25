#pragma once

#include "radio/I433RadioHw.h"

class Radio433HwSim : public I433RadioHw {
public:
  bool switchToFskWh65bWeather() override;
  bool switchToLora() override;
  bool receiveWh65bFrame(uint32_t timeoutMs, uint8_t* outBuf, float* outRssi) override;
  bool relayWh65bFrame(const uint8_t* data, size_t len, int8_t powerDbm) override;
  bool imageFskBegin(float, float, float, float, int8_t, uint16_t) override { return true; }
  bool imageFskStart(const uint8_t* pkt, size_t len) override;
  bool imageFskWait(uint32_t) override { return true; }
  void imageFskEnd() override {}
  bool otaLoraBegin(float, float, uint8_t, uint8_t) override { return true; }
  int otaReceive(uint32_t timeoutMs, uint8_t* buf, size_t maxLen, float* rssi) override;
  void standby() override {}
};
