#pragma once

#include "radio/I433RadioHw.h"
#include <helpers/radiolib/CustomSX1262Wrapper.h>

class Radio433HwReal : public I433RadioHw {
public:
  explicit Radio433HwReal(CustomSX1262& hw) : _hw(hw) {}

  bool switchToFskWh65bWeather() override;
  bool switchToLora() override;
  bool receiveWh65bFrame(uint32_t timeoutMs, uint8_t* outBuf, float* outRssi) override;
  bool relayWh65bFrame(const uint8_t* data, size_t len, int8_t powerDbm) override;
  bool imageFskBegin(float kbps, float devKhz, float rxBwKhz, float freqMhz, int8_t powerDbm, uint16_t preambleBits) override;
  bool imageFskStart(const uint8_t* pkt, size_t len) override;
  bool imageFskWait(uint32_t timeoutMs) override;
  void imageFskEnd() override;
  bool otaLoraBegin(float freqMhz, float bwKhz, uint8_t sf, uint8_t cr) override;
  int otaReceive(uint32_t timeoutMs, uint8_t* buf, size_t maxLen, float* rssi) override;
  bool isLoraConfigured() const { return _lora_configured; }  // faux : le dernier switchToLora() a échoué
  void standby() override { _hw.standby(); }

private:
  CustomSX1262& _hw;
  bool _lora_configured = true;
  bool _rx_armed = false;  // otaReceive : réception lancée, pas encore de paquet
};
