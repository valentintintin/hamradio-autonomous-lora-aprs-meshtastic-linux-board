#pragma once

#include "hal/net/W5500.h"

// W5500 sur le SPI de la radio 433 (verrou de Spi433Bus). Câblage : docs/CARTES.md.
class W5500PortReal : public IW5500Port {
public:
  void transfer(const uint8_t header[3], const uint8_t* tx, uint8_t* rx, size_t len) override;
  void hardReset() override;
  bool interruptActive() override;
};
