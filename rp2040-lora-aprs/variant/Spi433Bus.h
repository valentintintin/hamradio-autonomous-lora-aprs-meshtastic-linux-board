#pragma once

#include <Arduino.h>
#include <SPI.h>
#include <RadioLib.h>
#include <FreeRTOS.h>
#include <semphr.h>

// Bus SPI0 partagé par la radio 433 et le W5500 (Ethernet), utilisés par des tâches différentes.
// Ce verrou ne couvre qu'une transaction (quelques ms au plus). Il est distinct du verrou de l'AprsDispatcher, qui
// protège le mode de la radio et reste pris pendant toute une écoute météo, bus libre.
#define SPI433_SETTINGS SPISettings(2000000, MSBFIRST, SPI_MODE0)  // mêmes réglages partout : horloge jamais reconfigurée

void spi433Begin();  // broches, CS au repos, contrôleur ; appelable plusieurs fois
void spi433Lock();
void spi433Unlock();

// Accès SPI de RadioLib, sous le verrou du bus.
class Spi433RadioHal : public ArduinoHal {
public:
  Spi433RadioHal() : ArduinoHal(SPI, SPI433_SETTINGS) {}

  void spiBeginTransaction() override {
    spi433Lock();
    SPI.beginTransaction(SPI433_SETTINGS);
  }
  void spiEndTransaction() override {
    SPI.endTransaction();
    spi433Unlock();
  }
};
