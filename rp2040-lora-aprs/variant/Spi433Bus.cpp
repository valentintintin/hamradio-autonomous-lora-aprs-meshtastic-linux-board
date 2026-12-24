#include "Spi433Bus.h"

static SemaphoreHandle_t bus_mutex = nullptr;
static bool started = false;

// Première fois dans setup(), avant la création des tâches : pas de course.
void spi433Begin() {
  if (started) {
    return;
  }
  bus_mutex = xSemaphoreCreateMutex();

  // Aucun des deux esclaves ne doit être sélectionné pendant que l'autre démarre.
  pinMode(P_APRS_NSS, OUTPUT);
  digitalWrite(P_APRS_NSS, HIGH);
  pinMode(P_ETH_CS, OUTPUT);
  digitalWrite(P_ETH_CS, HIGH);

  SPI.setSCK(P_APRS_SCLK);
  SPI.setTX(P_APRS_MOSI);
  SPI.setRX(P_APRS_MISO);
  SPI.begin(false);
  started = true;
}

void spi433Lock() {
  xSemaphoreTake(bus_mutex, portMAX_DELAY);
}

void spi433Unlock() {
  xSemaphoreGive(bus_mutex);
}
