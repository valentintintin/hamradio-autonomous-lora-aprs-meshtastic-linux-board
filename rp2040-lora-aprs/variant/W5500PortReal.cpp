#include "W5500PortReal.h"
#include "Spi433Bus.h"
#include "hal/gpio/Tca9555Hal.h"

extern Tca9555Hal relay_expander;

#define TCA9555_PORT1_FIRST_PIN 8

void W5500PortReal::transfer(const uint8_t header[3], const uint8_t* tx, uint8_t* rx, size_t len) {
  spi433Lock();
  SPI.beginTransaction(SPI433_SETTINGS);
  digitalWrite(P_ETH_CS, LOW);
  SPI.transfer(header, nullptr, 3);
  SPI.transfer(tx, rx, len);
  digitalWrite(P_ETH_CS, HIGH);
  SPI.endTransaction();
  spi433Unlock();
}

// RST partage sa ligne avec l'INT du TCA9555 (sortie à collecteur ouvert, pull-up R40) : on tire à 0 ou on relâche,
// jamais de niveau haut forcé.
void W5500PortReal::hardReset() {
  spi433Begin();  // radio 433 désactivée : personne n'a encore démarré le bus
  pinMode(P_ETH_INT, INPUT_PULLUP);
  digitalWrite(P_ETH_RESET, LOW);
  pinMode(P_ETH_RESET, OUTPUT);
  delay(2);
  pinMode(P_ETH_RESET, INPUT_PULLUP);
  delay(1);
  if (digitalRead(P_ETH_RESET) == LOW) {
    // Le TCA9555 signale un changement d'entrée et garde le W5500 en reset : lire son port 1 relâche la ligne.
    bool level;
    relay_expander.readPin(TCA9555_PORT1_FIRST_PIN, level);
  }
  delay(50);  // la puce demande 1 ms ; marge pour le RC de RST des modules
}

bool W5500PortReal::interruptActive() {
  return digitalRead(P_ETH_INT) == LOW;
}
