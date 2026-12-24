#pragma once

#include "hal/net/IEthHw.h"

// Accès à la puce : SPI et broches sur la carte, fausse puce dans les tests.
class IW5500Port {
public:
  // Une trame SPI : 3 octets d'en-tête puis len octets lus dans rx, ou écrits depuis tx (l'autre est nul).
  virtual void transfer(const uint8_t header[3], const uint8_t* tx, uint8_t* rx, size_t len) = 0;
  virtual void hardReset() = 0;       // impulsion RST et attente du redémarrage
  virtual bool interruptActive() = 0;
};

// W5500 avec sa pile TCP/IP interne : aucun tampon réseau dans la RAM du RP2040.
class W5500 : public IEthHw {
public:
  explicit W5500(IW5500Port& port) : _port(&port) {}

  bool begin(const EthConfig& config) override;
  bool isAlive() override;
  bool isLinkUp() override;
  void setPhyPower(bool on) override;
  bool eventPending() override { return _port->interruptActive(); }

  EthSocketState state(uint8_t s) override;
  bool listen(uint8_t s, uint16_t port) override;
  size_t read(uint8_t s, uint8_t* buf, size_t len) override;
  int write(uint8_t s, const uint8_t* buf, size_t len) override;
  int flush(uint8_t s) override;
  void disconnect(uint8_t s) override;
  void close(uint8_t s) override;

private:
  IW5500Port* _port;
  uint8_t _ip[4] = {};
  uint16_t _pending[ETH_SOCKETS] = {};  // octets déposés dans la puce, pas encore envoyés
  bool _sending[ETH_SOCKETS] = {};      // envoi demandé, SENDOK pas encore vu

  void readBlock(uint8_t block, uint16_t addr, uint8_t* buf, size_t len);
  void writeBlock(uint8_t block, uint16_t addr, const uint8_t* buf, size_t len);
  uint8_t read8(uint8_t block, uint16_t addr);
  uint16_t read16(uint8_t block, uint16_t addr);
  uint16_t readLive16(uint8_t block, uint16_t addr);
  void write8(uint8_t block, uint16_t addr, uint8_t value);
  void write16(uint8_t block, uint16_t addr, uint16_t value);
  bool command(uint8_t s, uint8_t cmd);
  bool canSend(uint8_t s);
  bool sendDone(uint8_t s);
  void forget(uint8_t s);
};
