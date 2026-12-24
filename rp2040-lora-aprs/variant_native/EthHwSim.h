#pragma once

#include "hal/net/IEthHw.h"

// Sockets du PC à la place du W5500, sur 127.0.0.1 : telnet 8023, HTTP 8080 (port réel + SIM_PORT_OFFSET).
class EthHwSim : public IEthHw {
public:
  bool begin(const EthConfig& config) override;
  bool isAlive() override { return true; }
  bool isLinkUp() override { return _phy_on; }
  void setPhyPower(bool on) override { _phy_on = on; }
  bool eventPending() override { return true; }

  EthSocketState state(uint8_t s) override;
  bool listen(uint8_t s, uint16_t port) override;
  size_t read(uint8_t s, uint8_t* buf, size_t len) override;
  int write(uint8_t s, const uint8_t* buf, size_t len) override;
  int flush(uint8_t s) override;
  void disconnect(uint8_t s) override { close(s); }
  void close(uint8_t s) override;

private:
  bool _phy_on = true;
  int _listen_fd[ETH_SOCKETS] = {-1, -1, -1, -1};
  int _fd[ETH_SOCKETS] = {-1, -1, -1, -1};
};
