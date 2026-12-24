#include "hal/net/W5500.h"
#include <string.h>

// Registres communs (bloc 0). Noms de la documentation du W5500.
#define COMMON      0
#define REG_GAR     0x0001  // passerelle
#define REG_SUBR    0x0005  // masque
#define REG_SHAR    0x0009  // adresse MAC
#define REG_SIPR    0x000F  // adresse IP
#define REG_SIMR    0x0018  // sockets autorisés à activer INT
#define REG_PHYCFGR 0x002E
#define REG_VERSION 0x0039

// Registres d'un socket.
#define Sn_MR       0x00
#define Sn_CR       0x01
#define Sn_IR       0x02
#define Sn_SR       0x03
#define Sn_PORT     0x04
#define Sn_RXBUF    0x1E
#define Sn_TXBUF    0x1F
#define Sn_TX_FSR   0x20
#define Sn_TX_WR    0x24
#define Sn_RX_RSR   0x26
#define Sn_RX_RD    0x28
#define Sn_IMR      0x2C
#define Sn_KPALVTR  0x2F

#define CR_OPEN     0x01
#define CR_LISTEN   0x02
#define CR_DISCON   0x08
#define CR_CLOSE    0x10
#define CR_SEND     0x20
#define CR_RECV     0x40

#define IR_SENDOK   0x10
#define IR_EVENTS   0x0F  // connexion, déconnexion, réception, délai dépassé

#define SR_CLOSED      0x00
#define SR_INIT        0x13
#define SR_LISTEN      0x14
#define SR_ESTABLISHED 0x17
#define SR_CLOSE_WAIT  0x1C

#define MR_TCP_NO_DELAYED_ACK 0x21
#define KEEPALIVE_30S         6  // unité : 5 s

// PHY : bit 7 = pas de reset, bit 6 = mode choisi ici et non par les broches PMODE, bits 5-3 = mode.
// 10 Mbit/s half duplex, sans négociation : moins de courant ; un switch qui n'obtient pas de réponse à sa
// négociation passe en half, forcer le full donnerait des collisions.
#define PHY_RUN        0x80
#define PHY_10M_HALF   0x40
#define PHY_POWER_DOWN 0x70
#define PHY_LINK       0x01

#define BUFFER_KB      4  // par socket : 4 x 4 Ko = les 16 Ko de la puce, dans chaque sens
#define CHIP_SOCKETS   8
#define COMMAND_TRIES  100

static_assert(ETH_SOCKETS * BUFFER_KB == 16, "La puce a 16 Ko par sens");

static uint8_t regBlock(uint8_t s) { return 4 * s + 1; }
static uint8_t txBlock(uint8_t s) { return 4 * s + 2; }
static uint8_t rxBlock(uint8_t s) { return 4 * s + 3; }

void W5500::readBlock(uint8_t block, uint16_t addr, uint8_t* buf, size_t len) {
  const uint8_t header[3] = {(uint8_t)(addr >> 8), (uint8_t)addr, (uint8_t)(block << 3)};
  _port->transfer(header, nullptr, buf, len);
}

void W5500::writeBlock(uint8_t block, uint16_t addr, const uint8_t* buf, size_t len) {
  const uint8_t header[3] = {(uint8_t)(addr >> 8), (uint8_t)addr, (uint8_t)(block << 3 | 0x04)};
  _port->transfer(header, buf, nullptr, len);
}

uint8_t W5500::read8(uint8_t block, uint16_t addr) {
  uint8_t value = 0;
  readBlock(block, addr, &value, 1);
  return value;
}

uint16_t W5500::read16(uint8_t block, uint16_t addr) {
  uint8_t b[2] = {};
  readBlock(block, addr, b, 2);
  return (uint16_t)(b[0] << 8 | b[1]);
}

// Compteurs que la puce modifie pendant la lecture : deux lectures égales, sinon 0 (« rien », on repassera).
uint16_t W5500::readLive16(uint8_t block, uint16_t addr) {
  uint16_t previous = read16(block, addr);
  for (uint8_t i = 0; i < 5; i++) {
    const uint16_t value = read16(block, addr);
    if (value == previous) {
      return value;
    }
    previous = value;
  }
  return 0;
}

void W5500::write8(uint8_t block, uint16_t addr, uint8_t value) {
  writeBlock(block, addr, &value, 1);
}

void W5500::write16(uint8_t block, uint16_t addr, uint16_t value) {
  const uint8_t b[2] = {(uint8_t)(value >> 8), (uint8_t)value};
  writeBlock(block, addr, b, 2);
}

// La puce remet CR à 0 quand elle a pris la commande. Borné : une puce muette ne bloque pas la tâche.
bool W5500::command(uint8_t s, uint8_t cmd) {
  write8(regBlock(s), Sn_CR, cmd);
  for (uint8_t i = 0; i < COMMAND_TRIES; i++) {
    if (read8(regBlock(s), Sn_CR) == 0) {
      return true;
    }
  }
  return false;
}

void W5500::forget(uint8_t s) {
  _pending[s] = 0;
  _sending[s] = false;
}

bool W5500::begin(const EthConfig& config) {
  _port->hardReset();
  if (read8(COMMON, REG_VERSION) != 4) {
    return false;
  }
  memcpy(_ip, config.ip, sizeof(_ip));
  writeBlock(COMMON, REG_SHAR, config.mac, sizeof(config.mac));
  writeBlock(COMMON, REG_GAR, config.gateway, sizeof(config.gateway));
  writeBlock(COMMON, REG_SUBR, config.mask, sizeof(config.mask));
  writeBlock(COMMON, REG_SIPR, config.ip, sizeof(config.ip));

  // Les sockets inutilisés d'abord : le total ne doit jamais dépasser 16 Ko.
  for (int s = CHIP_SOCKETS - 1; s >= 0; s--) {
    const uint8_t kb = s < ETH_SOCKETS ? BUFFER_KB : 0;
    write8(regBlock(s), Sn_RXBUF, kb);
    write8(regBlock(s), Sn_TXBUF, kb);
  }
  for (uint8_t s = 0; s < ETH_SOCKETS; s++) {
    write8(regBlock(s), Sn_IMR, IR_EVENTS);
    forget(s);
  }
  write8(COMMON, REG_SIMR, (1 << ETH_SOCKETS) - 1);
  setPhyPower(true);
  return isAlive();
}

bool W5500::isAlive() {
  uint8_t ip[4] = {};
  readBlock(COMMON, REG_SIPR, ip, sizeof(ip));
  return read8(COMMON, REG_VERSION) == 4 && memcmp(ip, _ip, sizeof(ip)) == 0;
}

bool W5500::isLinkUp() {
  return read8(COMMON, REG_PHYCFGR) & PHY_LINK;
}

// Le nouveau mode n'est pris en compte qu'au reset du PHY (bit 7 à 0 puis à 1).
void W5500::setPhyPower(bool on) {
  const uint8_t mode = on ? PHY_10M_HALF : PHY_POWER_DOWN;
  write8(COMMON, REG_PHYCFGR, mode);
  write8(COMMON, REG_PHYCFGR, mode | PHY_RUN);
}

EthSocketState W5500::state(uint8_t s) {
  switch (read8(regBlock(s), Sn_SR)) {
    case SR_CLOSED:      return EthSocketState::Closed;
    case SR_LISTEN:      return EthSocketState::Listening;
    case SR_ESTABLISHED: return EthSocketState::Connected;
    case SR_CLOSE_WAIT:  return EthSocketState::PeerClosed;
    default:             return EthSocketState::Busy;
  }
}

bool W5500::listen(uint8_t s, uint16_t port) {
  forget(s);
  write8(regBlock(s), Sn_MR, MR_TCP_NO_DELAYED_ACK);
  write16(regBlock(s), Sn_PORT, port);
  write8(regBlock(s), Sn_KPALVTR, KEEPALIVE_30S);  // libère le socket d'un client disparu
  write8(regBlock(s), Sn_IR, 0xFF);
  if (!command(s, CR_OPEN) || read8(regBlock(s), Sn_SR) != SR_INIT || !command(s, CR_LISTEN)) {
    close(s);
    return false;
  }
  return true;
}

size_t W5500::read(uint8_t s, uint8_t* buf, size_t len) {
  // Avant de lire le compteur : un octet arrivé entre les deux réactive INT, rien n'est perdu.
  write8(regBlock(s), Sn_IR, IR_EVENTS);
  const uint16_t available = readLive16(regBlock(s), Sn_RX_RSR);
  if (available == 0) {
    return 0;
  }
  if (len > available) {
    len = available;
  }
  const uint16_t pos = read16(regBlock(s), Sn_RX_RD);
  readBlock(rxBlock(s), pos, buf, len);  // la puce gère le retour au début du tampon
  write16(regBlock(s), Sn_RX_RD, pos + len);
  return command(s, CR_RECV) ? len : 0;
}

bool W5500::canSend(uint8_t s) {
  const EthSocketState st = state(s);
  return st == EthSocketState::Connected || st == EthSocketState::PeerClosed;
}

bool W5500::sendDone(uint8_t s) {
  if (_sending[s] && (read8(regBlock(s), Sn_IR) & IR_SENDOK)) {
    write8(regBlock(s), Sn_IR, IR_SENDOK);
    _sending[s] = false;
  }
  return !_sending[s];
}

// Dépose dans le tampon de la puce sans envoyer : une réponse part en quelques gros paquets, pas ligne par ligne.
int W5500::write(uint8_t s, const uint8_t* buf, size_t len) {
  if (!canSend(s)) {
    return -1;
  }
  if (!sendDone(s)) {
    return 0;
  }
  if (_pending[s] + len > readLive16(regBlock(s), Sn_TX_FSR)) {
    return flush(s) < 0 ? -1 : 0;
  }
  const uint16_t pos = read16(regBlock(s), Sn_TX_WR);
  writeBlock(txBlock(s), pos, buf, len);
  write16(regBlock(s), Sn_TX_WR, pos + len);
  _pending[s] += len;
  return 1;
}

int W5500::flush(uint8_t s) {
  if (!canSend(s)) {
    return -1;
  }
  if (!sendDone(s)) {
    return 0;
  }
  if (_pending[s] == 0) {
    return 1;
  }
  _pending[s] = 0;
  _sending[s] = true;
  return command(s, CR_SEND) ? 0 : -1;
}

void W5500::disconnect(uint8_t s) {
  command(s, CR_DISCON);
}

void W5500::close(uint8_t s) {
  command(s, CR_CLOSE);
  write8(regBlock(s), Sn_IR, 0xFF);
  forget(s);
}
