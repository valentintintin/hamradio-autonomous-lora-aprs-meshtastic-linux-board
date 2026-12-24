#pragma once

#include <stddef.h>
#include <stdint.h>

#define ETH_SOCKETS 4

struct EthConfig {
  uint8_t mac[6];
  uint8_t ip[4];
  uint8_t mask[4];
  uint8_t gateway[4];
};

enum class EthSocketState : uint8_t {
  Closed,
  Listening,
  Connected,
  PeerClosed,  // le client a fini d'envoyer ; on peut encore lui répondre
  Busy         // ouverture ou fermeture en cours
};

// Puce Ethernet qui gère elle-même TCP/IP. Réel : W5500 ; simulateur : sockets du PC ; tests : factice.
// Un seul utilisateur : la tâche cli. Aucune méthode ne bloque plus de quelques ms, sauf begin().
class IEthHw {
public:
  virtual bool begin(const EthConfig& config) = 0;  // reset matériel puis configuration ; false : puce absente
  virtual bool isAlive() = 0;                       // répond et a gardé sa configuration
  virtual bool isLinkUp() = 0;
  virtual void setPhyPower(bool on) = 0;
  virtual bool eventPending() = 0;                  // ligne INT active

  virtual EthSocketState state(uint8_t s) = 0;
  virtual bool listen(uint8_t s, uint16_t port) = 0;
  virtual size_t read(uint8_t s, uint8_t* buf, size_t len) = 0;  // 0 : rien à lire
  // write : 1 = pris en entier, 0 = plein, réessayer, -1 = connexion perdue.
  // flush : 1 = tout est parti, 0 = en cours, -1 = connexion perdue.
  virtual int write(uint8_t s, const uint8_t* buf, size_t len) = 0;
  virtual int flush(uint8_t s) = 0;
  virtual void disconnect(uint8_t s) = 0;  // fermeture propre (FIN), à appeler après flush()
  virtual void close(uint8_t s) = 0;       // immédiate
};
