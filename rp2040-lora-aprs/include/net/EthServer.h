#pragma once

#include <Print.h>
#include "hal/net/IEthHw.h"
#include "net/HttpRequest.h"

#define TELNET_PORT 23
#define HTTP_PORT   80
#define TELNET_SOCKET 0  // les autres sockets servent HTTP (un navigateur ouvre plusieurs connexions à la fois)

#define TELNET_LINE_MAX     160
#define TELNET_IDLE_MS      (5UL * 60UL * 1000UL)
#define HTTP_IDLE_MS        5000
#define ETH_CLOSE_WAIT_MS   1000  // fermeture propre, au-delà : forcée
// Attente cumulée d'un client lent pendant une réponse. La commande peut tenir le verrou APRS pendant ce temps :
// avec un historique complet (~13 s), rester loin des 60 s de la tâche beacon (task_watchdog.cpp).
#define ETH_WRITE_WAIT_MS   8000

// Écrit une réponse dans un socket. Après une erreur ou un client trop lent, le reste est jeté.
class EthPrint : public Print {
public:
  void begin(IEthHw& hw, uint8_t socket);
  size_t write(uint8_t c) override;
  size_t write(const uint8_t* buf, size_t len) override;
  using Print::write;
  bool finish();  // tout envoyer ; false : réponse incomplète

private:
  IEthHw* _hw = nullptr;
  uint8_t _socket = 0;
  bool _failed = false;
  uint32_t _waited_ms = 0;
  size_t _len = 0;
  uint8_t _buf[128];

  void push(const uint8_t* buf, size_t len);
  bool waitABit();
};

// Commande reçue par le réseau : écrit la réponse dans `out`.
typedef void (*EthCommandFn)(char* cmd, Print& out);

// Telnet (une ligne = une commande) et HTTP au-dessus des sockets de la puce. Tout tourne dans la tâche cli.
class EthServer {
public:
  EthServer(IEthHw& hw, EthCommandFn run) : _hw(&hw), _run(run) {}

  void poll(uint32_t now);
  void closeAll();
  uint8_t clientCount() const;

private:
  struct Connection {
    bool open;
    bool closing;
    uint32_t last_ms;  // dernière activité, ou début de la fermeture
  };

  IEthHw* _hw;
  EthCommandFn _run;
  Connection _conn[ETH_SOCKETS] = {};
  EthPrint _out;
  HttpRequest _http[ETH_SOCKETS - 1];
  char _line[TELNET_LINE_MAX] = {};
  size_t _line_len = 0;
  uint8_t _telnet_skip = 0;  // octets de négociation telnet encore à ignorer

  void pollSocket(uint8_t s, uint32_t now);
  void onOpen(uint8_t s);
  bool onData(uint8_t s, const uint8_t* data, size_t len);
  bool onTelnet(const uint8_t* data, size_t len);
  void onHttp(uint8_t s, HttpRequest& request);
  void startClosing(uint8_t s, uint32_t now);
};
