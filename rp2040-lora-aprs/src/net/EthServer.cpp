#include "net/EthServer.h"
#include "net/WebPage.h"
#include "radio/Radio433Jobs.h"
#include "tasks/task_heartbeat.h"
#include <Arduino.h>
#include <string.h>

// ---------- EthPrint ----------

void EthPrint::begin(IEthHw& hw, uint8_t socket) {
  _hw = &hw;
  _socket = socket;
  _failed = false;
  _waited_ms = 0;
  _len = 0;
}

bool EthPrint::waitABit() {
  if (_waited_ms >= ETH_WRITE_WAIT_MS) {
    _failed = true;
    return false;
  }
  heartbeat(HB_CLI);  // attente bornée ci-dessus : pas un blocage
  const uint32_t start = millis();
  vTaskDelay(pdMS_TO_TICKS(1));
  const uint32_t elapsed = millis() - start;
  _waited_ms += elapsed ? elapsed : 1;
  return true;
}

void EthPrint::push(const uint8_t* buf, size_t len) {
  while (!_failed) {
    const int r = _hw->write(_socket, buf, len);
    if (r > 0) {
      return;
    }
    if (r < 0) {
      _failed = true;
    } else {
      waitABit();
    }
  }
}

size_t EthPrint::write(uint8_t c) {
  return write(&c, 1);
}

size_t EthPrint::write(const uint8_t* buf, size_t len) {
  for (size_t i = 0; i < len; i++) {
    _buf[_len++] = buf[i];
    if (_len == sizeof(_buf)) {
      push(_buf, _len);
      _len = 0;
    }
  }
  return len;  // même après un échec : l'appelant n'a rien à refaire
}

bool EthPrint::finish() {
  if (_len > 0) {
    push(_buf, _len);
    _len = 0;
  }
  while (!_failed) {
    const int r = _hw->flush(_socket);
    if (r > 0) {
      return true;
    }
    if (r < 0) {
      _failed = true;
    } else {
      waitABit();
    }
  }
  return false;
}

// ---------- EthServer ----------

void EthServer::closeAll() {
  for (uint8_t s = 0; s < ETH_SOCKETS; s++) {
    _hw->close(s);
    _conn[s] = {};
  }
}

uint8_t EthServer::clientCount() const {
  uint8_t n = 0;
  for (uint8_t s = 0; s < ETH_SOCKETS; s++) {
    n += _conn[s].open ? 1 : 0;
  }
  return n;
}

void EthServer::poll(uint32_t now) {
  for (uint8_t s = 0; s < ETH_SOCKETS; s++) {
    pollSocket(s, now);
  }
}

void EthServer::startClosing(uint8_t s, uint32_t now) {
  _hw->disconnect(s);
  _conn[s].closing = true;
  _conn[s].last_ms = now;
}

void EthServer::pollSocket(uint8_t s, uint32_t now) {
  Connection& c = _conn[s];
  const EthSocketState st = _hw->state(s);

  if (st == EthSocketState::Closed) {
    c = {};
    _hw->listen(s, s == TELNET_SOCKET ? TELNET_PORT : HTTP_PORT);
    return;
  }
  if (st == EthSocketState::Listening) {
    c = {};
    return;
  }
  if (c.closing) {
    if (now - c.last_ms >= ETH_CLOSE_WAIT_MS) {
      _hw->close(s);  // remis en écoute au prochain tour
    }
    return;
  }
  if (st == EthSocketState::Busy) {
    return;  // la puce abandonne seule au bout de ses propres délais
  }

  if (!c.open) {
    c.open = true;
    c.last_ms = now;
    onOpen(s);
  }

  static uint8_t buf[128];  // tâche cli seulement
  size_t n;
  while ((n = _hw->read(s, buf, sizeof(buf))) > 0) {
    c.last_ms = now;
    if (!onData(s, buf, n)) {
      startClosing(s, millis());
      return;
    }
  }

  const uint32_t idle_max = s == TELNET_SOCKET ? TELNET_IDLE_MS : HTTP_IDLE_MS;
  if (st == EthSocketState::PeerClosed || now - c.last_ms >= idle_max) {
    startClosing(s, now);
  }
}

void EthServer::onOpen(uint8_t s) {
  if (s != TELNET_SOCKET) {
    _http[s - 1].reset();
    return;
  }
  _line_len = 0;
  _telnet_skip = 0;
  _out.begin(*_hw, s);
  _out.println("Répéteur prêt. Tapez 'help'.");
  _out.finish();
}

// false : connexion à fermer.
bool EthServer::onData(uint8_t s, const uint8_t* data, size_t len) {
  if (s == TELNET_SOCKET) {
    return onTelnet(data, len);
  }
  HttpRequest& request = _http[s - 1];
  for (size_t i = 0; i < len; i++) {
    if (request.feed((char)data[i])) {
      onHttp(s, request);
      return false;
    }
  }
  return true;
}

#define TELNET_IAC 255

// Les clients telnet ouvrent par une négociation (IAC, verbe, option) : ignorée, ils se rabattent sur le mode ligne.
bool EthServer::onTelnet(const uint8_t* data, size_t len) {
  for (size_t i = 0; i < len; i++) {
    const char c = (char)data[i];
    if (_telnet_skip > 0) {
      _telnet_skip--;
    } else if (data[i] == TELNET_IAC) {
      _telnet_skip = 2;
    } else if (c == '\n') {
      _line[_line_len] = '\0';
      _line_len = 0;
      _out.begin(*_hw, TELNET_SOCKET);
      _run(_line, _out);
      if (!_out.finish()) {
        return false;
      }
    } else if (c != '\r' && c != '\0' && _line_len < sizeof(_line) - 1) {
      _line[_line_len++] = c;
    }
  }
  return true;
}

static void httpHeader(Print& out, const char* status, const char* type) {
  out.print("HTTP/1.0 ");
  out.print(status);
  out.print("\r\nContent-Type: ");
  out.print(type);
  out.print("; charset=utf-8\r\nCache-Control: no-store\r\nConnection: close\r\n\r\n");
}

static void httpError(Print& out, int code) {
  const char* status = "400 Bad Request";
  if (code == 404) status = "404 Not Found";
  if (code == 405) status = "405 Method Not Allowed";
  if (code == 411) status = "411 Length Required";
  if (code == 413) status = "413 Payload Too Large";
  httpHeader(out, status, "text/plain");
  out.println(status);
}

static void httpImageHeader(Print& out, uint32_t size, uint32_t) {
  out.printf("HTTP/1.0 200 OK\r\nContent-Type: image/webp\r\nContent-Length: %lu\r\nCache-Control: no-store\r\n"
             "Connection: close\r\n\r\n", (unsigned long)size);
}

void EthServer::onHttp(uint8_t s, HttpRequest& request) {
  static char json[] = "json";  // _run modifie son argument
  static char list[] = "list";
  _out.begin(*_hw, s);

  if (request.error()) {
    httpError(_out, request.error());
  } else if (request.method() == HttpMethod::Post) {
    httpHeader(_out, "200 OK", "text/plain");
    request.body()[strcspn(request.body(), "\r\n")] = '\0';  // une requête = une commande
    _run(request.body(), _out);
  } else if (request.method() != HttpMethod::Get) {
    httpError(_out, 405);
  } else if (strcmp(request.path(), "/") == 0) {
    httpHeader(_out, "200 OK", "text/html");
    _out.print(WEB_PAGE);
  } else if (strcmp(request.path(), "/status") == 0) {
    httpHeader(_out, "200 OK", "application/json");
    _run(json, _out);
  } else if (strcmp(request.path(), "/config") == 0) {
    httpHeader(_out, "200 OK", "text/plain");
    _run(list, _out);
  } else if (strcmp(request.path(), "/img.webp") == 0) {
    if (imageRomRead(_out, httpImageHeader)) {
      httpError(_out, 404);  // pas d'image, ou opération image en cours
    }
  } else {
    httpError(_out, 404);
  }
  _out.finish();
}
