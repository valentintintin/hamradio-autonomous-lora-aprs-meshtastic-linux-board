#include "EthHwSim.h"
#include <arpa/inet.h>
#include <errno.h>
#include <fcntl.h>
#include <sys/socket.h>
#include <unistd.h>

#define SIM_PORT_OFFSET 8000

bool EthHwSim::begin(const EthConfig&) {
  for (uint8_t s = 0; s < ETH_SOCKETS; s++) {
    close(s);
  }
  _phy_on = true;
  return true;
}

// Comme la puce : un socket écoute, puis devient la connexion elle-même.
EthSocketState EthHwSim::state(uint8_t s) {
  if (_fd[s] < 0 && _listen_fd[s] >= 0) {
    _fd[s] = accept4(_listen_fd[s], nullptr, nullptr, SOCK_NONBLOCK);
    if (_fd[s] < 0) {
      return EthSocketState::Listening;
    }
    ::close(_listen_fd[s]);
    _listen_fd[s] = -1;
  }
  if (_fd[s] < 0) {
    return EthSocketState::Closed;
  }
  char c;
  return recv(_fd[s], &c, 1, MSG_PEEK) == 0 ? EthSocketState::PeerClosed : EthSocketState::Connected;
}

bool EthHwSim::listen(uint8_t s, uint16_t port) {
  close(s);
  const int fd = socket(AF_INET, SOCK_STREAM | SOCK_NONBLOCK, 0);
  const int on = 1;
  setsockopt(fd, SOL_SOCKET, SO_REUSEADDR, &on, sizeof(on));
  setsockopt(fd, SOL_SOCKET, SO_REUSEPORT, &on, sizeof(on));  // plusieurs sockets sur le port 80
  sockaddr_in addr = {};
  addr.sin_family = AF_INET;
  addr.sin_port = htons(port + SIM_PORT_OFFSET);
  addr.sin_addr.s_addr = htonl(INADDR_LOOPBACK);
  if (bind(fd, (sockaddr*)&addr, sizeof(addr)) != 0 || ::listen(fd, 1) != 0) {
    ::close(fd);
    return false;
  }
  _listen_fd[s] = fd;
  return true;
}

size_t EthHwSim::read(uint8_t s, uint8_t* buf, size_t len) {
  const ssize_t n = recv(_fd[s], buf, len, 0);
  return n > 0 ? (size_t)n : 0;
}

int EthHwSim::write(uint8_t s, const uint8_t* buf, size_t len) {
  const ssize_t n = send(_fd[s], buf, len, MSG_NOSIGNAL);
  if (n < 0) {
    return errno == EAGAIN ? 0 : -1;
  }
  return n == (ssize_t)len ? 1 : -1;
}

int EthHwSim::flush(uint8_t s) {
  return _fd[s] >= 0 ? 1 : -1;
}

void EthHwSim::close(uint8_t s) {
  if (_fd[s] >= 0) {
    ::close(_fd[s]);
  }
  if (_listen_fd[s] >= 0) {
    ::close(_listen_fd[s]);
  }
  _fd[s] = -1;
  _listen_fd[s] = -1;
}
