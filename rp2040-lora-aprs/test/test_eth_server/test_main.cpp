// Telnet et HTTP au-dessus d'une puce factice : connexions, délais, client lent ou disparu.
#include <unity.h>
#include "net/EthServer.h"
#include <string>
#include <vector>
#include <stdlib.h>
#include <sys/stat.h>

struct FakeEth : IEthHw {
  EthSocketState st[ETH_SOCKETS];
  uint16_t port[ETH_SOCKETS];
  std::string in[ETH_SOCKETS], out[ETH_SOCKETS];
  int write_result = 1;
  int disconnects = 0, closes = 0;
  bool ghost = false;  // le client ne répond plus : la fermeture propre n'aboutit pas

  void clear() {
    for (int s = 0; s < ETH_SOCKETS; s++) { st[s] = EthSocketState::Closed; port[s] = 0; in[s].clear(); out[s].clear(); }
    write_result = 1; disconnects = closes = 0; ghost = false;
  }
  bool begin(const EthConfig&) override { return true; }
  bool isAlive() override { return true; }
  bool isLinkUp() override { return true; }
  void setPhyPower(bool) override {}
  bool eventPending() override { return true; }
  EthSocketState state(uint8_t s) override { return st[s]; }
  bool listen(uint8_t s, uint16_t p) override { st[s] = EthSocketState::Listening; port[s] = p; return true; }
  size_t read(uint8_t s, uint8_t* buf, size_t len) override {
    const size_t n = in[s].copy((char*)buf, len);
    in[s].erase(0, n);
    return n;
  }
  int write(uint8_t s, const uint8_t* buf, size_t len) override {
    if (write_result > 0) out[s].append((const char*)buf, len);
    return write_result;
  }
  int flush(uint8_t) override { return write_result; }
  void disconnect(uint8_t s) override { disconnects++; st[s] = ghost ? EthSocketState::Busy : EthSocketState::Closed; }
  void close(uint8_t s) override { closes++; st[s] = EthSocketState::Closed; }
};

static FakeEth hw;
static std::vector<std::string> commands;
static void run(char* cmd, Print& out) {
  commands.push_back(cmd);
  if (strcmp(cmd, "gros") == 0) for (int i = 0; i < 1000; i++) out.print("0123456789");
  else out.printf("[%s]", cmd);
}

static EthServer* server;

void setUp() {
  hw.clear();
  commands.clear();
  static EthServer s(hw, run);
  server = &s;
  server->closeAll();
  server->poll(0);  // tous les sockets en écoute
}
void tearDown() {}

static void connect(int s, const char* data = "") { hw.st[s] = EthSocketState::Connected; hw.in[s] = data; }
static bool has(int s, const char* text) { return hw.out[s].find(text) != std::string::npos; }

static void test_listens_on_all_sockets() {
  TEST_ASSERT_EQUAL(23, hw.port[0]);
  for (int s = 1; s < ETH_SOCKETS; s++) TEST_ASSERT_EQUAL(80, hw.port[s]);
}

static void test_http_routes() {
  struct { const char* request; const char* status; const char* body; } cases[] = {
    {"GET /status HTTP/1.1\r\n\r\n", "200 OK", "[json]"},
    {"GET /config HTTP/1.1\r\n\r\n", "200 OK", "[list]"},
    {"GET / HTTP/1.1\r\n\r\n", "200 OK", "</html>"},
    {"POST / HTTP/1.1\r\nContent-Length: 6\r\n\r\nuptime", "200 OK", "[uptime]"},
    {"GET /favicon.ico HTTP/1.1\r\n\r\n", "404 Not Found", ""},
    {"DELETE / HTTP/1.1\r\n\r\n", "405 Method", ""},
    {"POST / HTTP/1.1\r\n\r\n", "411 Length", ""},
  };
  for (auto& c : cases) {
    hw.out[1].clear();
    connect(1, c.request);
    server->poll(10);
    TEST_ASSERT_EQUAL_MESSAGE(0, hw.out[1].find(std::string("HTTP/1.0 ") + c.status), c.request);
    TEST_ASSERT_TRUE_MESSAGE(has(1, c.body), c.request);
    TEST_ASSERT_TRUE_MESSAGE(hw.st[1] == EthSocketState::Closed, c.request);
    server->poll(20);
    TEST_ASSERT_TRUE(hw.st[1] == EthSocketState::Listening);
  }
}

static void test_http_split_request() {
  connect(1, "POST / HTTP/1.1\r\nContent-Le");
  server->poll(10);
  hw.in[1] = "ngth: 6\r\n\r\nupt";
  server->poll(20);
  TEST_ASSERT_EQUAL(0, (int)commands.size());
  hw.in[1] = "ime";
  server->poll(30);
  TEST_ASSERT_EQUAL(1, (int)commands.size());
  TEST_ASSERT_TRUE(has(1, "[uptime]"));
}

static void test_http_post_runs_first_line_only() {
  connect(1, "POST / HTTP/1.1\r\nContent-Length: 13\r\n\r\nuptime\nreboot");
  server->poll(10);
  TEST_ASSERT_EQUAL(1, (int)commands.size());
  TEST_ASSERT_EQUAL_STRING("uptime", commands[0].c_str());
}

static void test_http_parallel_connections_do_not_mix() {
  connect(1, "GET /sta");
  connect(2, "GET /con");
  server->poll(10);
  hw.in[1] = "tus HTTP/1.1\r\n\r\n";
  hw.in[2] = "fig HTTP/1.1\r\n\r\n";
  server->poll(20);
  TEST_ASSERT_TRUE(has(1, "[json]"));
  TEST_ASSERT_TRUE(has(2, "[list]"));
}

static void test_http_silent_client_closed() {
  connect(1);
  server->poll(10);
  server->poll(10 + HTTP_IDLE_MS - 1);
  TEST_ASSERT_EQUAL(0, hw.disconnects);
  server->poll(10 + HTTP_IDLE_MS);
  TEST_ASSERT_EQUAL(1, hw.disconnects);
}

static void test_telnet_lines() {
  connect(0, "upt");
  server->poll(10);
  TEST_ASSERT_TRUE(has(0, "help"));  // accueil
  hw.in[0] = "ime\r\nversion\r\n";
  server->poll(20);
  TEST_ASSERT_EQUAL(2, (int)commands.size());
  TEST_ASSERT_EQUAL_STRING("uptime", commands[0].c_str());
  TEST_ASSERT_EQUAL_STRING("version", commands[1].c_str());
  TEST_ASSERT_TRUE(hw.st[0] == EthSocketState::Connected);
  TEST_ASSERT_EQUAL(1, server->clientCount());
}

static void test_telnet_negotiation_ignored() {
  connect(0, "\xFF\xFD\x03\xFF\xFB\x18uptime\r\n");
  server->poll(10);
  TEST_ASSERT_EQUAL(1, (int)commands.size());
  TEST_ASSERT_EQUAL_STRING("uptime", commands[0].c_str());
}

static void test_telnet_long_line_cut() {
  connect(0);
  hw.in[0] = std::string(1000, 'x') + "\nuptime\n";
  server->poll(10);
  TEST_ASSERT_EQUAL(2, (int)commands.size());
  TEST_ASSERT_EQUAL(TELNET_LINE_MAX - 1, (int)commands[0].size());
  TEST_ASSERT_EQUAL_STRING("uptime", commands[1].c_str());
}

static void test_telnet_new_client_starts_clean() {
  connect(0, "relay 1 o");
  server->poll(10);
  hw.st[0] = EthSocketState::Closed;
  server->poll(20);
  connect(0, "uptime\n");
  server->poll(30);
  TEST_ASSERT_EQUAL(1, (int)commands.size());
  TEST_ASSERT_EQUAL_STRING("uptime", commands[0].c_str());
}

static void test_telnet_idle_closed() {
  connect(0);
  server->poll(10);
  server->poll(10 + TELNET_IDLE_MS - 1);
  TEST_ASSERT_EQUAL(0, hw.disconnects);
  server->poll(10 + TELNET_IDLE_MS);
  TEST_ASSERT_EQUAL(1, hw.disconnects);
}

static void test_peer_closed_still_answered() {
  connect(0, "uptime\n");
  hw.st[0] = EthSocketState::PeerClosed;  // echo uptime | nc
  server->poll(10);
  TEST_ASSERT_TRUE(has(0, "[uptime]"));
  TEST_ASSERT_EQUAL(1, hw.disconnects);
}

static void test_slow_client_bounded() {
  hw.write_result = 0;  // tampon plein pour toujours
  connect(1, "POST / HTTP/1.1\r\nContent-Length: 4\r\n\r\ngros");
  const unsigned long start = millis();
  server->poll(10);
  const unsigned long elapsed = millis() - start;
  TEST_ASSERT_GREATER_OR_EQUAL(ETH_WRITE_WAIT_MS - 100, elapsed);
  TEST_ASSERT_LESS_THAN(ETH_WRITE_WAIT_MS + 1500, elapsed);  // une seule attente pour toute la réponse
  TEST_ASSERT_EQUAL(1, hw.disconnects);
}

static void test_lost_client_does_not_wait() {
  hw.write_result = -1;
  connect(1, "POST / HTTP/1.1\r\nContent-Length: 4\r\n\r\ngros");
  const unsigned long start = millis();
  server->poll(10);
  TEST_ASSERT_LESS_THAN(500, millis() - start);
}

static void test_close_forced_when_peer_vanished() {
  hw.ghost = true;
  connect(1, "GET /status HTTP/1.1\r\n\r\n");
  server->poll(10);
  hw.closes = 0;
  server->poll(millis());
  TEST_ASSERT_EQUAL(0, hw.closes);
  server->poll(millis() + ETH_CLOSE_WAIT_MS + 10);
  TEST_ASSERT_EQUAL(1, hw.closes);
  server->poll(millis() + ETH_CLOSE_WAIT_MS + 20);
  TEST_ASSERT_TRUE(hw.st[1] == EthSocketState::Listening);
}

static void test_large_answer_complete() {
  connect(1, "POST / HTTP/1.1\r\nContent-Length: 4\r\n\r\ngros");
  server->poll(10);
  const size_t body = hw.out[1].find("\r\n\r\n") + 4;
  TEST_ASSERT_EQUAL(10000, (int)(hw.out[1].size() - body));
}

static void test_http_image() {
  char dir[] = "/tmp/eth_img_XXXXXX";
  TEST_ASSERT_NOT_NULL(mkdtemp(dir));
  setenv("SIM_DATA_DIR", dir, 1);
  connect(1, "GET /img.webp HTTP/1.1\r\n\r\n");
  server->poll(10);
  TEST_ASSERT_TRUE(has(1, "404 Not Found"));

  const std::string fs = std::string(dir) + "/littlefs";
  mkdir(fs.c_str(), 0700);
  const std::string image(5000, '\xFF');
  FILE* f = fopen((fs + "/img.webp").c_str(), "wb");
  TEST_ASSERT_NOT_NULL(f);
  fwrite(image.data(), 1, image.size(), f);
  fclose(f);
  server->poll(20);
  hw.out[1].clear();
  connect(1, "GET /img.webp HTTP/1.1\r\n\r\n");
  server->poll(30);
  TEST_ASSERT_TRUE(has(1, "Content-Type: image/webp\r\nContent-Length: 5000\r\n"));
  TEST_ASSERT_TRUE(hw.out[1].substr(hw.out[1].find("\r\n\r\n") + 4) == image);
}

int main() {
  UNITY_BEGIN();
  RUN_TEST(test_listens_on_all_sockets);
  RUN_TEST(test_http_routes);
  RUN_TEST(test_http_split_request);
  RUN_TEST(test_http_post_runs_first_line_only);
  RUN_TEST(test_http_parallel_connections_do_not_mix);
  RUN_TEST(test_http_silent_client_closed);
  RUN_TEST(test_telnet_lines);
  RUN_TEST(test_telnet_negotiation_ignored);
  RUN_TEST(test_telnet_long_line_cut);
  RUN_TEST(test_telnet_new_client_starts_clean);
  RUN_TEST(test_telnet_idle_closed);
  RUN_TEST(test_peer_closed_still_answered);
  RUN_TEST(test_slow_client_bounded);
  RUN_TEST(test_lost_client_does_not_wait);
  RUN_TEST(test_close_forced_when_peer_vanished);
  RUN_TEST(test_large_answer_complete);
  RUN_TEST(test_http_image);
  return UNITY_END();
}
