// Pilote W5500 contre une fausse puce : mêmes adresses de registres et même en-tête SPI que la documentation.
// Ne remplace pas l'essai sur carte (temps réels, câblage).
#include <unity.h>
#include "hal/net/W5500.h"
#include <cstring>
#include <string>

struct FakeChip : IW5500Port {
  uint8_t common[64];
  uint8_t regs[8][64];
  uint8_t tx[8][4096], rx[8][4096];
  std::string sent[8];
  bool present = true, stuck = false;
  int resets = 0;

  void hardReset() override {
    resets++;
    memset(common, 0, sizeof(common));
    memset(regs, 0, sizeof(regs));
    common[0x39] = 4;
    for (int s = 0; s < 8; s++) { regs[s][0x1E] = regs[s][0x1F] = 2; set16(s, 0x20, 2048); }
  }
  bool interruptActive() override { return false; }

  uint16_t get16(int s, int r) { return regs[s][r] << 8 | regs[s][r + 1]; }
  void set16(int s, int r, uint16_t v) { regs[s][r] = v >> 8; regs[s][r + 1] = v & 0xFF; }

  void transfer(const uint8_t h[3], const uint8_t* w, uint8_t* r, size_t len) override {
    if (!present) { if (r) memset(r, 0xFF, len); return; }
    const uint16_t addr = h[0] << 8 | h[1];
    const int block = h[2] >> 3;
    const bool write = h[2] & 0x04;
    TEST_ASSERT_EQUAL_MESSAGE(0, h[2] & 0x03, "mode longueur variable attendu");
    TEST_ASSERT_TRUE_MESSAGE(write ? (w && !r) : (r && !w), "sens de la trame");
    const int s = block / 4;
    for (size_t i = 0; i < len; i++) {
      uint8_t* p;
      if (block == 0) p = &common[(addr + i) % 64];
      else if (block % 4 == 1) p = &regs[s][(addr + i) % 64];
      else if (block % 4 == 2) p = &tx[s][(uint16_t)(addr + i) % 4096];
      else p = &rx[s][(uint16_t)(addr + i) % 4096];
      if (!write) { r[i] = *p; continue; }
      if (block % 4 == 1 && addr + i == 0x02) { *p &= ~w[i]; continue; }  // IR : écrire 1 efface
      *p = w[i];
      if (block % 4 == 1 && addr + i == 0x01) command(s, w[i]);
      if (block % 4 == 1 && addr + i == 0x1F) set16(s, 0x20, w[i] * 1024);
    }
  }

  void command(int s, uint8_t cmd) {
    if (stuck) return;
    regs[s][1] = 0;
    uint8_t& sr = regs[s][3];
    if (cmd == 0x01) { sr = 0x13; set16(s, 0x22, 0); set16(s, 0x24, 0); set16(s, 0x28, 0); }
    if (cmd == 0x02) sr = 0x14;
    if (cmd == 0x08 || cmd == 0x10) sr = 0;
    if (cmd == 0x20) {
      for (uint16_t p = get16(s, 0x22); p != get16(s, 0x24); p++) sent[s] += (char)tx[s][p % 4096];
      set16(s, 0x20, 4096 - (uint16_t)(get16(s, 0x24) - get16(s, 0x22)));  // libéré quand le client acquitte
    }
    if (cmd == 0x40) set16(s, 0x26, get16(s, 0x26) - (uint16_t)(get16(s, 0x28) - rx_read[s])), rx_read[s] = get16(s, 0x28);
  }
  uint16_t rx_read[8] = {};

  void sendOk(int s) { regs[s][2] |= 0x10; }
  void acked(int s) { set16(s, 0x22, get16(s, 0x24)); set16(s, 0x20, 4096); }
  void receive(int s, const std::string& data) {
    uint16_t p = rx_read[s] + get16(s, 0x26);
    for (char c : data) rx[s][p++ % 4096] = c;
    set16(s, 0x26, get16(s, 0x26) + data.size());
  }
};

static FakeChip chip;
static W5500 eth(chip);
static const EthConfig CONFIG = {{2, 1, 2, 3, 4, 5}, {192, 168, 1, 20}, {255, 255, 255, 0}, {192, 168, 1, 1}};

void setUp() {
  chip.present = true;
  chip.stuck = false;
  for (int s = 0; s < 8; s++) { chip.sent[s].clear(); chip.rx_read[s] = 0; }
  TEST_ASSERT_TRUE(eth.begin(CONFIG));
}
void tearDown() {}

static void connect(int s) { TEST_ASSERT_TRUE(eth.listen(s, 80)); chip.regs[s][3] = 0x17; }
static int put(int s, const std::string& d) { return eth.write(s, (const uint8_t*)d.data(), d.size()); }

static void test_begin_configures_chip() {
  TEST_ASSERT_EQUAL_MEMORY(CONFIG.gateway, &chip.common[0x01], 4);
  TEST_ASSERT_EQUAL_MEMORY(CONFIG.mask, &chip.common[0x05], 4);
  TEST_ASSERT_EQUAL_MEMORY(CONFIG.mac, &chip.common[0x09], 6);
  TEST_ASSERT_EQUAL_MEMORY(CONFIG.ip, &chip.common[0x0F], 4);
  TEST_ASSERT_EQUAL_HEX8(0x0F, chip.common[0x18]);
  int total = 0;
  for (int s = 0; s < 8; s++) {
    total += chip.regs[s][0x1F];
    TEST_ASSERT_EQUAL(chip.regs[s][0x1E], chip.regs[s][0x1F]);
    TEST_ASSERT_EQUAL_HEX8(s < ETH_SOCKETS ? 0x0F : 0, chip.regs[s][0x2C]);
  }
  TEST_ASSERT_EQUAL(16, total);
}

static void test_absent_or_reset_chip_detected() {
  TEST_ASSERT_TRUE(eth.isAlive());
  chip.hardReset();  // chute de tension : la puce répond mais a perdu son adresse
  TEST_ASSERT_FALSE(eth.isAlive());
  chip.present = false;
  TEST_ASSERT_FALSE(eth.isAlive());
  TEST_ASSERT_FALSE(eth.begin(CONFIG));
}

static void test_phy_modes() {
  TEST_ASSERT_EQUAL_HEX8(0xC0, chip.common[0x2E]);  // 10 Mbit/s half, hors reset
  eth.setPhyPower(false);
  TEST_ASSERT_EQUAL_HEX8(0xF0, chip.common[0x2E]);
  chip.common[0x2E] |= 1;
  TEST_ASSERT_TRUE(eth.isLinkUp());
}

static void test_listen_and_states() {
  TEST_ASSERT_TRUE(eth.state(1) == EthSocketState::Closed);
  TEST_ASSERT_TRUE(eth.listen(1, 80));
  TEST_ASSERT_TRUE(eth.state(1) == EthSocketState::Listening);
  TEST_ASSERT_EQUAL(80, chip.get16(1, 0x04));
  TEST_ASSERT_EQUAL(1, chip.regs[1][0] & 0x0F);
  chip.regs[1][3] = 0x17;
  TEST_ASSERT_TRUE(eth.state(1) == EthSocketState::Connected);
  chip.regs[1][3] = 0x1C;
  TEST_ASSERT_TRUE(eth.state(1) == EthSocketState::PeerClosed);
  chip.regs[1][3] = 0x18;
  TEST_ASSERT_TRUE(eth.state(1) == EthSocketState::Busy);
}

static void test_stuck_command_does_not_block() {
  chip.stuck = true;
  TEST_ASSERT_FALSE(eth.listen(1, 80));
}

static void test_read_in_pieces_and_clears_events() {
  connect(1);
  chip.receive(1, "uptime");
  chip.regs[1][2] = 0x1F;
  uint8_t buf[4];
  TEST_ASSERT_EQUAL(4, (int)eth.read(1, buf, 4));
  TEST_ASSERT_EQUAL_MEMORY("upti", buf, 4);
  TEST_ASSERT_EQUAL_HEX8(0x10, chip.regs[1][2]);  // SENDOK appartient à l'envoi
  TEST_ASSERT_EQUAL(2, (int)eth.read(1, buf, 4));
  TEST_ASSERT_EQUAL_MEMORY("me", buf, 2);
  TEST_ASSERT_EQUAL(0, (int)eth.read(1, buf, 4));
}

static void test_write_groups_until_flush() {
  connect(1);
  TEST_ASSERT_EQUAL(1, put(1, "abc"));
  TEST_ASSERT_EQUAL(1, put(1, "def"));
  TEST_ASSERT_EQUAL_STRING("", chip.sent[1].c_str());
  TEST_ASSERT_EQUAL(0, eth.flush(1));  // parti, pas encore confirmé
  TEST_ASSERT_EQUAL_STRING("abcdef", chip.sent[1].c_str());
  TEST_ASSERT_EQUAL(0, eth.flush(1));
  TEST_ASSERT_EQUAL(0, put(1, "ghi"));  // jamais d'écriture pendant un envoi
  chip.sendOk(1);
  TEST_ASSERT_EQUAL(1, eth.flush(1));
  TEST_ASSERT_EQUAL_STRING("abcdef", chip.sent[1].c_str());
}

static void test_write_full_buffer_then_resumes() {
  connect(1);
  std::string all;
  int refused = 0;
  for (int i = 0; i < 100; i++) {  // 10 000 octets dans un tampon de 4 096
    std::string piece(100, (char)('A' + i % 26));
    all += piece;
    int r;
    while ((r = put(1, piece)) == 0) {
      refused++;
      TEST_ASSERT_LESS_THAN(50, refused);
      chip.sendOk(1);
      chip.acked(1);
    }
    TEST_ASSERT_EQUAL(1, r);
  }
  while (eth.flush(1) == 0) { chip.sendOk(1); }
  TEST_ASSERT_GREATER_THAN(1, refused);
  TEST_ASSERT_EQUAL((int)all.size(), (int)chip.sent[1].size());
  TEST_ASSERT_TRUE(all == chip.sent[1]);
}

static void test_write_lost_connection() {
  connect(1);
  chip.regs[1][3] = 0;
  TEST_ASSERT_EQUAL(-1, put(1, "abc"));
  TEST_ASSERT_EQUAL(-1, eth.flush(1));
}

static void test_new_connection_forgets_pending() {
  connect(1);
  put(1, "ancien");
  eth.close(1);
  connect(1);
  TEST_ASSERT_EQUAL(1, eth.flush(1));
  TEST_ASSERT_EQUAL_STRING("", chip.sent[1].c_str());
}

int main() {
  UNITY_BEGIN();
  RUN_TEST(test_begin_configures_chip);
  RUN_TEST(test_absent_or_reset_chip_detected);
  RUN_TEST(test_phy_modes);
  RUN_TEST(test_listen_and_states);
  RUN_TEST(test_stuck_command_does_not_block);
  RUN_TEST(test_read_in_pieces_and_clears_events);
  RUN_TEST(test_write_groups_until_flush);
  RUN_TEST(test_write_full_buffer_then_resumes);
  RUN_TEST(test_write_lost_connection);
  RUN_TEST(test_new_connection_forgets_pending);
  return UNITY_END();
}
