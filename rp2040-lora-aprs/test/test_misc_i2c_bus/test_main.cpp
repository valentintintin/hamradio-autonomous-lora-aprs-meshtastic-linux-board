// Bus I2C bloqué (SDA tenu bas par un esclave après un reboot au milieu d'un octet) : déblocage par coups
// d'horloge (clearBus, au begin et au recover) et relevé des composants refusé sur un bus bloqué.
#include <unity.h>
#include <string>
#include <mutex>
#include "hal/i2c/I2CBus.h"
#include "SimWorld.h"

static const int SDA_PIN = 14;
static const int SCL_PIN = 15;

void setUp() {
  simHoldSdaLow(SDA_PIN, SCL_PIN, 0);
  auto& w = SimWorld::instance();
  std::lock_guard<std::mutex> l(w.mutex);
  w.log_ring.clear();
}
void tearDown() { simHoldSdaLow(SDA_PIN, SCL_PIN, 0); }

static bool logged(const char* text) {
  auto& w = SimWorld::instance();
  std::lock_guard<std::mutex> l(w.mutex);
  for (auto& line : w.log_ring) {
    if (line.find(text) != std::string::npos) return true;
  }
  return false;
}

static void test_free_bus_untouched() {
  I2CBus bus(Wire, SDA_PIN, SCL_PIN);
  bus.begin();
  TEST_ASSERT_EQUAL_INT(0, simSclRisingEdges());
  TEST_ASSERT_FALSE(logged("Bus bloqué"));
}

// L'esclave finit son octet après 3 coups d'horloge : on s'arrête dès que SDA remonte.
static void test_stuck_sda_freed_at_begin() {
  simHoldSdaLow(SDA_PIN, SCL_PIN, 3);
  I2CBus bus(Wire, SDA_PIN, SCL_PIN);
  bus.begin();
  TEST_ASSERT_EQUAL_INT(HIGH, digitalRead(SDA_PIN));
  TEST_ASSERT_EQUAL_INT(3, simSclRisingEdges());
  TEST_ASSERT_TRUE(logged("Bus bloqué (SDA bas) : déblocage réussi"));
}

// Esclave définitivement coincé : 9 coups d'horloge au plus (un octet + ACK), puis abandon signalé, sans boucler.
static void test_stuck_forever_gives_up_after_9_clocks() {
  simHoldSdaLow(SDA_PIN, SCL_PIN, -1);
  I2CBus bus(Wire, SDA_PIN, SCL_PIN);
  bus.begin();
  TEST_ASSERT_EQUAL_INT(LOW, digitalRead(SDA_PIN));
  TEST_ASSERT_EQUAL_INT(9, simSclRisingEdges());
  TEST_ASSERT_TRUE(logged("déblocage ÉCHOUÉ"));
}

// Blocage survenu en marche : recover() débloque à chaud, sans reboot.
static void test_recover_frees_stuck_bus() {
  I2CBus bus(Wire, SDA_PIN, SCL_PIN);
  bus.begin();
  simHoldSdaLow(SDA_PIN, SCL_PIN, 5);
  TEST_ASSERT_TRUE(bus.recover());
  TEST_ASSERT_EQUAL_INT(HIGH, digitalRead(SDA_PIN));
  TEST_ASSERT_TRUE(logged("déblocage réussi"));
}

// SDA bas : la sonde d'adresse répondrait « présent » partout ; aucun composant ne doit être relevé.
static void test_scan_refused_on_stuck_bus() {
  I2CBus bus(Wire, SDA_PIN, SCL_PIN);
  bus.begin();
  simHoldSdaLow(SDA_PIN, SCL_PIN, -1);
  bus.scan();
  TEST_ASSERT_FALSE(bus.hasDetected());
  TEST_ASSERT_TRUE(logged("SDA bas avant relevé"));
}

int main() {
  UNITY_BEGIN();
  RUN_TEST(test_free_bus_untouched);
  RUN_TEST(test_stuck_sda_freed_at_begin);
  RUN_TEST(test_stuck_forever_gives_up_after_9_clocks);
  RUN_TEST(test_recover_frees_stuck_bus);
  RUN_TEST(test_scan_refused_on_stuck_bus);
  return UNITY_END();
}
