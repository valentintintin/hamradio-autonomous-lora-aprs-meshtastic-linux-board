// ThresholdDebounce, I2CBus (verrou/récupération) et Tca9555Hal::pulsePin.
#include <unity.h>
#include <Arduino.h>
#include <thread>
#include <atomic>
#include "core/ThresholdDebunce.h"
#include "hal/i2c/I2CBus.h"
#include "hal/gpio/Tca9555Hal.h"
#include "SimWorld.h"

extern I2CBus i2c_bus;
extern I2CBus i2c_bus1;
extern Tca9555Hal relay_expander;

void setUp() {
  auto& w = SimWorld::instance();
  w.tca9555_present = true;
  w.tca9555_output = 0;
}
void tearDown() {}

using S = ThresholdDebounce::State;

// --- ThresholdDebounce ---

static void test_min_confirmed_only_after_delay() {
  ThresholdDebounce d(100, 200, 40);
  d.update(50);
  TEST_ASSERT_TRUE(d.getState() == S::MinArmed);
  d.update(50);
  TEST_ASSERT_TRUE(d.getState() == S::MinArmed);
  delay(60);
  d.update(50);
  TEST_ASSERT_TRUE(d.getState() == S::Min);
}

static void test_exact_thresholds_count_as_beyond() {
  ThresholdDebounce d(100, 200, 0);
  d.update(100);
  delay(2);
  d.update(100);
  TEST_ASSERT_TRUE(d.getState() == S::Min);
  d.update(150);
  TEST_ASSERT_TRUE(d.getState() == S::Normal);
  d.update(200);
  delay(2);
  d.update(200);
  TEST_ASSERT_TRUE(d.getState() == S::Max);
}

static void test_glitch_restarts_delay() {
  ThresholdDebounce d(100, 200, 50);
  d.update(50);
  delay(30);
  d.update(150);  // remonte : annulé
  TEST_ASSERT_TRUE(d.getState() == S::Normal);
  d.update(50);   // redémarre à zéro
  delay(30);
  d.update(50);
  TEST_ASSERT_TRUE(d.getState() == S::MinArmed);
}

static void test_jump_from_max_to_min_goes_through_armed() {
  ThresholdDebounce d(100, 200, 30);
  d.update(250); delay(40); d.update(250);
  TEST_ASSERT_TRUE(d.getState() == S::Max);
  d.update(50);
  TEST_ASSERT_TRUE_MESSAGE(d.getState() == S::MinArmed, "Max ne doit pas passer à Min sans confirmation");
}

static void test_changing_threshold_drops_confirmed_state() {
  ThresholdDebounce d(100, 200, 0);
  d.update(50); delay(2); d.update(50);
  TEST_ASSERT_TRUE(d.getState() == S::Min);
  d.setMinValue(40);  // 50 n'est plus sous le seuil
  TEST_ASSERT_TRUE(d.getState() == S::Normal);
  d.setMinValue(40);  // même valeur : rien
}

// --- I2CBus ---

static void test_i2c_lock_contention_and_recover() {
  i2c_bus.begin();
  TEST_ASSERT_TRUE(i2c_bus.lock());
  std::atomic<bool> got{true}, rec{true};
  std::thread t([&] {
    got = i2c_bus.lock(pdMS_TO_TICKS(30));
    rec = i2c_bus.recover();  // 500 ms d'attente puis échec : le bus tenu n'est pas redémarré
  });
  t.join();
  TEST_ASSERT_FALSE(got);
  TEST_ASSERT_FALSE(rec);
  i2c_bus.unlock();
  TEST_ASSERT_TRUE(i2c_bus.recover());
}

static void test_i2c_native_wire_nacks_everything() {
  SimWorld::instance().temperature_c = -300.0f;  // BME280 simulé absent : le seul à répondre
  i2c_bus.begin();
  i2c_bus.scan();
  TEST_ASSERT_FALSE(i2c_bus.hasDetected());
  TEST_ASSERT_FALSE(i2c_bus.probe());
}

static void test_i2c_probe_reports_busy_when_lock_taken() {
  i2c_bus.begin();
  TEST_ASSERT_TRUE(i2c_bus.lock());
  std::atomic<bool> ok{true}, busy{false};
  std::thread t([&] { bool b; ok = i2c_bus.probe(&b); busy = b; });
  t.join();
  i2c_bus.unlock();
  TEST_ASSERT_FALSE(ok);
  TEST_ASSERT_TRUE_MESSAGE(busy, "verrou pris : bus occupé, pas une panne");
  bool b2;
  i2c_bus.probe(&b2);
  TEST_ASSERT_FALSE(b2);
}

// --- Tca9555Hal::pulsePin ---

static uint16_t out() { auto& w = SimWorld::instance(); std::lock_guard<std::mutex> l(w.mutex); return w.tca9555_output; }

static void test_pulse_returns_to_inverse_level() {
  TEST_ASSERT_TRUE(relay_expander.pulsePin(3, true, 20));
  TEST_ASSERT_EQUAL_HEX16(0, out());
  // niveau actif bas : repos haut, même si la broche était déjà haute ou basse avant
  TEST_ASSERT_TRUE(relay_expander.pulsePin(5, false, 20));
  TEST_ASSERT_EQUAL_HEX16(1u << 5, out());
  TEST_ASSERT_TRUE(relay_expander.pulsePin(5, false, 20));
  TEST_ASSERT_EQUAL_HEX16(1u << 5, out());
}

static void test_pulse_high_during_delay() {
  TEST_ASSERT_TRUE(relay_expander.writeOutputPort(0, 0));  // le pilote retient les niveaux du test précédent
  std::atomic<uint16_t> mid{0};
  std::thread t([&] { delay(30); mid = out(); });
  TEST_ASSERT_TRUE(relay_expander.pulsePin(2, true, 80));
  t.join();
  TEST_ASSERT_EQUAL_HEX16(1u << 2, mid);
}

static void test_pulse_fails_when_chip_gone_before_or_during() {
  SimWorld::instance().tca9555_present = false;
  TEST_ASSERT_FALSE(relay_expander.pulsePin(1, true, 10));
  SimWorld::instance().tca9555_present = true;

  std::thread t([] { delay(30); SimWorld::instance().tca9555_present = false; });
  TEST_ASSERT_FALSE_MESSAGE(relay_expander.pulsePin(1, true, 80), "retour au repos raté doit être signalé");
  t.join();
}

// Carte interface : le TCA9555 des relais est sur Wire1. Le verrou de Wire ne doit pas le bloquer, celui de Wire1 si.
static void test_relay_expander_uses_wire1() {
  TEST_ASSERT_TRUE(i2c_bus.lock());
  TEST_ASSERT_TRUE_MESSAGE(relay_expander.pulsePin(1, true, 10), "verrou de Wire tenu : le relais doit passer");
  i2c_bus.unlock();
  TEST_ASSERT_TRUE(i2c_bus1.lock());
  bool ok = true;
  std::thread t([&] { ok = relay_expander.pulsePin(1, true, 10); });
  t.join();
  i2c_bus1.unlock();
  TEST_ASSERT_FALSE_MESSAGE(ok, "verrou de Wire1 tenu : le relais doit attendre puis échouer");
}

int main() {
  i2c_bus.begin();
  i2c_bus1.begin();  // bus du TCA9555 (relais)
  UNITY_BEGIN();
  RUN_TEST(test_min_confirmed_only_after_delay);
  RUN_TEST(test_exact_thresholds_count_as_beyond);
  RUN_TEST(test_glitch_restarts_delay);
  RUN_TEST(test_jump_from_max_to_min_goes_through_armed);
  RUN_TEST(test_changing_threshold_drops_confirmed_state);
  RUN_TEST(test_i2c_lock_contention_and_recover);
  RUN_TEST(test_i2c_native_wire_nacks_everything);
  RUN_TEST(test_i2c_probe_reports_busy_when_lock_taken);
  RUN_TEST(test_pulse_returns_to_inverse_level);
  RUN_TEST(test_relay_expander_uses_wire1);
  RUN_TEST(test_pulse_high_during_delay);
  RUN_TEST(test_pulse_fails_when_chip_gone_before_or_during);
  return UNITY_END();
}
