// Balises (beaconUpdate) : série du démarrage espacée, et jamais d'attente du verrou AprsEngine.
#include <unity.h>
#include <Arduino.h>
#include <thread>
#include "radio/aprs/AprsDispatcher.h"
#include "radio/aprs/AprsEngine.h"
#include "radio/Radio433Jobs.h"
#include "config/Settings.h"
#include "SimWorld.h"

extern Settings settings;
extern AprsDispatcher aprs_dispatcher;
extern AprsEngine aprs_engine;

void setUp() {}
void tearDown() {}

static size_t sentCount() {
  auto& w = SimWorld::instance();
  std::lock_guard<std::mutex> l(w.mutex);
  size_t n = 0;
  for (auto& e : w.aprs_log) if (e.tx) n++;
  return n;
}

// Comme la tâche aprs.
static void runFor(uint32_t ms) {
  for (const unsigned long t0 = millis(); millis() - t0 < ms; delay(10)) {
    aprs_dispatcher.loop();
    beaconUpdate();
  }
}

// `history` tient le verrou plus de 10 s : la radio ne doit pas l'attendre, la balise part ensuite.
static void test_beacon_does_not_wait_for_engine_lock() {
  volatile bool held = false;
  volatile bool release = false;
  std::thread cli([&] {
    xSemaphoreTakeRecursive(aprs_engine.getMutex(), portMAX_DELAY);
    held = true;
    while (!release) delay(5);
    xSemaphoreGiveRecursive(aprs_engine.getMutex());
  });
  while (!held) delay(1);
  const unsigned long t0 = millis();
  beaconUpdate();
  const unsigned long took = millis() - t0;
  runFor(100);
  const size_t while_held = sentCount();
  release = true;
  cli.join();
  TEST_ASSERT_TRUE(took < 50);
  TEST_ASSERT_EQUAL_size_t(0, while_held);
  runFor(2000);
  TEST_ASSERT_EQUAL_size_t(1, sentCount());  // position, une seule fois
}

static void test_boot_params_follow_five_seconds_later() {
  runFor(2000);
  TEST_ASSERT_EQUAL_size_t(1, sentCount());  // moins de 5 s après la position
  runFor(4000);
  TEST_ASSERT_TRUE(sentCount() > 1);
}

int main() {
  getDefaultSettings(settings);
  strcpy(settings.aprs.callsign, "F4TEST");
  UNITY_BEGIN();
  RUN_TEST(test_beacon_does_not_wait_for_engine_lock);
  RUN_TEST(test_boot_params_follow_five_seconds_later);
  return UNITY_END();
}
