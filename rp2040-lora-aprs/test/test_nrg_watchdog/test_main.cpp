// Comptage des reboots watchdog (watchdogEarlyInit) et heartbeat par tranches (sleepWithHeartbeat).
#include <unity.h>
#include <Arduino.h>
#include <thread>
#include <initializer_list>
#include "tasks/tasks.h"
#include "tasks/task_heartbeat.h"
#include "core/Reboot.h"
#include "config/Settings.h"
#include "core/ScratchRegisters.h"
#include <hardware/structs/watchdog.h>

#define WDT_COUNT watchdog_hw->scratch[SCRATCH_WDT_REBOOT_COUNT]
static void setReason(RP2040::ResetReason r) { *reinterpret_cast<int*>(&rp2040) = (int)r; }  // membre privé

void setUp() {}
void tearDown() { setReason(RP2040::PWRON_RESET); }

static void test_wdt_reset_increments_counter() {
  setReason(RP2040::WDT_RESET);
  WDT_COUNT = 0;
  watchdogEarlyInit();
  TEST_ASSERT_EQUAL_UINT32(1, g_wdt_reboot_count);
  watchdogEarlyInit();
  TEST_ASSERT_EQUAL_UINT32(2, WDT_COUNT);
  TEST_ASSERT_FALSE(g_wdt_too_many_reboots);
}

static void test_other_reset_clears_counter() {
  for (auto r : {RP2040::PWRON_RESET, RP2040::SOFT_RESET, RP2040::RUN_PIN_RESET}) {
    WDT_COUNT = 4;
    setReason(r);
    watchdogEarlyInit();
    TEST_ASSERT_EQUAL_UINT32(0, g_wdt_reboot_count);
    TEST_ASSERT_EQUAL_UINT32(0, WDT_COUNT);
    TEST_ASSERT_FALSE(g_wdt_too_many_reboots);
  }
}

// Max = 5 reboots consécutifs ; au-delà, une tâche bloquée ne redémarre plus la carte.
static void test_too_many_only_after_five_consecutive() {
  setReason(RP2040::WDT_RESET);
  WDT_COUNT = 4;
  watchdogEarlyInit();  // 5e reboot : encore armé
  TEST_ASSERT_EQUAL_UINT32(5, g_wdt_reboot_count);
  TEST_ASSERT_FALSE(g_wdt_too_many_reboots);
  watchdogEarlyInit();  // 6e
  TEST_ASSERT_EQUAL_UINT32(6, g_wdt_reboot_count);
  TEST_ASSERT_TRUE(g_wdt_too_many_reboots);
}

// Slot à l'essai : le bootloader arme le watchdog, un reboot voulu arrive donc avec la raison WDT_RESET.
static void test_voluntary_reboot_is_not_a_crash() {
  WDT_COUNT = 2;
  rebootNow();  // en natif : ne redémarre pas
  setReason(RP2040::WDT_RESET);
  watchdogEarlyInit();
  TEST_ASSERT_EQUAL_UINT32(0, g_wdt_reboot_count);
  watchdogEarlyInit();  // marque consommée : un vrai plantage ensuite compte
  TEST_ASSERT_EQUAL_UINT32(1, g_wdt_reboot_count);
}

// Réglages baissés à distance pendant une écoute longue : le cycle en cours suit les anciens, ce n'est pas un blocage.
static void test_weather_timeout_lowered_mid_listen_is_not_a_hang() {
  extern Settings settings;
  settings.weather.wh65b_rx_timeout_ms = 5000;
  settings.weather.resend_delay_ms = 0;
  g_heartbeat_ms[HB_WEATHER] = millis() - 180000;
  TEST_ASSERT_TRUE(allTasksAlive());
  g_heartbeat_ms[HB_WEATHER] = millis() - 240000;  // vraiment figée
  TEST_ASSERT_FALSE(allTasksAlive());
  g_heartbeat_ms[HB_WEATHER] = 0;
}

// Désarmé, un blocage dans setup() figeait la carte jusqu'à une coupure d'alim : le chien reste armé.
static void test_watchdog_stays_armed_after_too_many_reboots() {
  setReason(RP2040::WDT_RESET);
  WDT_COUNT = 40;
  rp2040.wdt_timeout_ms = 0;
  watchdogEarlyInit();
  TEST_ASSERT_EQUAL_UINT32(8000, rp2040.wdt_timeout_ms);
}

// Après trop de reboots : un essai par heure, jamais d'abandon.
static void test_blocked_task_retries_once_per_hour_after_too_many() {
  g_wdt_too_many_reboots = true;
  TEST_ASSERT_TRUE(watchdogMustFeed(false, 59UL * 60UL * 1000UL));
  TEST_ASSERT_FALSE(watchdogMustFeed(false, 60UL * 60UL * 1000UL));
  TEST_ASSERT_TRUE(watchdogMustFeed(true, 2UL * 60UL * 60UL * 1000UL));
  g_wdt_too_many_reboots = false;
  TEST_ASSERT_FALSE(watchdogMustFeed(false, 1000));
}

static void test_sleep_zero_returns_without_heartbeat() {
  g_heartbeat_ms[HB_CLI] = 0;
  sleepWithHeartbeat(HB_CLI, 0);
  TEST_ASSERT_EQUAL_UINT32(0, g_heartbeat_ms[HB_CLI]);
}

static void test_short_sleep_beats_at_end() {
  g_heartbeat_ms[HB_CLI] = 0;
  const unsigned long t0 = millis();
  sleepWithHeartbeat(HB_CLI, 60);
  TEST_ASSERT_TRUE(millis() - t0 >= 55);
  TEST_ASSERT_TRUE(g_heartbeat_ms[HB_CLI] >= t0 + 55);
}

// Un intervalle long doit rafraîchir le heartbeat toutes les 5 s, pas seulement à la fin
// (sinon le watchdog, seuil fixe 30 s, redémarrerait la carte pendant un intervalle de 1 h).
static void test_long_sleep_beats_every_five_seconds() {
  g_heartbeat_ms[HB_SENSORS] = 0;
  std::thread t([] { sleepWithHeartbeat(HB_SENSORS, 5300); });
  delay(5150);  // la tranche de 5 s est finie, il reste 300 ms
  const unsigned long hb = g_heartbeat_ms[HB_SENSORS];
  TEST_ASSERT_NOT_EQUAL_UINT32_MESSAGE(0, hb, "pas de heartbeat intermédiaire");
  TEST_ASSERT_TRUE(millis() - hb < 400);
  t.join();
}

int main() {
  UNITY_BEGIN();
  RUN_TEST(test_wdt_reset_increments_counter);
  RUN_TEST(test_other_reset_clears_counter);
  RUN_TEST(test_too_many_only_after_five_consecutive);
  RUN_TEST(test_watchdog_stays_armed_after_too_many_reboots);
  RUN_TEST(test_blocked_task_retries_once_per_hour_after_too_many);
  RUN_TEST(test_voluntary_reboot_is_not_a_crash);
  RUN_TEST(test_weather_timeout_lowered_mid_listen_is_not_a_hang);
  RUN_TEST(test_sleep_zero_returns_without_heartbeat);
  RUN_TEST(test_short_sleep_beats_at_end);
  RUN_TEST(test_long_sleep_beats_every_five_seconds);
  return UNITY_END();
}
