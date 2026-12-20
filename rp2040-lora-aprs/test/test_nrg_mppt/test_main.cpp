// MpptChargerHal (lecture échouée -> 0 et false) et MpptShutdownMonitor (alerte I2C, une seule fois).
#include <unity.h>
#include <cstdlib>
#include "hal/chargers/MpptChargerHal.h"
#include "energy/MpptShutdownMonitor.h"
#include "SimWorld.h"

extern MpptChargerHal mppt;
extern I2CBus i2c_bus;
extern EventLogHistory event_log_history;
extern M24M01Hal eeprom;

static void setWorld(bool present, float vb, bool alert) {
  auto& w = SimWorld::instance();
  std::lock_guard<std::mutex> l(w.mutex);
  w.mppt_present = present;
  w.mppt_battery_mv = vb;
  w.mppt_alert = alert;
}

void setUp() { setWorld(true, 12800, false); }
void tearDown() {}

static void test_query_before_begin_fails() {
  MpptChargerHal fresh(i2c_bus);
  TelemetryData t = {};
  TEST_ASSERT_FALSE(fresh.query(t));
  bool a;
  TEST_ASSERT_FALSE(fresh.isAlertEnabled(a));
}

static void test_query_reads_battery() {
  TelemetryData t = {};
  TEST_ASSERT_TRUE(mppt.query(t));
  TEST_ASSERT_EQUAL_FLOAT(12800, t.battery_mppt.voltage_mv);
}

static void test_failed_read_zeroes_stale_voltage() {
  TelemetryData t = {};
  TEST_ASSERT_TRUE(mppt.query(t));
  setWorld(false, 12800, false);  // carte muette
  TEST_ASSERT_FALSE(mppt.query(t));
  TEST_ASSERT_EQUAL_FLOAT_MESSAGE(0, t.battery_mppt.voltage_mv, "ancienne tension conservée");
  float soc;
  TEST_ASSERT_FALSE(mppt.getSoc(t, soc));  // pas de SOC sans tension
}

static void test_soc_from_voltage() {
  TelemetryData t = {};
  mppt.query(t);
  float soc = -1;
  TEST_ASSERT_TRUE(mppt.getSoc(t, soc));
  TEST_ASSERT_TRUE(soc > 50 && soc <= 100);
}

static void test_monitor_alerts_once_per_episode() {
  MpptShutdownMonitor mon;
  const auto ev = event_log_history.getCount();
  mon.update();
  TEST_ASSERT_EQUAL_UINT16(ev, event_log_history.getCount());

  setWorld(true, 12800, true);
  mon.update();
  TEST_ASSERT_EQUAL_UINT16(ev + 1, event_log_history.getCount());
  mon.update();
  mon.update();
  TEST_ASSERT_EQUAL_UINT16_MESSAGE(ev + 1, event_log_history.getCount(), "alerte répétée");

  setWorld(true, 12800, false);
  mon.update();  // fin d'alerte : réarmement
  setWorld(true, 12800, true);
  mon.update();
  TEST_ASSERT_EQUAL_UINT16(ev + 2, event_log_history.getCount());
}

int main() {
  char dir[] = "/tmp/nrg_sim_XXXXXX";
  setenv("SIM_DATA_DIR", mkdtemp(dir), 1);
  i2c_bus.begin();
  eeprom.begin();
  event_log_history.begin();
  mppt.begin();
  UNITY_BEGIN();
  RUN_TEST(test_query_before_begin_fails);
  RUN_TEST(test_query_reads_battery);
  RUN_TEST(test_failed_read_zeroes_stale_voltage);
  RUN_TEST(test_soc_from_voltage);
  RUN_TEST(test_monitor_alerts_once_per_episode);
  return UNITY_END();
}
