#include <unity.h>
#include <unistd.h>
#include "tasks/tasks.h"
#include "hal/Telemetry.h"
#include "hal/sensors/Bme280Hal.h"
#include "hal/i2c/I2CBus.h"
#include "config/Settings.h"
#include "SimWorld.h"

extern TelemetryData telemetry;
extern Settings settings;
extern Bme280Hal bme280;
extern I2CBus i2c_bus;

void setUp() {}
void tearDown() {}

static void test_bme_query_requires_init() {
  Bme280Hal h(i2c_bus);
  WeatherDataBme d = {};
  d.base.temperature_c = 99;
  TEST_ASSERT_FALSE(h.isInitialized());
  TEST_ASSERT_FALSE(h.query(d));
  TEST_ASSERT_EQUAL_FLOAT(99, d.base.temperature_c);  // rien écrit
}

static void test_bme_query_units() {
  auto& w = SimWorld::instance();
  { std::lock_guard<std::mutex> l(w.mutex); w.temperature_c = -12.5f; w.humidity_pct = 63.0f; w.pressure_hpa = 1021.7f; }
  Bme280Hal h(i2c_bus);
  TEST_ASSERT_TRUE(h.begin());
  WeatherDataBme d = {};
  TEST_ASSERT_TRUE(h.query(d));
  TEST_ASSERT_FLOAT_WITHIN(0.01f, -12.5f, d.base.temperature_c);
  TEST_ASSERT_FLOAT_WITHIN(0.01f, 63.0f, d.base.humidity);
  TEST_ASSERT_FLOAT_WITHIN(0.1f, 1021.7f, d.pressure_hpa);  // Pa -> hPa
}

static void test_bme_unplugged_is_reported_and_recovers() {
  auto& w = SimWorld::instance();
  { std::lock_guard<std::mutex> l(w.mutex); w.temperature_c = 20.0f; w.pressure_hpa = 1008.0f; }
  Bme280Hal h(i2c_bus);
  TEST_ASSERT_TRUE(h.begin());
  WeatherDataBme d = {};
  TEST_ASSERT_TRUE(h.query(d));

  { std::lock_guard<std::mutex> l(w.mutex); w.temperature_c = -300.0f; }  // débranché
  TEST_ASSERT_FALSE(h.query(d));
  TEST_ASSERT_EQUAL_FLOAT(0, d.pressure_hpa);  // pas de vieille pression

  { std::lock_guard<std::mutex> l(w.mutex); w.temperature_c = 20.0f; }  // rebranché
  TEST_ASSERT_TRUE(h.query(d));
  TEST_ASSERT_FLOAT_WITHIN(0.1f, 1008.0f, d.pressure_hpa);
}

static void test_sensor_task_updates_telemetry() {
  auto& w = SimWorld::instance();
  { std::lock_guard<std::mutex> l(w.mutex); w.temperature_c = 7.0f; w.humidity_pct = 41.0f; w.pressure_hpa = 990.0f; }
  settings.energy.poll_interval_ms = 100;
  settings.system.telemetry_log_interval_ms = 600000;
  bme280.begin();
  TEST_ASSERT_TRUE(bme280.isInitialized());
  telemetry.last_update_ms = 0;
  xTaskCreate(taskSensors, "sens", 0, nullptr, 1, nullptr);
  delay(500);
  TEST_ASSERT_FLOAT_WITHIN(0.01f, 7.0f, telemetry.weather_inside.base.temperature_c);
  TEST_ASSERT_FLOAT_WITHIN(0.1f, 990.0f, telemetry.weather_inside.pressure_hpa);
  unsigned long u1 = telemetry.last_update_ms;
  TEST_ASSERT_TRUE(u1 != 0);

  { std::lock_guard<std::mutex> l(w.mutex); w.temperature_c = -3.0f; }
  delay(400);
  TEST_ASSERT_FLOAT_WITHIN(0.01f, -3.0f, telemetry.weather_inside.base.temperature_c);
  TEST_ASSERT_TRUE(telemetry.last_update_ms > u1);
  TEST_ASSERT_TRUE(telemetry.uptime_s <= millis() / 1000);
}

int main() {
  i2c_bus.begin();
  UNITY_BEGIN();
  RUN_TEST(test_bme_query_requires_init);
  RUN_TEST(test_bme_query_units);
  RUN_TEST(test_bme_unplugged_is_reported_and_recovers);
  RUN_TEST(test_sensor_task_updates_telemetry);
  int r = UNITY_END();
  fflush(stdout);
  _exit(r);
}
