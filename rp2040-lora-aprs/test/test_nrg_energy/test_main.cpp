// Choix de la tension batterie dans energyUpdate() : observé par son effet, la coupure
// sous-tension d'un relais. Puis enchaînement mesure -> coupure dans la vraie tâche sensors.
#include <unity.h>
#include <cstdlib>
#include <unistd.h>
#include "tasks/tasks.h"
#include "energy/EnergySupervisor.h"
#include "config/Settings.h"
#include "hal/Telemetry.h"
#include "hal/relay/RelayHal.h"
#include "hal/sensors/Ina3221Hal.h"
#include "hal/chargers/MpptChargerHal.h"
#include "SimWorld.h"

extern TelemetryData telemetry;
extern Settings settings;
extern Ina3221Hal ina3221;
extern MpptChargerHal mppt;
extern ChargeControllerHal* active_charger;
extern RelayHal relay_hal;
extern I2CBus i2c_bus;
extern I2CBus i2c_bus1;
extern Tca9555Hal relay_expander;

void setUp() {}
void tearDown() {}

static void runEnergy(uint32_t ms) {
  for (const unsigned long t0 = millis(); millis() - t0 < ms; delay(10)) energyUpdate();
}

// Relais 0 allumé, tension ambiante saine, puis (mppt, ina) imposés ; la coupure doit (ou non) survenir.
static bool cutsWith(float mppt_mv, float ina_mv) {
  telemetry.battery_mppt.voltage_mv = 13000;
  telemetry.battery_ina.voltage_mv = 13000;
  relay_hal.setState(0, true);
  runEnergy(60);
  TEST_ASSERT_TRUE(relay_hal.getState(0));
  telemetry.battery_mppt.voltage_mv = mppt_mv;
  telemetry.battery_ina.voltage_mv = ina_mv;
  runEnergy(100);  // debounce 40 ms
  return !relay_hal.getState(0);
}

static void test_min_of_both_sources() {
  TEST_ASSERT_TRUE(cutsWith(13000, 10000));  // INA plus bas
  TEST_ASSERT_TRUE(cutsWith(10000, 13000));  // MPPT plus bas
  TEST_ASSERT_FALSE(cutsWith(13000, 13000));
}

static void test_uninitialised_source_ignored_not_zero() {
  // Une source à 0 (lecture échouée) ne doit ni couper (min=0) ni masquer l'autre.
  TEST_ASSERT_FALSE(cutsWith(0, 13000));
  TEST_ASSERT_FALSE(cutsWith(13000, 0));
  TEST_ASSERT_TRUE(cutsWith(0, 10000));
  TEST_ASSERT_TRUE(cutsWith(10000, 0));
}

static void test_no_source_no_action() {
  TEST_ASSERT_FALSE(cutsWith(0, 0));
}

// La vraie tâche : la tension simulée baisse, la mesure puis la coupure suivent sans autre tâche.
static void test_sensors_task_measures_then_cuts() {
  auto& w = SimWorld::instance();
  relay_hal.setState(0, true);
  settings.energy.poll_interval_ms = 20;
  settings.system.telemetry_log_interval_ms = 600000;
  xTaskCreate(taskSensors, "sensors", 4096, nullptr, 1, nullptr);
  delay(200);
  TEST_ASSERT_TRUE(relay_hal.getState(0));  // 12,8 V simulés
  { std::lock_guard<std::mutex> l(w.mutex); w.battery_mv = 10000; }
  delay(500);
  TEST_ASSERT_FALSE(relay_hal.getState(0));
}

// La carte interface câble A0 sur SDA : l'INA3221 répond en 0x42, pas en 0x40.
static void test_ina3221_board_address() {
  TEST_ASSERT_EQUAL_HEX8(0x42, Adafruit_INA3221::last_addr);
}

int main() {
  auto& w = SimWorld::instance();
  w.tca9555_present = true;
  i2c_bus.begin();
  i2c_bus1.begin();  // bus du TCA9555 (relais)
  char dir[] = "/tmp/nrg_sim_XXXXXX";  // EEPROM simulée (événements de relais) hors du dépôt
  setenv("SIM_DATA_DIR", mkdtemp(dir), 1);
  TEST_ASSERT_TRUE(ina3221.begin());
  TEST_ASSERT_TRUE(mppt.begin());
  active_charger = &mppt;
  TEST_ASSERT_TRUE(relay_hal.begin());
  for (auto& r : settings.relay) { r = {}; r.min_voltage_mv = 11000; r.restore_voltage_mv = 12000; r.debounce_ms = 40; }
  energyBegin();

  UNITY_BEGIN();
  RUN_TEST(test_min_of_both_sources);
  RUN_TEST(test_uninitialised_source_ignored_not_zero);
  RUN_TEST(test_no_source_no_action);
  RUN_TEST(test_ina3221_board_address);
  RUN_TEST(test_sensors_task_measures_then_cuts);  // en dernier : la tâche ne s'arrête plus
  int r = UNITY_END();
  fflush(stdout);
  _exit(r);
}
