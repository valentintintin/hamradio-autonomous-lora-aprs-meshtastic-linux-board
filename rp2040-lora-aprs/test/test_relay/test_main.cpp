#include <unity.h>
#include "hal/relay/Relay.h"
#include "hal/relay/RelayHal.h"
#include "SimWorld.h"

extern EventLogHistory event_log_history;  // défini dans main.cpp

static Settings::Relay cfg;

void setUp() {
  cfg = {};
  cfg.min_voltage_mv = 11000;
  cfg.restore_voltage_mv = 12000;
  cfg.debounce_ms = 50;
}
void tearDown() {}

// Comme RelayHal::update : wanted part de l'état courant du relais.
static Relay::Change g_change;
static bool step(Relay& r, float mv, bool& wanted) {
  wanted = r.getState();
  return r.update(mv, wanted, g_change);
}

// Le temps vient de millis() réel (pas de shim) : debounce court + vraie attente.
static void test_cutoff_after_debounce() {
  Relay r(0, cfg, event_log_history);
  r.setState(true);
  bool wanted;

  TEST_ASSERT_FALSE(step(r, 10000, wanted));  // armé, pas encore confirmé
  delay(80);
  TEST_ASSERT_TRUE(step(r, 10000, wanted));
  TEST_ASSERT_FALSE(wanted);
}

static void test_no_cutoff_before_debounce() {
  Relay r(0, cfg, event_log_history);
  r.setState(true);
  bool wanted;

  TEST_ASSERT_FALSE(step(r, 10000, wanted));
  TEST_ASSERT_FALSE(step(r, 10000, wanted));
}

// La tension remonte avant la fin du debounce : pas de coupure.
static void test_no_cutoff_if_voltage_recovers() {
  Relay r(0, cfg, event_log_history);
  r.setState(true);
  bool wanted;

  step(r, 10000, wanted);
  delay(30);
  step(r, 11500, wanted);  // sort de la zone basse : debounce annulé
  delay(40);
  TEST_ASSERT_FALSE(step(r, 10000, wanted));  // redémarre à zéro
  TEST_ASSERT_TRUE(r.getState());
}

// Coupe puis (comme RelayHal) applique l'état et le drapeau.
static void cut(Relay& r) {
  bool wanted;
  step(r, 10000, wanted);
  delay(80);
  TEST_ASSERT_TRUE(step(r, 10000, wanted));
  r.commit(g_change, wanted, 10000);
  r.setState(wanted, 0, g_change == Relay::Change::LowVoltageCut);
  TEST_ASSERT_FALSE(r.getState());
  TEST_ASSERT_TRUE(r.isLowVoltageCut());
}

static void test_restore_after_cutoff() {
  Relay r(0, cfg, event_log_history);
  r.setState(true);
  cut(r);
  bool wanted;

  TEST_ASSERT_FALSE(step(r, 12500, wanted));  // armé
  delay(80);
  TEST_ASSERT_TRUE(step(r, 12500, wanted));
  TEST_ASSERT_TRUE(wanted);
  r.commit(g_change, wanted, 12500);
  r.setState(wanted, 0, false);
  TEST_ASSERT_FALSE(r.isLowVoltageCut());
}

static void test_no_restore_between_min_and_restore() {
  Relay r(0, cfg, event_log_history);
  r.setState(true);
  cut(r);
  bool wanted;

  step(r, 11500, wanted);
  delay(80);
  TEST_ASSERT_FALSE(step(r, 11500, wanted));
  TEST_ASSERT_FALSE(wanted);
  TEST_ASSERT_TRUE(r.isLowVoltageCut());
}

static void test_manual_off_not_restored() {
  Relay r(0, cfg, event_log_history);
  r.setState(true);
  r.setState(false);  // commande manuelle
  bool wanted;

  step(r, 13000, wanted);
  delay(80);
  TEST_ASSERT_FALSE(step(r, 13000, wanted));
  TEST_ASSERT_FALSE(wanted);
}

// RELAY_OVERRIDE_FOREVER (réglage 0) : l'override manuel n'expire jamais, un timeout fini si
static void test_manual_override_forever_never_expires() {
  cfg.on_duration_ms = 10;
  cfg.off_duration_ms = 10;
  Relay forever(0, cfg, event_log_history);
  Relay finite(1, cfg, event_log_history);
  forever.setState(true, RELAY_OVERRIDE_FOREVER);
  finite.setState(true, 10);
  bool wanted;

  delay(40);
  TEST_ASSERT_FALSE(step(forever, 13000, wanted));
  TEST_ASSERT_TRUE(forever.isManualOverride());
  step(finite, 13000, wanted);
  TEST_ASSERT_FALSE(finite.isManualOverride());
}

static void test_periodic_does_not_restore_low_voltage_cut() {
  cfg.on_duration_ms = 10;
  cfg.off_duration_ms = 10;
  Relay r(0, cfg, event_log_history);
  r.setState(true);
  cut(r);
  bool wanted;

  delay(30);
  TEST_ASSERT_FALSE(step(r, 11500, wanted));
  TEST_ASSERT_FALSE(wanted);
}

// Relais coupé : la tension revenue au-dessus de restore ne le rallume pas
// (aucun cycle périodique configuré -> seul le cutoff manuel/périodique rallume).
static void test_no_restore_without_periodic() {
  Relay r(0, cfg, event_log_history);
  r.setState(false);
  bool wanted;

  step(r, 13000, wanted);
  delay(80);
  TEST_ASSERT_FALSE(step(r, 13000, wanted));
  TEST_ASSERT_FALSE(wanted);
}

// Impulsion I2C en échec : état et drapeau inchangés, aucun événement, réessai au tour suivant.
extern Tca9555Hal relay_expander;
extern I2CBus i2c_bus;
extern I2CBus i2c_bus1;
extern Settings settings;
static void test_failed_pulse_keeps_state_and_logs_nothing() {
  auto& w = SimWorld::instance();
  w.tca9555_present = true;
  i2c_bus.begin();  // crée le mutex
  i2c_bus1.begin();  // bus du TCA9555 (relais)
  RelayHal hal(relay_expander);
  TEST_ASSERT_TRUE(hal.begin());
  TEST_ASSERT_TRUE(hal.setState(0, true));
  settings.relay[0].min_voltage_mv = 11000;
  settings.relay[0].restore_voltage_mv = 12000;
  settings.relay[0].debounce_ms = 20;

  w.tca9555_present = false;
  const auto events = event_log_history.getCount();
  hal.update(10000);
  delay(40);
  hal.update(10000);
  TEST_ASSERT_FALSE(hal.setState(0, false));
  TEST_ASSERT_TRUE(hal.getState(0));
  TEST_ASSERT_FALSE(relays[0].isLowVoltageCut());
  TEST_ASSERT_EQUAL_UINT16(events, event_log_history.getCount());

  w.tca9555_present = true;  // le bus revient : la coupure est rejouée
  hal.update(10000);  // le debounce se réarme à chaque relevé en zone basse
  delay(40);
  hal.update(10000);
  TEST_ASSERT_FALSE(hal.getState(0));
  TEST_ASSERT_TRUE(relays[0].isLowVoltageCut());
  w.tca9555_present = true;
}

int main() {
  UNITY_BEGIN();
  RUN_TEST(test_cutoff_after_debounce);
  RUN_TEST(test_no_cutoff_before_debounce);
  RUN_TEST(test_no_restore_without_periodic);
  RUN_TEST(test_no_cutoff_if_voltage_recovers);
  RUN_TEST(test_restore_after_cutoff);
  RUN_TEST(test_no_restore_between_min_and_restore);
  RUN_TEST(test_manual_off_not_restored);
  RUN_TEST(test_manual_override_forever_never_expires);
  RUN_TEST(test_periodic_does_not_restore_low_voltage_cut);
  RUN_TEST(test_failed_pulse_keeps_state_and_logs_nothing);
  return UNITY_END();
}
