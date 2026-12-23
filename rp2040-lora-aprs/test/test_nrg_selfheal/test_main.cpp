// SelfHeal (limite de 3 reboots) et RadioHealth (3 échecs de réinit -> reboot, événements limités).
// Démarrage "à froid" : l'état statique de SelfHeal est chargé au premier appel, l'ordre des tests compte.
#include <unity.h>
#include <cstdlib>
#include "core/SelfHeal.h"
#include "core/RadioHealth.h"
#include "core/ScratchRegisters.h"
#include "hal/eeprom/EventLogHistory.h"
#include "hal/eeprom/M24M01Hal.h"
#include <hardware/structs/watchdog.h>

extern EventLogHistory event_log_history;
extern M24M01Hal eeprom;

#define HEAL watchdog_hw->scratch[SCRATCH_SELFHEAL_REBOOT_COUNT]
// La tâche de reboot native attend REBOOT_DELAY_LOCAL_MS puis libère "pending".
static void waitRebootDone() { delay(300); }

void setUp() {}
void tearDown() { waitRebootDone(); }

// Premier test du binaire : démarrage à froid (PWRON) => un compteur résiduel du scratch est ignoré.
static void test_cold_boot_ignores_stale_counter() {
  HEAL = 3;  // contenu aléatoire après coupure d'alimentation
  TEST_ASSERT_TRUE(selfHealReboot());
  TEST_ASSERT_EQUAL_UINT32(1, HEAL);
}

static void test_reboot_limit_is_three() {
  HEAL = 0;
  for (int i = 1; i <= 3; i++) {
    TEST_ASSERT_TRUE_MESSAGE(selfHealReboot(), "reboot sous la limite refusé");
    TEST_ASSERT_EQUAL_UINT32(i, HEAL);
    waitRebootDone();
  }
  TEST_ASSERT_FALSE(selfHealReboot());
  TEST_ASSERT_EQUAL_UINT32(3, HEAL);
  TEST_ASSERT_FALSE(selfHealReboot());  // mode dégradé stable
  TEST_ASSERT_EQUAL_UINT32(3, HEAL);
}

static void test_reboot_already_pending_rolls_back_counter() {
  HEAL = 0;
  TEST_ASSERT_TRUE(selfHealReboot());
  TEST_ASSERT_FALSE(selfHealReboot());  // une demande déjà en cours
  TEST_ASSERT_EQUAL_UINT32_MESSAGE(1, HEAL, "un reboot refusé ne doit pas consommer le quota");
}

// Une demande concurrente déjà en cours ne doit pas annuler l'incrément de la gagnante.
static void test_pending_refusal_keeps_winner_increment() {
  HEAL = 1;
  TEST_ASSERT_TRUE(selfHealReboot());
  TEST_ASSERT_EQUAL_UINT32(2, HEAL);
  TEST_ASSERT_FALSE(selfHealReboot());
  TEST_ASSERT_EQUAL_UINT32(2, HEAL);
}

static void test_tick_does_not_reset_before_ten_minutes() {
  HEAL = 2;
  selfHealProblem();
  selfHealTick();  // millis() < 10 min : jamais de remise à zéro
  TEST_ASSERT_EQUAL_UINT32(2, HEAL);
}

// --- RadioHealth ---

static uint16_t events() { return event_log_history.getCount(); }

static void test_three_failed_reinits_trigger_one_reboot() {
  HEAL = 0;
  radioHealthOk(RADIO_ID_MESH);
  const auto ev = events();
  radioHealthReinit(RADIO_ID_MESH, false);
  radioHealthReinit(RADIO_ID_MESH, false);
  TEST_ASSERT_EQUAL_UINT32_MESSAGE(0, HEAL, "reboot trop tôt");
  radioHealthReinit(RADIO_ID_MESH, false);
  TEST_ASSERT_EQUAL_UINT32(1, HEAL);
  // REINIT limité à 1/h ; DEAD_REBOOT journalisé avec le reboot
  TEST_ASSERT_EQUAL_UINT16(ev + 2, events());
}

static void test_success_resets_failure_streak() {
  HEAL = 0;
  radioHealthOk(RADIO_ID_APRS);
  radioHealthReinit(RADIO_ID_APRS, false);
  radioHealthReinit(RADIO_ID_APRS, false);
  radioHealthReinit(RADIO_ID_APRS, true);
  radioHealthReinit(RADIO_ID_APRS, false);
  radioHealthReinit(RADIO_ID_APRS, false);
  TEST_ASSERT_EQUAL_UINT32_MESSAGE(0, HEAL, "échecs non consécutifs ne doivent pas rebooter");
}

static void test_ok_resets_failure_streak_and_radios_are_independent() {
  HEAL = 0;
  radioHealthOk(RADIO_ID_APRS);
  radioHealthOk(RADIO_ID_MESH);
  radioHealthReinit(RADIO_ID_APRS, false);
  radioHealthReinit(RADIO_ID_APRS, false);
  radioHealthReinit(RADIO_ID_MESH, false);  // autre radio : compteur séparé
  radioHealthOk(RADIO_ID_APRS);
  radioHealthReinit(RADIO_ID_APRS, false);
  TEST_ASSERT_EQUAL_UINT32(0, HEAL);
}

static void test_rearmed_event_rate_limited() {
  const auto ev = events();
  radioHealthRearmed(RADIO_ID_MESH);
  radioHealthRearmed(RADIO_ID_MESH);
  radioHealthRearmed(RADIO_ID_MESH);
  TEST_ASSERT_EQUAL_UINT16(ev + 1, events());
  radioHealthRearmed(RADIO_ID_APRS);  // autre radio : son propre quota
  TEST_ASSERT_EQUAL_UINT16(ev + 2, events());
}

static void test_dead_radio_at_reboot_limit_stays_up() {
  HEAL = 3;  // quota épuisé
  radioHealthOk(RADIO_ID_MESH);
  const auto ev = events();
  for (int i = 0; i < 4; i++) radioHealthReinit(RADIO_ID_MESH, false);
  TEST_ASSERT_EQUAL_UINT32(3, HEAL);
  TEST_ASSERT_EQUAL_UINT16_MESSAGE(ev, events(), "pas de DEAD_REBOOT sans reboot");
}

int main() {
  char dir[] = "/tmp/nrg_sim_XXXXXX";  // l'EEPROM simulée écrit des fichiers : hors du dépôt
  setenv("SIM_DATA_DIR", mkdtemp(dir), 1);
  eeprom.begin();
  event_log_history.begin();
  UNITY_BEGIN();
  RUN_TEST(test_cold_boot_ignores_stale_counter);
  RUN_TEST(test_reboot_limit_is_three);
  RUN_TEST(test_reboot_already_pending_rolls_back_counter);
  RUN_TEST(test_pending_refusal_keeps_winner_increment);
  RUN_TEST(test_tick_does_not_reset_before_ten_minutes);
  RUN_TEST(test_three_failed_reinits_trigger_one_reboot);
  RUN_TEST(test_success_resets_failure_streak);
  RUN_TEST(test_ok_resets_failure_streak_and_radios_are_independent);
  RUN_TEST(test_rearmed_event_rate_limited);
  RUN_TEST(test_dead_radio_at_reboot_limit_stays_up);
  return UNITY_END();
}
