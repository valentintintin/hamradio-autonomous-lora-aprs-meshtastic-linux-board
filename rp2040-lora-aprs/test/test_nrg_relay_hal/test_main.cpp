// RelayHal : impulsions sur la bonne ligne, échec -> état inchangé, restauration
// à chaud depuis le scratch, boot_on à froid ; Relay : override manuel et cycles.
#include <unity.h>
#include <atomic>
#include <thread>
#include <cstdlib>
#include "hal/relay/Relay.h"
#include "hal/relay/RelayHal.h"
#include "SimWorld.h"
#include "core/ScratchRegisters.h"
#include <hardware/structs/watchdog.h>

extern EventLogHistory event_log_history;
extern Tca9555Hal relay_expander;
extern I2CBus i2c_bus;
extern I2CBus i2c_bus1;
extern Settings settings;
extern M24M01Hal eeprom;

#define SCRATCH watchdog_hw->scratch[SCRATCH_RELAY_STATE_MASK]

// RP2040::_reset_reason est privé et seul membre : écriture directe pour simuler un reset à chaud.
static void setResetReason(RP2040::ResetReason r) { *reinterpret_cast<int*>(&rp2040) = (int)r; }

// Échantillonne l'union des niveaux vus sur le port 0 du TCA pendant une impulsion.
struct Sampler {
  std::atomic<bool> run{true};
  std::atomic<uint16_t> seen{0};
  std::thread t;
  Sampler() : t([this] {
    auto& w = SimWorld::instance();
    while (run) {
      { std::lock_guard<std::mutex> l(w.mutex); seen |= w.tca9555_output; }
      delay(1);
    }
  }) {}
  uint16_t stop() { run = false; if (t.joinable()) t.join(); return seen; }
  ~Sampler() { stop(); }  // un TEST_ASSERT qui échoue sort sans passer par stop()
};

static uint16_t tcaOut() {
  auto& w = SimWorld::instance();
  std::lock_guard<std::mutex> l(w.mutex);
  return w.tca9555_output;
}

static void setPresent(bool p) {
  auto& w = SimWorld::instance();
  std::lock_guard<std::mutex> l(w.mutex);
  w.tca9555_present = p;
}

static RelayHal* hal;

void setUp() {
  setPresent(true);
  SimWorld::instance().tca9555_fail_mask = 0;
  setResetReason(RP2040::PWRON_RESET);
  i2c_bus.begin();
  i2c_bus1.begin();  // bus du TCA9555 (relais)
  for (auto& r : settings.relay) {
    r = {};
    r.min_voltage_mv = 11000;
    r.restore_voltage_mv = 12000;
    r.debounce_ms = 20;
    r.boot_on = false;
  }
  SCRATCH = 0;
  hal = new RelayHal(relay_expander);
  TEST_ASSERT_TRUE(hal->begin());
  delay(1);
}
void tearDown() { delete hal; setResetReason(RP2040::PWRON_RESET); }

// --- RelayHal ---

static void test_pulse_uses_set_line_for_on_and_reset_line_for_off() {
  for (uint8_t i = 0; i < RELAY_COUNT; i++) {
    for (bool on : {true, false}) {
      Sampler s;
      TEST_ASSERT_TRUE(hal->setState(i, on));
      const uint16_t seen = s.stop();
      TEST_ASSERT_EQUAL_HEX16_MESSAGE(1u << (i * 2 + (on ? 0 : 1)), seen, "mauvaise ligne pulsée");
      TEST_ASSERT_EQUAL_HEX16_MESSAGE(0, tcaOut(), "ligne pas revenue au repos");
      TEST_ASSERT_EQUAL(on, hal->getState(i));
    }
  }
}

static void test_coil_released_when_return_write_glitches() {
  SimWorld::instance().tca9555_fail_mask = 0b110;  // départ écrit, deux premiers retours au repos ratés
  TEST_ASSERT_TRUE(hal->setState(0, true));
  TEST_ASSERT_EQUAL_HEX16_MESSAGE(0, tcaOut(), "bobine restée alimentée");
  TEST_ASSERT_TRUE(hal->getState(0));
}

static void test_out_of_range_index_does_nothing() {
  Sampler s;
  TEST_ASSERT_FALSE(hal->setState(RELAY_COUNT, true));
  TEST_ASSERT_EQUAL_HEX16(0, s.stop());
  TEST_ASSERT_FALSE(hal->getState(RELAY_COUNT));
}

static void test_failed_pulse_leaves_state_and_scratch_unchanged() {
  TEST_ASSERT_TRUE(hal->setState(1, true));
  const uint32_t before = SCRATCH;
  setPresent(false);
  TEST_ASSERT_FALSE(hal->setState(1, false, 0, true));
  TEST_ASSERT_TRUE(hal->getState(1));
  TEST_ASSERT_FALSE(relays[1].isLowVoltageCut());
  TEST_ASSERT_EQUAL_HEX32(before, SCRATCH);
}

static void test_scratch_tracks_state_and_low_voltage_flag() {
  TEST_ASSERT_TRUE(hal->setState(0, true));
  TEST_ASSERT_TRUE(hal->setState(2, true));
  TEST_ASSERT_EQUAL_HEX32(0x05, SCRATCH);
  TEST_ASSERT_TRUE(hal->setState(2, false, 0, true));  // coupure sous-tension
  TEST_ASSERT_EQUAL_HEX32(0x01 | (1u << 10), SCRATCH);
  TEST_ASSERT_TRUE(hal->setState(2, true));  // rallumage : drapeau effacé
  TEST_ASSERT_EQUAL_HEX32(0x05, SCRATCH);
}

static void test_cold_boot_applies_boot_on_ignoring_scratch() {
  delete hal;
  settings.relay[0].boot_on = true;
  settings.relay[1].boot_on = false;
  settings.relay[2].boot_on = true;
  settings.relay[3].boot_on = false;
  SCRATCH = 0x0F0A;  // contenu aléatoire après POR : ne doit pas servir
  setResetReason(RP2040::PWRON_RESET);
  hal = new RelayHal(relay_expander);
  Sampler s;
  TEST_ASSERT_TRUE(hal->begin());
  const uint16_t seen = s.stop();
  TEST_ASSERT_TRUE(hal->getState(0));
  TEST_ASSERT_FALSE(hal->getState(1));
  TEST_ASSERT_TRUE(hal->getState(2));
  TEST_ASSERT_FALSE(hal->getState(3));
  // chaque relais reçoit une impulsion (même éteint : la position réelle est inconnue)
  TEST_ASSERT_EQUAL_HEX16(0x01 | 0x02 << 2 | 0x01 << 4 | 0x02 << 6, seen);
  TEST_ASSERT_EQUAL_HEX32(0x05, SCRATCH);
}

static void test_warm_reset_restores_from_scratch_without_pulsing() {
  for (auto reason : {RP2040::WDT_RESET, RP2040::SOFT_RESET}) {
    delete hal;
    settings.relay[0].boot_on = false;  // doit être ignoré
    settings.relay[1].boot_on = true;
    SCRATCH = 0x01 | 0x08 | (1u << 11);  // R1 on, R4 on coupé par sous-tension
    setResetReason(reason);
    hal = new RelayHal(relay_expander);
    Sampler s;
    TEST_ASSERT_TRUE(hal->begin());
    TEST_ASSERT_EQUAL_HEX16_MESSAGE(0, s.stop(), "aucune impulsion attendue");
    TEST_ASSERT_TRUE(hal->getState(0));
    TEST_ASSERT_FALSE(hal->getState(1));
    TEST_ASSERT_FALSE(hal->getState(2));
    TEST_ASSERT_TRUE(hal->getState(3));
    TEST_ASSERT_FALSE(relays[0].isLowVoltageCut());
    TEST_ASSERT_TRUE(relays[3].isLowVoltageCut());
  }
}

static void test_begin_failure_not_initialized() {
  delete hal;
  setPresent(false);
  hal = new RelayHal(relay_expander);
  TEST_ASSERT_FALSE(hal->begin());
  TEST_ASSERT_FALSE(hal->setState(0, true));
  hal->update(5000);  // ne doit rien faire

  // Récupération tardive à froid : boot_on appliqué (scratch non lu à l'échec)
  settings.relay[0].boot_on = true;
  SCRATCH = 0;
  setPresent(true);
  TEST_ASSERT_TRUE(hal->begin());
  TEST_ASSERT_TRUE(hal->getState(0));
}

static void test_cold_boot_pulse_failure_is_retried() {
  delete hal;
  settings.relay[0].boot_on = true;
  hal = new RelayHal(relay_expander);
  SimWorld::instance().tca9555_fail_mask = 1u << 2;  // sortie et direction passent, 1re impulsion ratée
  TEST_ASSERT_FALSE(hal->begin());
  TEST_ASSERT_FALSE(hal->isInitialized());  // condition du réessai par energyUpdate()
  TEST_ASSERT_TRUE(hal->begin());
  TEST_ASSERT_TRUE(hal->getState(0));
}

static void test_update_low_voltage_cut_then_restore_pulses_and_flags() {
  TEST_ASSERT_TRUE(hal->setState(0, true));
  hal->update(10000);
  delay(40);
  Sampler s;
  hal->update(10000);
  TEST_ASSERT_EQUAL_HEX16(0x02, s.stop());  // ligne reset du relais 1
  TEST_ASSERT_FALSE(hal->getState(0));
  TEST_ASSERT_TRUE(relays[0].isLowVoltageCut());
  TEST_ASSERT_TRUE(SCRATCH & (1u << 8));

  // entre min et restore : rien
  hal->update(11500); delay(40); hal->update(11500);
  TEST_ASSERT_FALSE(hal->getState(0));

  hal->update(12500); delay(40); hal->update(12500);
  TEST_ASSERT_TRUE(hal->getState(0));
  TEST_ASSERT_FALSE(relays[0].isLowVoltageCut());
  TEST_ASSERT_FALSE(SCRATCH & (1u << 8));
}

static void test_update_manual_off_never_restored_and_zero_voltage_ignored() {
  TEST_ASSERT_TRUE(hal->setState(1, false));  // manuel
  hal->update(13000); delay(40); hal->update(13000);
  TEST_ASSERT_FALSE(hal->getState(1));

  // tension 0 = pas de relevé : pas de coupure
  TEST_ASSERT_TRUE(hal->setState(2, true));
  hal->update(0); delay(40); hal->update(0);
  TEST_ASSERT_TRUE(hal->getState(2));
}

static void test_cut_relay_survives_warm_reset_and_still_restores() {
  TEST_ASSERT_TRUE(hal->setState(0, true));
  hal->update(10000); delay(40); hal->update(10000);
  TEST_ASSERT_FALSE(hal->getState(0));
  delete hal;
  setResetReason(RP2040::WDT_RESET);
  hal = new RelayHal(relay_expander);
  TEST_ASSERT_TRUE(hal->begin());
  TEST_ASSERT_TRUE(relays[0].isLowVoltageCut());
  hal->update(12500); delay(40); hal->update(12500);
  TEST_ASSERT_TRUE(hal->getState(0));
}

// --- Relay : override manuel, cycles ---

static Settings::Relay cfg;
static Relay::Change chg;
static bool upd(Relay& r, float mv, bool& wanted) {
  wanted = r.getState();
  return r.update(mv, wanted, chg);
}

static void test_manual_override_blocks_automation_then_expires() {
  cfg = settings.relay[0];
  Relay r(0, cfg, event_log_history);
  r.setState(true, 60);  // override 60 ms
  bool w;
  TEST_ASSERT_TRUE(r.isManualOverride());
  upd(r, 5000, w); delay(30);
  TEST_ASSERT_FALSE_MESSAGE(upd(r, 5000, w), "coupure pendant override");
  TEST_ASSERT_TRUE(r.isManualOverride());
  delay(50);
  const auto ev = event_log_history.getCount();
  upd(r, 5000, w);  // expire + arme le debounce
  TEST_ASSERT_FALSE(r.isManualOverride());
  TEST_ASSERT_EQUAL_UINT16(ev + 1, event_log_history.getCount());
  delay(40);
  TEST_ASSERT_TRUE(upd(r, 5000, w));
  TEST_ASSERT_FALSE(w);
  TEST_ASSERT_EQUAL((int)Relay::Change::LowVoltageCut, (int)chg);
}

static void test_periodic_cycle_toggles_and_commit_restarts_timer() {
  cfg = {};
  cfg.on_duration_ms = 40;
  cfg.off_duration_ms = 40;
  Relay r(0, cfg, event_log_history);
  r.setState(true);
  bool w;
  // Timer jamais armé (0 ms) = expiré : première bascule immédiate
  TEST_ASSERT_TRUE(upd(r, 0, w));
  TEST_ASSERT_FALSE(w);
  TEST_ASSERT_EQUAL((int)Relay::Change::Periodic, (int)chg);
  r.commit(chg, w, 0);
  r.setState(w);
  TEST_ASSERT_FALSE(upd(r, 0, w));  // phase OFF 40 ms
  delay(60);
  TEST_ASSERT_TRUE(upd(r, 0, w));
  TEST_ASSERT_TRUE(w);
}

static void test_periodic_not_committed_retries() {
  cfg = {};
  cfg.on_duration_ms = 40;
  cfg.off_duration_ms = 40;
  Relay r(0, cfg, event_log_history);
  r.setState(true);
  bool w;
  TEST_ASSERT_TRUE(upd(r, 0, w));  // impulsion échouée : pas de commit
  TEST_ASSERT_TRUE(upd(r, 0, w));  // réessai au tour suivant
}

static void test_on_only_config_turns_on_until_cutoff() {
  cfg = settings.relay[0];
  cfg.on_duration_ms = 1000;
  cfg.off_duration_ms = 0;
  Relay r(0, cfg, event_log_history);
  r.setState(false);  // éteint à la main
  bool w;
  // "allumage jusqu'à cutoff" : rallume
  TEST_ASSERT_TRUE(upd(r, 13000, w));
  TEST_ASSERT_TRUE(w);
}

static void test_thresholds_zero_clears_low_voltage_flag() {
  cfg = settings.relay[0];
  Relay r(0, cfg, event_log_history);
  r.setState(false, 0, true);
  cfg.min_voltage_mv = 0;
  bool w;
  upd(r, 13000, w);
  TEST_ASSERT_FALSE(r.isLowVoltageCut());
}

int main() {
  char dir[] = "/tmp/nrg_sim_XXXXXX";  // l'EEPROM simulée écrit des fichiers : hors du dépôt
  setenv("SIM_DATA_DIR", mkdtemp(dir), 1);
  eeprom.begin();
  event_log_history.begin();
  UNITY_BEGIN();
  RUN_TEST(test_pulse_uses_set_line_for_on_and_reset_line_for_off);
  RUN_TEST(test_coil_released_when_return_write_glitches);
  RUN_TEST(test_out_of_range_index_does_nothing);
  RUN_TEST(test_failed_pulse_leaves_state_and_scratch_unchanged);
  RUN_TEST(test_scratch_tracks_state_and_low_voltage_flag);
  RUN_TEST(test_cold_boot_applies_boot_on_ignoring_scratch);
  RUN_TEST(test_warm_reset_restores_from_scratch_without_pulsing);
  RUN_TEST(test_begin_failure_not_initialized);
  RUN_TEST(test_cold_boot_pulse_failure_is_retried);
  RUN_TEST(test_update_low_voltage_cut_then_restore_pulses_and_flags);
  RUN_TEST(test_update_manual_off_never_restored_and_zero_voltage_ignored);
  RUN_TEST(test_cut_relay_survives_warm_reset_and_still_restores);
  RUN_TEST(test_manual_override_blocks_automation_then_expires);
  RUN_TEST(test_periodic_cycle_toggles_and_commit_restarts_timer);
  RUN_TEST(test_periodic_not_committed_retries);
  RUN_TEST(test_on_only_config_turns_on_until_cutoff);
  RUN_TEST(test_thresholds_zero_clears_low_voltage_flag);
  return UNITY_END();
}
