#include <unity.h>
#include <atomic>
#include <string.h>
#include <thread>
#include "fm/FmFlashGuard.h"
#include "fm/FmAfsk.h"

void setUp() {}
void tearDown() {}

static void test_fm_and_flash_are_mutually_exclusive() {
  FmFlashGuard g;
  TEST_ASSERT_TRUE(g.tryEnterFm());
  TEST_ASSERT_TRUE(g.fmActive());
  TEST_ASSERT_FALSE(g.tryEnterFlash());  // l'écrivain doit attendre la fin de l'émission
  TEST_ASSERT_FALSE(g.tryEnterFm());     // pas deux émissions
  g.leaveFm();
  TEST_ASSERT_FALSE(g.fmActive());
  TEST_ASSERT_TRUE(g.tryEnterFlash());
  TEST_ASSERT_TRUE(g.flashBusy());
  TEST_ASSERT_FALSE(g.tryEnterFm());  // pas d'émission pendant une écriture
  g.leaveFlash();
  TEST_ASSERT_TRUE(g.tryEnterFm());
}

static void test_flash_sections_nest_and_hold_fm_off_until_all_left() {
  FmFlashGuard g;  // l'OTA réserve une section pour toute sa durée, chaque page en prend une dans la sienne
  TEST_ASSERT_TRUE(g.tryEnterFlash());
  TEST_ASSERT_TRUE(g.tryEnterFlash());
  TEST_ASSERT_TRUE(g.tryEnterFlash());
  g.leaveFlash();
  g.leaveFlash();
  TEST_ASSERT_FALSE(g.tryEnterFm());
  g.leaveFlash();
  TEST_ASSERT_TRUE(g.tryEnterFm());
}

static void test_flash_never_blocks_without_emission() {
  FmFlashGuard g;
  for (int i = 0; i < 20000; i++) {
    TEST_ASSERT_TRUE(g.tryEnterFlash());
    g.leaveFlash();
  }
  TEST_ASSERT_FALSE(g.fmActive());
  TEST_ASSERT_FALSE(g.flashBusy());
}

static void test_unbalanced_release_is_harmless() {
  FmFlashGuard g;
  g.leaveFlash();  // rien à relâcher : l'état ne devient pas négatif (= « FM »)
  g.leaveFm();
  TEST_ASSERT_FALSE(g.fmActive());
  TEST_ASSERT_TRUE(g.tryEnterFlash());
  g.leaveFm();  // relâchement d'émission en trop : ne touche pas à la section flash
  TEST_ASSERT_TRUE(g.flashBusy());
  TEST_ASSERT_FALSE(g.tryEnterFm());
  g.leaveFlash();
  g.leaveFlash();
  TEST_ASSERT_TRUE(g.tryEnterFm());
  g.leaveFlash();  // idem pendant une émission : elle reste prise
  TEST_ASSERT_TRUE(g.fmActive());
}

static void test_no_overlap_under_contention() {
  FmFlashGuard g;
  std::atomic<int> inFm{0}, inFlash{0}, violations{0}, fmDone{0}, flashDone{0};
  auto fm = [&] {
    for (int i = 0; i < 20000; i++) {
      if (!g.tryEnterFm()) continue;
      inFm++;
      if (inFlash.load() != 0) violations++;
      fmDone++;
      inFm--;
      g.leaveFm();
    }
  };
  auto flash = [&] {
    for (int i = 0; i < 20000; i++) {
      if (!g.tryEnterFlash()) continue;
      inFlash++;
      if (inFm.load() != 0) violations++;
      flashDone++;
      inFlash--;
      g.leaveFlash();
    }
  };
  std::thread a(fm), b(flash), c(flash);
  a.join();
  b.join();
  c.join();
  TEST_ASSERT_EQUAL_INT(0, violations.load());
  TEST_ASSERT_TRUE(fmDone.load() > 0 && flashDone.load() > 0);  // les deux côtés avancent
  TEST_ASSERT_FALSE(g.fmActive());
  TEST_ASSERT_FALSE(g.flashBusy());
}


static void test_duration_sink_measures_events() {
  FmDurationSink d;
  d.put(800, fmUs(60000));
  d.put(0, fmUs(120000));
  TEST_ASSERT_EQUAL_UINT32(180, d.ms());
}

// Le plafond borne l'attente d'un écrivain flash : sous le watchdog matériel (8 s) et sous le plus court seuil logiciel
// d'une tâche qui écrit (CLI : 20 s dans task_watchdog.cpp).
static void test_emission_cap_below_watchdog_thresholds() {
  TEST_ASSERT_TRUE(FM_MAX_EMISSION_MS < 8000);
  TEST_ASSERT_TRUE(FM_MAX_EMISSION_MS + FM_BEGIN_WAIT_MS < 20000);
}

static void test_afsk_worst_case_fits_in_cap() {
  uint8_t frame[FM_AX25_MAX_FRAME];
  memset(frame, 0xFF, sizeof(frame));  // pire cas : bourrage de bits maximal
  FmDurationSink d;
  fmAfsk(d, frame, sizeof(frame), FM_AFSK_PREAMBLE_FLAGS);
  TEST_ASSERT_TRUE_MESSAGE(d.ms() + 50 <= FM_MAX_EMISSION_MS, "trame AX.25 maximale");
  FmDurationSink typical;  // balise APRS courante
  uint8_t f[80];
  size_t n = fmAx25Ui(f, sizeof(f), "F4ISE-7>APRS,WIDE1-1:!4852.00N/00220.00E-Test");
  fmAfsk(typical, f, n, FM_AFSK_PREAMBLE_FLAGS);
  TEST_ASSERT_TRUE(typical.ms() < 1500);
}

static void test_cw_callsign_fits_at_normal_speed_and_is_refused_when_too_slow() {
  FmDurationSink fast, slow;
  fmMorse(fast, "F4ISE-7", 20);
  TEST_ASSERT_TRUE(fast.ms() + 50 <= FM_MAX_EMISSION_MS);
  fmMorse(slow, "F4ISE-7", 5);  // ~20 s : émis en plusieurs fois impossible, la CW est refusée (Radio433HwReal::emitFm)
  TEST_ASSERT_TRUE(slow.ms() + 50 > FM_MAX_EMISSION_MS);
}

int main() {
  UNITY_BEGIN();
  RUN_TEST(test_fm_and_flash_are_mutually_exclusive);
  RUN_TEST(test_flash_sections_nest_and_hold_fm_off_until_all_left);
  RUN_TEST(test_flash_never_blocks_without_emission);
  RUN_TEST(test_unbalanced_release_is_harmless);
  RUN_TEST(test_no_overlap_under_contention);
  RUN_TEST(test_duration_sink_measures_events);
  RUN_TEST(test_emission_cap_below_watchdog_thresholds);
  RUN_TEST(test_afsk_worst_case_fits_in_cap);
  RUN_TEST(test_cw_callsign_fits_at_normal_speed_and_is_refused_when_too_slow);
  return UNITY_END();
}
