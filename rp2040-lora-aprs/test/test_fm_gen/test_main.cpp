#include <unity.h>
#include <vector>
#include <string.h>
#include "fm/FmGen.h"

void setUp() {}
void tearDown() {}

struct VecSink : FmSink {
  std::vector<FmEvent> ev;
  void put(uint16_t hz, uint32_t dur) override { ev.push_back({dur, hz}); }
  uint64_t total() const {
    uint64_t t = 0;
    for (auto& e : ev) t += e.dur;
    return t;
  }
  uint64_t on() const {  // durée avec porteuse modulée
    uint64_t t = 0;
    for (auto& e : ev) t += e.hz ? e.dur : 0;
    return t;
  }
};

static uint64_t us(uint64_t n) { return n * FM_UNITS_PER_US; }

static void test_morse_paris_is_50_dits() {
  VecSink s;
  fmMorse(s, "PARIS", 20);  // point = 60 ms
  const uint64_t dit = us(60000);
  TEST_ASSERT_EQUAL_UINT64(50 * dit, s.total());  // PARIS + espace de mot = 50 points
  TEST_ASSERT_EQUAL_UINT64(22 * dit, s.on());
  TEST_ASSERT_EQUAL_UINT16(800, s.ev[0].hz);
  TEST_ASSERT_EQUAL_UINT32(dit, s.ev[0].dur);       // P = .--.
  TEST_ASSERT_EQUAL_UINT32(dit, s.ev[1].dur);       // intervalle de 1 point
  TEST_ASSERT_EQUAL_UINT32(3 * dit, s.ev[2].dur);   // trait
}

static void test_morse_timing_scales_with_wpm() {
  VecSink s;
  fmMorse(s, "E", 12);  // point = 100 ms
  TEST_ASSERT_EQUAL_UINT64(8 * us(100000), s.total());  // E = 1 point + espace de mot de 7
  VecSink t;
  fmMorse(t, "E", 40, 1000);
  TEST_ASSERT_EQUAL_UINT64(8 * us(30000), t.total());
  TEST_ASSERT_EQUAL_UINT16(1000, t.ev[0].hz);
}

static void test_morse_letter_and_word_gaps() {
  VecSink s;
  fmMorse(s, "e e", 20);  // minuscules acceptées : E, espace de mot de 7, E, espace de mot de 7
  const uint64_t dit = us(60000);
  TEST_ASSERT_EQUAL_size_t(3 + 1, s.ev.size());  // tone, silence, tone, silence (silences fusionnés)
  TEST_ASSERT_EQUAL_UINT32(7 * dit, s.ev[1].dur);
  VecSink t;
  fmMorse(t, "EE", 20);
  TEST_ASSERT_EQUAL_UINT32(3 * dit, t.ev[1].dur);  // 3 points entre deux lettres
}

static void test_morse_ignores_unknown_and_zero_wpm() {
  VecSink s;
  fmMorse(s, "#E~", 20);
  TEST_ASSERT_EQUAL_UINT64(8 * us(60000), s.total());
  VecSink z;
  fmMorse(z, "E", 0);
  TEST_ASSERT_EQUAL_size_t(0, z.ev.size());
}

int main() {
  UNITY_BEGIN();
  RUN_TEST(test_morse_paris_is_50_dits);
  RUN_TEST(test_morse_timing_scales_with_wpm);
  RUN_TEST(test_morse_letter_and_word_gaps);
  RUN_TEST(test_morse_ignores_unknown_and_zero_wpm);
  return UNITY_END();
}
