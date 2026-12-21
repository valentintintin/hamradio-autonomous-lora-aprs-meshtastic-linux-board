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

// Tables de RadioLib (protocols/SSTV/SSTV.cpp), recopiées : RadioLib n'est pas dans le build natif.
static const SSTVMode_t Robot36 = {RADIOLIB_SSTV_ROBOT_36, 320, 240, 275, 6, {
  {tone_t::GENERIC, 9000, 1200}, {tone_t::GENERIC, 3000, 1500}, {tone_t::SCAN_GREEN_Y, 0, 0},
  {tone_t::GENERIC, 4500, 1500}, {tone_t::GENERIC, 1500, 1900}, {tone_t::SCAN_BLUE_CB, 0, 0}}};
static const SSTVMode_t Robot72 = {RADIOLIB_SSTV_ROBOT_72, 320, 240, 431, 9, {
  {tone_t::GENERIC, 9000, 1200}, {tone_t::GENERIC, 3000, 1500}, {tone_t::SCAN_GREEN_Y, 0, 0},
  {tone_t::GENERIC, 4500, 1500}, {tone_t::GENERIC, 1500, 1900}, {tone_t::SCAN_RED_CR, 0, 0},
  {tone_t::GENERIC, 4500, 2300}, {tone_t::GENERIC, 1500, 1500}, {tone_t::SCAN_BLUE_CB, 0, 0}}};
static const SSTVMode_t Martin1 = {44, 320, 256, 458, 8, {
  {tone_t::GENERIC, 4862, 1200}, {tone_t::GENERIC, 572, 1500}, {tone_t::SCAN_GREEN_Y, 0, 0},
  {tone_t::GENERIC, 572, 1500}, {tone_t::SCAN_BLUE_CB, 0, 0}, {tone_t::GENERIC, 572, 1500},
  {tone_t::SCAN_RED_CR, 0, 0}, {tone_t::GENERIC, 572, 1500}}};
static const SSTVMode_t Scottie1 = {RADIOLIB_SSTV_SCOTTIE_1, 320, 256, 432, 7, {
  {tone_t::GENERIC, 1500, 1500}, {tone_t::SCAN_GREEN_Y, 0, 0}, {tone_t::GENERIC, 1500, 1500},
  {tone_t::SCAN_BLUE_CB, 0, 0}, {tone_t::GENERIC, 9000, 1200}, {tone_t::GENERIC, 1500, 1500},
  {tone_t::SCAN_RED_CR, 0, 0}}};

static uint8_t img[320 * 3];
static void fill(uint8_t r, uint8_t g, uint8_t b) {
  for (int x = 0; x < 320; x++) { img[3 * x] = r; img[3 * x + 1] = g; img[3 * x + 2] = b; }
}

static VecSink line(const SSTVMode_t& m, uint16_t y) {
  VecSink s;
  fmSstvLine(s, m, y, img);
  return s;
}

static void test_line_duration_per_mode() {
  fill(10, 200, 90);
  TEST_ASSERT_EQUAL_UINT64(us(150000), line(Robot36, 1).total());   // 150,000 ms
  TEST_ASSERT_EQUAL_UINT64(us(150000), line(Robot36, 2).total());
  TEST_ASSERT_EQUAL_UINT64(us(299840), line(Robot72, 5).total());   // ~300 ms
  TEST_ASSERT_EQUAL_UINT64(us(446830), line(Martin1, 3).total());
  TEST_ASSERT_EQUAL_UINT64(us(428220), line(Scottie1, 1).total());  // 428,22 ms
}

static void test_scottie_first_line_has_start_sync() {
  fill(0, 0, 0);
  VecSink l0 = line(Scottie1, 0);
  TEST_ASSERT_EQUAL_UINT64(us(428220 + 9000), l0.total());
  TEST_ASSERT_EQUAL_UINT16(1200, l0.ev[0].hz);
  TEST_ASSERT_EQUAL_UINT32(us(9000), l0.ev[0].dur);
  TEST_ASSERT_EQUAL_UINT64(us(446830), line(Martin1, 0).total());  // pas de synchro de départ hors Scottie
}

static void test_event_counts() {
  fill(1, 2, 3);
  TEST_ASSERT_EQUAL_size_t(4 + 640, line(Robot36, 0).ev.size());  // 4 tons fixes + 320 Y + 320 chroma
  TEST_ASSERT_EQUAL_size_t(965, line(Martin1, 0).ev.size());      // la file (2048) en contient plus de deux
}

static void test_robot36_pixel_durations() {
  fill(0, 0, 0);
  VecSink l = line(Robot36, 0);
  TEST_ASSERT_EQUAL_UINT32(us(275), l.ev[2].dur);    // pixel Y
  TEST_ASSERT_EQUAL_UINT32(2200, l.ev[2 + 320 + 2].dur);  // pixel chroma 137,5 µs = 2200 unités, exact
}

static void test_pixel_frequency_range() {
  fill(0, 0, 0);
  TEST_ASSERT_EQUAL_UINT16(1500, line(Martin1, 0).ev[2].hz);  // noir : 1500 Hz
  fill(255, 255, 255);
  TEST_ASSERT_EQUAL_UINT16(2300, line(Martin1, 0).ev[2].hz);  // blanc : 2300 Hz
  fill(128, 128, 128);
  TEST_ASSERT_EQUAL_UINT16(1500 + 128 * 800 / 255, line(Martin1, 0).ev[2].hz);
}

static void test_martin_channel_order_is_green_blue_red() {
  fill(255, 0, 128);  // R=255 G=0 B=128
  VecSink l = line(Martin1, 0);
  TEST_ASSERT_EQUAL_UINT16(1500, l.ev[2].hz);                       // vert d'abord
  TEST_ASSERT_EQUAL_UINT16(1500 + 128 * 800 / 255, l.ev[323].hz);  // puis bleu (après le ton de 572 µs)
  TEST_ASSERT_EQUAL_UINT16(2300, l.ev[644].hz);                                              // puis rouge
}

static void test_robot36_even_odd_lines() {
  fill(255, 0, 0);  // rouge pur : Cr = 239 (comme le double de RadioLib, tronqué), Cb = 90
  VecSink even = line(Robot36, 0), odd = line(Robot36, 1);
  const size_t sep = 2 + 320;                        // séparateur juste après les pixels Y
  TEST_ASSERT_EQUAL_UINT16(1500, even.ev[sep].hz);   // ligne paire : séparateur 1500, Cr
  TEST_ASSERT_EQUAL_UINT16(2300, odd.ev[sep].hz);    // ligne impaire : séparateur 2300, Cb
  TEST_ASSERT_EQUAL_UINT16(1500 + 239 * 800 / 255, even.ev[sep + 2].hz);
  TEST_ASSERT_EQUAL_UINT16(1500 + 90 * 800 / 255, odd.ev[sep + 2].hz);
}

static void test_robot_luma_and_chroma_of_gray() {
  fill(128, 128, 128);  // Y = 16+112 = 126, Cb = Cr = 128
  VecSink l = line(Robot72, 0);
  TEST_ASSERT_UINT16_WITHIN(5, 1500 + 126 * 800 / 255, l.ev[2].hz);
  TEST_ASSERT_UINT16_WITHIN(5, 1500 + 128 * 800 / 255, l.ev[2 + 320 + 3].hz);
}

static void test_header_leader_break_and_vis() {
  VecSink s;
  fmSstvHeader(s, Robot36);  // VIS 8 = 0001000, poids faible d'abord, parité paire
  TEST_ASSERT_EQUAL_UINT64(us(910000), s.total());
  TEST_ASSERT_EQUAL_size_t(4 + 7 + 1 + 1, s.ev.size());
  TEST_ASSERT_EQUAL_UINT16(1900, s.ev[0].hz);  TEST_ASSERT_EQUAL_UINT32(us(300000), s.ev[0].dur);
  TEST_ASSERT_EQUAL_UINT16(1200, s.ev[1].hz);  TEST_ASSERT_EQUAL_UINT32(us(10000), s.ev[1].dur);
  TEST_ASSERT_EQUAL_UINT16(1900, s.ev[2].hz);  TEST_ASSERT_EQUAL_UINT32(us(300000), s.ev[2].dur);
  TEST_ASSERT_EQUAL_UINT16(1200, s.ev[3].hz);  TEST_ASSERT_EQUAL_UINT32(us(30000), s.ev[3].dur);  // start
  const uint16_t expected[7] = {1300, 1300, 1300, 1100, 1300, 1300, 1300};
  for (int i = 0; i < 7; i++) {
    TEST_ASSERT_EQUAL_UINT16(expected[i], s.ev[4 + i].hz);
    TEST_ASSERT_EQUAL_UINT32(us(30000), s.ev[4 + i].dur);
  }
  TEST_ASSERT_EQUAL_UINT16(1100, s.ev[11].hz);  // un seul 1 : le bit de parité complète à pair
  TEST_ASSERT_EQUAL_UINT16(1200, s.ev[12].hz);  // stop
}

static void test_header_parity_zero_when_even() {
  VecSink s;
  fmSstvHeader(s, Scottie1);  // VIS 60 = 0111100 : 4 uns, déjà pair
  TEST_ASSERT_EQUAL_UINT16(1300, s.ev[11].hz);
  VecSink m;
  fmSstvHeader(m, Martin1);  // VIS 44 = 0101100 : 3 uns, parité à 1
  TEST_ASSERT_EQUAL_UINT16(1100, m.ev[11].hz);
}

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
  RUN_TEST(test_line_duration_per_mode);
  RUN_TEST(test_scottie_first_line_has_start_sync);
  RUN_TEST(test_event_counts);
  RUN_TEST(test_robot36_pixel_durations);
  RUN_TEST(test_pixel_frequency_range);
  RUN_TEST(test_martin_channel_order_is_green_blue_red);
  RUN_TEST(test_robot36_even_odd_lines);
  RUN_TEST(test_robot_luma_and_chroma_of_gray);
  RUN_TEST(test_header_leader_break_and_vis);
  RUN_TEST(test_header_parity_zero_when_even);
  RUN_TEST(test_morse_paris_is_50_dits);
  RUN_TEST(test_morse_timing_scales_with_wpm);
  RUN_TEST(test_morse_letter_and_word_gaps);
  RUN_TEST(test_morse_ignores_unknown_and_zero_wpm);
  return UNITY_END();
}
