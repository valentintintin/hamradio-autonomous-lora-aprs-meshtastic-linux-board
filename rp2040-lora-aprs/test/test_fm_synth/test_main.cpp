#include <unity.h>
#include <math.h>
#include <vector>
#include <algorithm>
#include <cstdlib>
using std::max;
#include "fm/FmSynth.h"

static FmEventQueue q;
static FmSynth synth(q);

void setUp() {
  q.clear();
  synth.begin(FM_DEV_HZ);
}
void tearDown() {}

static const uint32_t SAMPLES_PER_MS = 16;  // 16 kHz
static uint32_t ms(uint32_t n) { return n * 1000 * FM_UNITS_PER_US; }

static std::vector<int32_t> run(uint32_t samples) {
  std::vector<int32_t> out;
  for (uint32_t i = 0; i < samples; i++) out.push_back(synth.step());
  return out;
}

static void test_queue_fifo_order_and_empty() {
  FmQueue<4> f;
  FmEvent e;
  TEST_ASSERT_TRUE(f.empty());
  TEST_ASSERT_FALSE(f.pop(e));
  for (uint16_t i = 1; i <= 3; i++) TEST_ASSERT_TRUE(f.push({100u * i, i}));
  TEST_ASSERT_EQUAL_UINT32(3, f.size());
  for (uint16_t i = 1; i <= 3; i++) {
    TEST_ASSERT_TRUE(f.pop(e));
    TEST_ASSERT_EQUAL_UINT16(i, e.hz);
    TEST_ASSERT_EQUAL_UINT32(100u * i, e.dur);
  }
  TEST_ASSERT_FALSE(f.pop(e));
}

static void test_queue_full_refuses_then_frees_slot() {
  FmQueue<4> f;
  for (uint16_t i = 0; i < 4; i++) TEST_ASSERT_TRUE(f.push({1, i}));  // capacité entière, pas N-1
  TEST_ASSERT_TRUE(f.full());
  TEST_ASSERT_FALSE(f.push({1, 99}));
  FmEvent e;
  TEST_ASSERT_TRUE(f.pop(e));
  TEST_ASSERT_EQUAL_UINT16(0, e.hz);
  TEST_ASSERT_TRUE(f.push({1, 4}));
  TEST_ASSERT_FALSE(f.push({1, 5}));
}

static void test_queue_wraps_around_many_times() {
  FmQueue<4> f;
  FmEvent e;
  for (uint32_t i = 0; i < 1000; i++) {  // les indices libres franchissent plusieurs fois la capacité
    TEST_ASSERT_TRUE(f.push({i, (uint16_t)i}));
    if (i % 3 == 2) {
      for (uint32_t k = i - 2; k <= i; k++) {
        TEST_ASSERT_TRUE(f.pop(e));
        TEST_ASSERT_EQUAL_UINT32(k, e.dur);
      }
    }
  }
}

static void test_queue_holds_a_quarter_second_of_afsk() {
  TEST_ASSERT_TRUE(FmEventQueue::capacity() >= 300);  // 1 événement par bit à 1200 bauds
}

static void test_silence_gives_zero_deviation() {
  q.push({ms(100), 0});
  for (int32_t v : run(100 * SAMPLES_PER_MS)) TEST_ASSERT_EQUAL_INT32(0, v);
}

static void test_tone_period_and_amplitude() {
  q.push({ms(100), 1000});  // 1000 Hz = 16 échantillons par période
  auto v = run(100 * SAMPLES_PER_MS);
  const int32_t devSteps = (int32_t)((uint64_t)FM_DEV_HZ * (1u << 25) / 32000000u);  // 2621
  // après la rampe de 5 ms (80 échantillons) : sinus de pleine amplitude, période 16
  int32_t peak = 0;
  for (size_t i = 160; i < v.size(); i++) {
    if (abs(v[i]) > peak) peak = abs(v[i]);
    TEST_ASSERT_INT32_WITHIN(2, v[i - 16], v[i]);
  }
  TEST_ASSERT_INT32_WITHIN(devSteps / 50, devSteps, peak);
  // sinus : l'échantillon d'une demi-période est l'opposé (±1 pas)
  TEST_ASSERT_INT32_WITHIN(devSteps / 50, -v[200], v[208]);
}

static int risingCrossings(const std::vector<int32_t>& v, size_t from, size_t to) {
  int n = 0;
  for (size_t i = from + 1; i < to; i++) n += v[i - 1] < 0 && v[i] >= 0;
  return n;
}

static void test_tone_frequency_exact_in_32_bit_math() {
  const uint16_t tones[] = {1200, 2200, 2300, 3000};  // 3000 Hz = plus haut ton accepté (limite des 32 bits)
  for (uint16_t f : tones) {
    q.clear();
    synth.begin(FM_DEV_HZ);
    q.push({ms(1100), f});
    auto v = run(1100 * SAMPLES_PER_MS);
    // 1 s pleine (après la rampe et les 100 premières ms) = f périodes, à une période près
    TEST_ASSERT_INT_WITHIN_MESSAGE(1, f, risingCrossings(v, 100 * SAMPLES_PER_MS, 1100 * SAMPLES_PER_MS), "cycles par seconde");
  }
}

static void test_audio_hz_above_limit_is_clamped() {
  q.push({ms(50), 65000});  // sans plafond le produit débit x durée déborderait 32 bits
  auto a = run(50 * SAMPLES_PER_MS);
  FmEventQueue q2;
  FmSynth s2(q2);
  s2.begin(FM_DEV_HZ);
  q2.push({ms(50), FM_MAX_AUDIO_HZ});
  for (int32_t x : a) TEST_ASSERT_EQUAL_INT32(s2.step(), x);
}

static void test_ramp_up_five_ms_without_click() {
  q.push({ms(50), 1000});
  auto v = run(10 * SAMPLES_PER_MS);
  // enveloppe croissante : l'amplitude par période de 16 échantillons augmente, 1er échantillon quasi nul
  TEST_ASSERT_TRUE(abs(v[0]) < 100);
  int32_t p0 = 0, p4 = 0, p5 = 0;
  for (int i = 0; i < 16; i++) p0 = max(p0, abs(v[i]));
  for (int i = 64; i < 80; i++) p4 = max(p4, abs(v[i]));
  for (int i = 96; i < 112; i++) p5 = max(p5, abs(v[i]));
  TEST_ASSERT_TRUE(p0 < p4);
  TEST_ASSERT_TRUE(p4 <= p5);
  TEST_ASSERT_INT32_WITHIN(60, 2621, p5);  // pleine échelle atteinte après ~80 échantillons
}

static void test_ramp_down_then_idle() {
  q.push({ms(20), 1500});
  q.push({ms(20), 0});
  synth.setDraining(true);
  run(20 * SAMPLES_PER_MS);
  TEST_ASSERT_FALSE(synth.idle());
  auto v = run(20 * SAMPLES_PER_MS);  // silence : la note finit en descente, puis plus rien
  TEST_ASSERT_TRUE(abs(v[2]) > 0);
  TEST_ASSERT_EQUAL_INT32(0, v[v.size() - 1]);
  for (size_t i = 90; i < v.size(); i++) TEST_ASSERT_EQUAL_INT32(0, v[i]);  // rampe de 80 échantillons
  TEST_ASSERT_TRUE(synth.idle());
  TEST_ASSERT_EQUAL_UINT32(0, synth.underruns());
}

// Un changement de fréquence au milieu d'un échantillon intègre la phase au prorata du temps passé à chaque fréquence.
static void test_phase_integrates_inside_sample() {
  // 600 unités à 1000 Hz + 400 unités à 2000 Hz dans le même échantillon, répétés
  for (int i = 0; i < 100; i++) {
    q.push({600, 1000});
    q.push({400, 2000});
  }
  // Même signal avec une seule fréquence moyenne (1000*0,6 + 2000*0,4 = 1400 Hz) : mêmes déviations
  FmEventQueue q2;
  FmSynth s2(q2);
  s2.begin(FM_DEV_HZ);
  q2.push({100 * FM_SAMPLE_UNITS, 1400});
  for (int i = 0; i < 100; i++) TEST_ASSERT_INT32_WITHIN(2, s2.step(), synth.step());
}

static void test_event_boundary_not_quantized_to_samples() {
  // Événements de 2,2 échantillons (137,5 µs) : leur durée n'est pas arrondie à 2 ou 3 échantillons
  q.push({ms(10), 2000});
  uint32_t evUnits = 2200;  // 137,5 µs
  FmEventQueue q2;
  FmSynth s2(q2);
  s2.begin(FM_DEV_HZ);
  for (int i = 0; i < 20; i++) q2.push({evUnits, 2000});
  q2.push({ms(10), 2000});
  // 20 événements de 2200 unités = 44 échantillons exactement : s2 doit rester identique à un ton continu
  for (int i = 0; i < 44; i++) TEST_ASSERT_INT32_WITHIN(2, synth.step(), s2.step());
}

static void test_underrun_keeps_last_frequency_and_counts_once() {
  q.push({ms(10), 1000});
  run(10 * SAMPLES_PER_MS);
  TEST_ASSERT_EQUAL_UINT32(0, synth.underruns());
  auto v = run(48);  // file vide : la note continue, un seul épisode compté
  TEST_ASSERT_EQUAL_UINT32(1, synth.underruns());
  int32_t peak = 0;
  for (int32_t x : v) peak = max(peak, abs(x));
  TEST_ASSERT_TRUE(peak > 2000);  // toujours modulé : dernière fréquence conservée
  TEST_ASSERT_INT32_WITHIN(2, v[0], v[16]);  // et phase continue de période 16
  q.push({ms(5), 1000});  // le flux reprend, sans plantage ni nouveau compte
  run(16);
  TEST_ASSERT_EQUAL_UINT32(1, synth.underruns());
  run(5 * SAMPLES_PER_MS + 32);  // nouvel épisode
  TEST_ASSERT_EQUAL_UINT32(2, synth.underruns());
}

static void test_no_underrun_before_first_event_or_while_draining() {
  run(100);  // la file se remplit : pas encore d'événement consommé
  TEST_ASSERT_EQUAL_UINT32(0, synth.underruns());
  q.push({ms(5), 1000});
  synth.setDraining(true);
  run(10 * SAMPLES_PER_MS);  // fin de flux annoncée
  TEST_ASSERT_EQUAL_UINT32(0, synth.underruns());
}

static void test_zero_duration_event_is_ignored() {
  q.push({0, 2000});
  q.push({ms(10), 1000});
  auto v = run(10 * SAMPLES_PER_MS);
  int32_t peak = 0;
  for (size_t i = 100; i < v.size(); i++) peak = max(peak, abs(v[i]));
  TEST_ASSERT_TRUE(peak > 2500);
}

int main() {
  UNITY_BEGIN();
  RUN_TEST(test_queue_fifo_order_and_empty);
  RUN_TEST(test_queue_full_refuses_then_frees_slot);
  RUN_TEST(test_queue_wraps_around_many_times);
  RUN_TEST(test_queue_holds_a_quarter_second_of_afsk);
  RUN_TEST(test_silence_gives_zero_deviation);
  RUN_TEST(test_tone_period_and_amplitude);
  RUN_TEST(test_tone_frequency_exact_in_32_bit_math);
  RUN_TEST(test_audio_hz_above_limit_is_clamped);
  RUN_TEST(test_ramp_up_five_ms_without_click);
  RUN_TEST(test_ramp_down_then_idle);
  RUN_TEST(test_phase_integrates_inside_sample);
  RUN_TEST(test_event_boundary_not_quantized_to_samples);
  RUN_TEST(test_underrun_keeps_last_frequency_and_counts_once);
  RUN_TEST(test_no_underrun_before_first_event_or_while_draining);
  RUN_TEST(test_zero_duration_event_is_ignored);
  return UNITY_END();
}
