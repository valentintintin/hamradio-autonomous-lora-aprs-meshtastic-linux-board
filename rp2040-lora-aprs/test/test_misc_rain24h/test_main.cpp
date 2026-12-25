// Pluie des dernières 24 h calculée depuis le compteur total de la WH65B.
#include <unity.h>
#include "radio/Rain24h.h"

void setUp() {}
void tearDown() {}

static const uint32_t H = RAIN_HOUR_MS;

// Une trame toutes les 30 min de `from` à `to` (heures), compteur constant ; renvoie le dernier résultat.
static float feed(Rain24h& r, float counter, uint32_t t0, int from, int to) {
  float v = -1;
  for (int half = from * 2; half <= to * 2; half++) {
    v = r.update(counter, t0 + half * (H / 2));
  }
  return v;
}

static void test_unknown_during_first_24h() {
  Rain24h r;
  TEST_ASSERT_EQUAL_FLOAT(-1, feed(r, 500, 0, 0, 23));
  TEST_ASSERT_EQUAL_FLOAT(0, r.update(500, 24 * H));  // le total de la station n'est pas compté comme de la pluie
}

static void test_rain_counted_then_forgotten_after_24h() {
  Rain24h r;
  feed(r, 100, 0, 0, 30);
  TEST_ASSERT_FLOAT_WITHIN(0.01, 5, r.update(105, 30 * H + 60000));
  TEST_ASSERT_FLOAT_WITHIN(0.01, 7, r.update(107, 40 * H));
  TEST_ASSERT_FLOAT_WITHIN(0.01, 7, feed(r, 107, 0, 41, 53));
  TEST_ASSERT_FLOAT_WITHIN(0.01, 2, feed(r, 107, 0, 54, 63));  // les 5 mm de la 30e heure sont sortis
  TEST_ASSERT_FLOAT_WITHIN(0.01, 0, feed(r, 107, 0, 64, 65));
}

static void test_station_reset_is_not_rain() {
  Rain24h r;
  feed(r, 300, 0, 0, 25);
  TEST_ASSERT_FLOAT_WITHIN(0.01, 0, r.update(0, 25 * H + 60000));
  TEST_ASSERT_FLOAT_WITHIN(0.01, 3, r.update(3, 25 * H + 120000));
}

static void test_short_silence_keeps_rain_long_silence_restarts() {
  Rain24h r;
  feed(r, 10, 0, 0, 25);
  TEST_ASSERT_FLOAT_WITHIN(0.01, 4, r.update(14, 28 * H));   // 3 h muette : la pluie est comptée au retour
  TEST_ASSERT_EQUAL_FLOAT(-1, r.update(90, 53 * H));         // 25 h muette : date de la pluie inconnue
  TEST_ASSERT_FLOAT_WITHIN(0.01, 0, feed(r, 90, 0, 53, 77));
}

// millis() reboucle après ~49 jours.
static void test_millis_rollover() {
  Rain24h r;
  const uint32_t t0 = 0u - 25 * H;
  feed(r, 10, t0, 0, 24);
  TEST_ASSERT_FLOAT_WITHIN(0.01, 6, feed(r, 16, t0, 25, 30));
}

int main() {
  UNITY_BEGIN();
  RUN_TEST(test_unknown_during_first_24h);
  RUN_TEST(test_rain_counted_then_forgotten_after_24h);
  RUN_TEST(test_station_reset_is_not_rain);
  RUN_TEST(test_short_silence_keeps_rain_long_silence_restarts);
  RUN_TEST(test_millis_rollover);
  return UNITY_END();
}
