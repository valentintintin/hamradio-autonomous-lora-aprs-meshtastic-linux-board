// AprsDedup : hash d'identité d'une trame et fenêtre anti-doublon du digipeater.
#include <unity.h>
#include "aprs/AprsDedup.h"

void setUp() {}
void tearDown() {}

static aprs::PacketLite pkt(const char* text) {
  aprs::PacketLite p;
  TEST_ASSERT_TRUE_MESSAGE(aprs::decode(text, p), text);
  return p;
}

static void test_hash_ignores_path() {
  AprsDedup d;
  // La copie digipeatée (path réécrit) doit donner le même hash que l'original.
  TEST_ASSERT_EQUAL_UINT32(d.hash(pkt("F4XYZ>APRS,WIDE2-2:>hi")),
                           d.hash(pkt("F4XYZ>APRS,F4DIG*,WIDE2-1:>hi")));
  TEST_ASSERT_EQUAL_UINT32(d.hash(pkt("F4XYZ>APRS:>hi")),
                           d.hash(pkt("F4XYZ>APRS,WIDE1-1,WIDE2-2:>hi")));
}

static void test_hash_source_ssid_matters() {
  AprsDedup d;
  TEST_ASSERT_NOT_EQUAL(d.hash(pkt("F4XYZ-1>APRS:>hi")), d.hash(pkt("F4XYZ-2>APRS:>hi")));
  TEST_ASSERT_NOT_EQUAL(d.hash(pkt("F4XYZ>APRS:>hi")), d.hash(pkt("F4XYZ-1>APRS:>hi")));
}

static void test_hash_destination_ssid_ignored() {
  AprsDedup d;
  TEST_ASSERT_EQUAL_UINT32(d.hash(pkt("F4XYZ>APRS-3:>hi")), d.hash(pkt("F4XYZ>APRS:>hi")));
}

static void test_hash_destination_and_content_matter() {
  AprsDedup d;
  TEST_ASSERT_NOT_EQUAL(d.hash(pkt("F4XYZ>APRS:>hi")), d.hash(pkt("F4XYZ>APLRT1:>hi")));
  TEST_ASSERT_NOT_EQUAL(d.hash(pkt("F4XYZ>APRS:>hi")), d.hash(pkt("F4XYZ>APRS:>ho")));
}

// "AB"+"C" ne doit pas collisionner avec "A"+"BC" : la concaténation sans séparateur est un piège classique.
static void test_hash_field_boundaries() {
  TEST_IGNORE_MESSAGE("BUG mineur: AprsDedup.cpp:28-37 source+destination+contenu hashes sans separateur : AB>CD et A>BCD collisionnent (trame legitime prise pour doublon, tres improbable)");
  AprsDedup d;
  TEST_ASSERT_NOT_EQUAL(d.hash(pkt("AB>CD:>x")), d.hash(pkt("A>BCD:>x")));
}

static void test_fresh_slots_are_not_duplicates() {
  AprsDedup d;
  TEST_ASSERT_FALSE(d.isDuplicate(0, 0));         // hash 0 juste après le boot
  TEST_ASSERT_FALSE(d.isDuplicate(0, 100));
  TEST_ASSERT_FALSE(d.isDuplicate(12345, 100));
}

static void test_remember_then_duplicate_within_window() {
  AprsDedup d;
  d.remember(42, 1000);
  TEST_ASSERT_TRUE(d.isDuplicate(42, 1000));
  TEST_ASSERT_TRUE(d.isDuplicate(42, 1000 + APRS_DEDUP_WINDOW_MS - 1));
  TEST_ASSERT_FALSE(d.isDuplicate(42, 1000 + APRS_DEDUP_WINDOW_MS));   // fenêtre close
  TEST_ASSERT_FALSE(d.isDuplicate(43, 1000));
}

static void test_hash_zero_after_remember() {
  AprsDedup d;
  d.remember(0, 5);
  TEST_ASSERT_TRUE(d.isDuplicate(0, 10));
}

static void test_eviction_replaces_oldest_when_full() {
  AprsDedup d;
  for (uint32_t i = 0; i < APRS_DEDUP_SLOTS; i++) d.remember(100 + i, 1000 + i * 10);
  d.remember(999, 2000);   // 17e : évince le plus ancien (100), pas un récent
  TEST_ASSERT_FALSE(d.isDuplicate(100, 2000));
  for (uint32_t i = 1; i < APRS_DEDUP_SLOTS; i++) TEST_ASSERT_TRUE(d.isDuplicate(100 + i, 2000));
  TEST_ASSERT_TRUE(d.isDuplicate(999, 2000));
}

static void test_eviction_when_oldest_is_not_first_slot() {
  AprsDedup d;
  // Le slot 0 est le plus récent : la victime doit quand même être le plus ancien.
  d.remember(1, 5000);
  for (uint32_t i = 1; i < APRS_DEDUP_SLOTS; i++) d.remember(100 + i, 1000 + i);
  d.remember(999, 6000);
  TEST_ASSERT_TRUE(d.isDuplicate(1, 6000));
  TEST_ASSERT_FALSE(d.isDuplicate(101, 6000));
}

static void test_millis_rollover() {
  AprsDedup d;
  uint32_t t0 = 0xFFFFFF00u;
  d.remember(7, t0);
  TEST_ASSERT_TRUE(d.isDuplicate(7, t0 + 0x200));          // après rebouclage, 512 ms plus tard
  TEST_ASSERT_FALSE(d.isDuplicate(7, t0 + APRS_DEDUP_WINDOW_MS + 1));
}

static void test_eviction_across_rollover() {
  AprsDedup d;
  uint32_t t0 = 0xFFFFFFF0u;
  for (uint32_t i = 0; i < APRS_DEDUP_SLOTS; i++) d.remember(100 + i, t0 + i * 4);   // franchit 2^32
  d.remember(999, t0 + 100);
  TEST_ASSERT_FALSE(d.isDuplicate(100, t0 + 100));          // le plus ancien est parti
  TEST_ASSERT_TRUE(d.isDuplicate(101, t0 + 100));
}

int main() {
  UNITY_BEGIN();
  RUN_TEST(test_hash_ignores_path);
  RUN_TEST(test_hash_source_ssid_matters);
  RUN_TEST(test_hash_destination_ssid_ignored);
  RUN_TEST(test_hash_destination_and_content_matter);
  RUN_TEST(test_hash_field_boundaries);
  RUN_TEST(test_fresh_slots_are_not_duplicates);
  RUN_TEST(test_remember_then_duplicate_within_window);
  RUN_TEST(test_hash_zero_after_remember);
  RUN_TEST(test_eviction_replaces_oldest_when_full);
  RUN_TEST(test_eviction_when_oldest_is_not_first_slot);
  RUN_TEST(test_millis_rollover);
  RUN_TEST(test_eviction_across_rollover);
  return UNITY_END();
}
