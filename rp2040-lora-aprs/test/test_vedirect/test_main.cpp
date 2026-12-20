#include <unity.h>
#include <string>
#include "hal/chargers/VeDirectParser.h"

void setUp() {}
void tearDown() {}

// Bloc texte VE.Direct complet ; corrupt = faux octet de checksum.
static std::string block(const std::string& fields, bool corrupt = false) {
  std::string s = "\r\n" + fields + "Checksum\t";
  uint8_t sum = 0;
  for (char c : s) sum += (uint8_t)c;
  s += (char)(uint8_t)((256 - sum) + (corrupt ? 1 : 0));
  return s;
}

// Renvoie true si au moins un bloc valide a été vu.
static bool feedAll(VeDirectParser& p, const std::string& s) {
  bool ok = false;
  for (char c : s) ok |= p.feed((uint8_t)c);
  return ok;
}

static void test_valid_block_applied() {
  VeDirectParser p;
  TEST_ASSERT_TRUE(feedAll(p, block("PID\t0xA042\r\nV\t12800\r\nI\t-180\r\nVPV\t18000\r\nPPV\t6\r\nCS\t3\r\nSOC\t850\r\n")));
  const auto& v = p.values();
  TEST_ASSERT_EQUAL_INT32(12800, v.v_mv);
  TEST_ASSERT_EQUAL_INT32(-180, v.i_ma);
  TEST_ASSERT_EQUAL_INT32(18000, v.vpv_mv);
  TEST_ASSERT_EQUAL_INT32(6, v.ppv_w);
  TEST_ASSERT_EQUAL_INT32(3, v.cs);
  TEST_ASSERT_EQUAL_INT32(850, v.soc_permille);
}

static void test_bad_checksum_ignored() {
  VeDirectParser p;
  TEST_ASSERT_TRUE(feedAll(p, block("V\t12800\r\n")));
  TEST_ASSERT_FALSE(feedAll(p, block("V\t9999\r\n", true)));
  TEST_ASSERT_EQUAL_INT32(12800, p.values().v_mv);
  // Octet perdu dans le bloc : rejeté aussi, et le bloc suivant repart proprement.
  std::string torn = block("V\t11111\r\n");
  torn.erase(5, 1);
  TEST_ASSERT_FALSE(feedAll(p, torn));
  TEST_ASSERT_TRUE(feedAll(p, block("V\t12700\r\n")));
  TEST_ASSERT_EQUAL_INT32(12700, p.values().v_mv);
}

// Une étiquette inconnue (PID, FW, SER#...) ne doit écrire dans aucun champ.
static void test_unknown_label_no_effect() {
  VeDirectParser p;
  TEST_ASSERT_TRUE(feedAll(p, block("V\t12800\r\nFW\t150\r\nSER#\tHQ1234ABCDE\r\nERR\t0\r\n")));
  const auto& v = p.values();
  TEST_ASSERT_EQUAL_INT32(12800, v.v_mv);
  TEST_ASSERT_FALSE(v.has_i);
  TEST_ASSERT_FALSE(v.has_vpv);
  TEST_ASSERT_FALSE(v.has_cs);
  TEST_ASSERT_FALSE(v.has_soc);
}

int main() {
  UNITY_BEGIN();
  RUN_TEST(test_valid_block_applied);
  RUN_TEST(test_bad_checksum_ignored);
  RUN_TEST(test_unknown_label_no_effect);
  return UNITY_END();
}
