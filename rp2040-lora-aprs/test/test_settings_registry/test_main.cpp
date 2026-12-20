#include <unity.h>
#include "config/SettingsRegistry.h"

void setUp() {}
void tearDown() {}

// Détecte p.ex. min > max (bug corrigé dans 82cf1a59) ou défaut hors plage.
static void test_ranges_are_coherent() {
  static Settings s;
  getDefaultSettings(s);
  static SettingsRegistry reg;
  reg.init(s);

  TEST_ASSERT_GREATER_THAN(0, reg.count());
  char buf[128], msg[160];
  for (int i = 0; i < reg.count(); i++) {
    const SettingEntry* e = reg.entryAt(i);
    if (!e->hasRange) {
      continue;
    }
    snprintf(msg, sizeof(msg), "%s : min %.0f > max %.0f", e->key, e->min, e->max);
    TEST_ASSERT_TRUE_MESSAGE(e->min <= e->max, msg);

    TEST_ASSERT_TRUE(reg.get(e->key, buf, sizeof(buf)));
    const float v = atof(buf);
    snprintf(msg, sizeof(msg), "%s : défaut %s hors [%.0f, %.0f]", e->key, buf, e->min, e->max);
    TEST_ASSERT_TRUE_MESSAGE(v >= e->min && v <= e->max, msg);
  }
}

// Une valeur booléenne non reconnue est refusée, la valeur précédente est conservée.
static void test_bool_parsing() {
  static Settings s;
  getDefaultSettings(s);
  static SettingsRegistry reg;
  reg.init(s);

  char buf[16];
  TEST_ASSERT_TRUE(reg.set("system.watchdog", "TRUE"));
  TEST_ASSERT_TRUE(reg.get("system.watchdog", buf, sizeof(buf)));
  TEST_ASSERT_EQUAL_STRING("true", buf);

  TEST_ASSERT_TRUE(reg.set("system.watchdog", "off"));
  TEST_ASSERT_TRUE(reg.get("system.watchdog", buf, sizeof(buf)));
  TEST_ASSERT_EQUAL_STRING("false", buf);

  TEST_ASSERT_TRUE(reg.set("system.watchdog", "TRUE"));
  TEST_ASSERT_FALSE(reg.set("system.watchdog", "yes"));
  TEST_ASSERT_TRUE(reg.get("system.watchdog", buf, sizeof(buf)));
  TEST_ASSERT_EQUAL_STRING("true", buf);
}

int main() {
  UNITY_BEGIN();
  RUN_TEST(test_ranges_are_coherent);
  RUN_TEST(test_bool_parsing);
  return UNITY_END();
}
