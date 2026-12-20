#include <unity.h>
#include "core/Log.h"
#include "core/StringPrint.h"
#include <cstring>

LogLevel g_log_level_saved;
void setUp() { g_log_level_saved = g_log_level; }
void tearDown() { g_log_level = g_log_level_saved; currentTime = 0; }

static void test_uptime_format_epoch() {
  char buf[40];
  currentTime = 0;
  logUptime(buf, sizeof(buf));
  // date UTC du démarrage + " up hh:mm:ss"
  TEST_ASSERT_EQUAL_STRING_LEN("1970-01-01T00:00:00 up ", buf, 23);
  TEST_ASSERT_EQUAL(strlen("1970-01-01T00:00:00 up 00:00:00"), strlen(buf));
}

static void test_uptime_uses_utc_date() {
  char buf[40];
  currentTime = 1700000000;  // 2023-11-14 22:13:20 UTC
  logUptime(buf, sizeof(buf));
  TEST_ASSERT_EQUAL_STRING_LEN("2023-11-14T22:13:20 up ", buf, 23);
  currentTime = 951782400;   // 2000-02-29 00:00:00 UTC (année bissextile)
  logUptime(buf, sizeof(buf));
  TEST_ASSERT_EQUAL_STRING_LEN("2000-02-29T00:00:00 up ", buf, 23);
}

static void test_uptime_hms_fields_are_numeric() {
  char buf[40];
  logUptime(buf, sizeof(buf));
  const char* up = strstr(buf, " up ");
  TEST_ASSERT_NOT_NULL(up);
  unsigned h, m, s;
  TEST_ASSERT_EQUAL(3, sscanf(up, " up %u:%u:%u", &h, &m, &s));
  TEST_ASSERT_LESS_THAN(60, m);
  TEST_ASSERT_LESS_THAN(60, s);
}

// Tampon trop court : pas de débordement, chaîne toujours terminée.
static void test_uptime_small_buffer_no_overflow() {
  for (size_t len = 1; len < 40; len++) {
    char raw[64];
    memset(raw, 0x7E, sizeof(raw));
    currentTime = 1700000000;
    logUptime(raw, len);
    TEST_ASSERT_LESS_THAN_MESSAGE(len, strlen(raw), "chaîne non terminée dans le tampon");
    for (size_t i = len; i < sizeof(raw); i++) {
      TEST_ASSERT_EQUAL_HEX8_MESSAGE(0x7E, (uint8_t)raw[i], "écriture hors tampon");
    }
  }
}

static void test_parse_log_level() {
  TEST_ASSERT_EQUAL(LOG_NONE, parseLogLevel("none"));
  TEST_ASSERT_EQUAL(LOG_NONE, parseLogLevel("0"));
  TEST_ASSERT_EQUAL(LOG_ERROR, parseLogLevel("error"));
  TEST_ASSERT_EQUAL(LOG_ERROR, parseLogLevel("1"));
  TEST_ASSERT_EQUAL(LOG_WARN, parseLogLevel("warn"));
  TEST_ASSERT_EQUAL(LOG_WARN, parseLogLevel("2"));
  TEST_ASSERT_EQUAL(LOG_INFO, parseLogLevel("info"));
  TEST_ASSERT_EQUAL(LOG_DEBUG, parseLogLevel("debug"));
  TEST_ASSERT_EQUAL(LOG_DEBUG, parseLogLevel("4"));
  TEST_ASSERT_EQUAL(LOG_TRACE, parseLogLevel("trace"));
  TEST_ASSERT_EQUAL(LOG_TRACE, parseLogLevel("5"));
  // valeur inconnue : repli sur info
  TEST_ASSERT_EQUAL(LOG_INFO, parseLogLevel("garbage"));
  TEST_ASSERT_EQUAL(LOG_INFO, parseLogLevel(""));
  TEST_ASSERT_EQUAL(LOG_INFO, parseLogLevel("6"));
}

static void test_level_names_roundtrip() {
  for (int l = LOG_NONE; l <= LOG_TRACE; l++) {
    TEST_ASSERT_EQUAL(l, parseLogLevel(logLevelName((LogLevel)l)));
  }
  TEST_ASSERT_EQUAL_STRING("?", logLevelName((LogLevel)42));
  TEST_ASSERT_EQUAL_STRING("E", logLevelPrefix(LOG_ERROR));
  TEST_ASSERT_EQUAL_STRING("W", logLevelPrefix(LOG_WARN));
  TEST_ASSERT_EQUAL_STRING("I", logLevelPrefix(LOG_INFO));
  TEST_ASSERT_EQUAL_STRING("D", logLevelPrefix(LOG_DEBUG));
  TEST_ASSERT_EQUAL_STRING("T", logLevelPrefix(LOG_TRACE));
}

// Les niveaux supérieurs au seuil ne doivent rien émettre ni évaluer l'écriture série.
static void test_log_level_filtering_evaluates_nothing() {
  g_log_level = LOG_WARN;
  int evaluated = 0;
  LOG_I("TEST", "%d", ++evaluated);
  LOG_D("TEST", "%d", ++evaluated);
  TEST_ASSERT_EQUAL(0, evaluated);
  g_log_level = LOG_NONE;
  LOG_E("TEST", "%d", ++evaluated);
  TEST_ASSERT_EQUAL(0, evaluated);
  g_log_level = LOG_TRACE;
  LOG_T("TEST", "%d", ++evaluated);
  TEST_ASSERT_GREATER_THAN(0, evaluated);  // émis (évalué 2x en natif à cause du tee)
}

int main() {
  UNITY_BEGIN();
  RUN_TEST(test_uptime_format_epoch);
  RUN_TEST(test_uptime_uses_utc_date);
  RUN_TEST(test_uptime_hms_fields_are_numeric);
  RUN_TEST(test_uptime_small_buffer_no_overflow);
  RUN_TEST(test_parse_log_level);
  RUN_TEST(test_level_names_roundtrip);
  RUN_TEST(test_log_level_filtering_evaluates_nothing);
  return UNITY_END();
}
