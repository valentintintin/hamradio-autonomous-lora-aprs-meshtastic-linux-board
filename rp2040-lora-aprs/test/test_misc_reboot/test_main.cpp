#include <unity.h>
#include <fcntl.h>
#include <string>
#include <cstring>
#include <Arduino.h>
#include <unistd.h>
#include "core/Reboot.h"

void setUp() {}
void tearDown() {}

// rp2040.reboot()/rebootToBootloader() écrivent sur stderr en natif : on le capture.
static char CAP[] = "/tmp/misc_reboot_XXXXXX";  // fichier temporaire créé dans main()
static int saved = -1, cap = -1;
static void capStart() {
  fflush(stderr);
  cap = open(CAP, O_RDWR | O_CREAT | O_TRUNC, 0644);
  saved = dup(2);
  dup2(cap, 2);
}
static std::string capEnd() {
  fflush(stderr);
  std::string s;
  char b[256];
  lseek(cap, 0, SEEK_SET);
  ssize_t n;
  while ((n = read(cap, b, sizeof(b))) > 0) s.append(b, n);
  dup2(saved, 2);
  close(saved);
  close(cap);
  return s;
}

static void test_delays_ordering() {
  // Depuis la radio, la réponse doit avoir le temps d'être émise (CAD ~4 s + antenne).
  TEST_ASSERT_TRUE(REBOOT_DELAY_RADIO_MS >= 5000);
  TEST_ASSERT_TRUE(REBOOT_DELAY_LOCAL_MS < REBOOT_DELAY_RADIO_MS);
}

static void test_single_pending_then_fires_and_rearms() {
  capStart();
  TEST_ASSERT_TRUE(requestReboot(false, 300) == RebootResult::Scheduled);
  TEST_ASSERT_TRUE(requestReboot(false, 300) == RebootResult::AlreadyPending);
  TEST_ASSERT_TRUE(requestReboot(true, 0) == RebootResult::AlreadyPending);  // même en DFU
  delay(100);
  TEST_ASSERT_EQUAL_STRING("", capEnd().c_str());  // pas avant le délai
  capStart();
  delay(500);
  std::string s = capEnd();
  TEST_ASSERT_NOT_NULL(strstr(s.c_str(), "rp2040.reboot()"));
  TEST_ASSERT_NULL(strstr(s.c_str(), "Bootloader"));
  // natif : revient, une nouvelle demande est possible
  capStart();
  TEST_ASSERT_TRUE(requestReboot(true, 50) == RebootResult::Scheduled);
  delay(400);
  s = capEnd();
  TEST_ASSERT_NOT_NULL(strstr(s.c_str(), "rebootToBootloader()"));
}

static void test_radio_delay_keeps_pending() {
  TEST_ASSERT_TRUE(requestReboot(false, REBOOT_DELAY_RADIO_MS) == RebootResult::Scheduled);
  delay(600);
  TEST_ASSERT_TRUE(requestReboot(false, 0) == RebootResult::AlreadyPending);
}

int main() {
  close(mkstemp(CAP));
  UNITY_BEGIN();
  RUN_TEST(test_delays_ordering);
  RUN_TEST(test_single_pending_then_fires_and_rearms);
  RUN_TEST(test_radio_delay_keeps_pending);
  int r = UNITY_END();
  fflush(stdout);
  unlink(CAP);
  _exit(r);
}
