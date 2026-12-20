// SelfHeal après un reset à chaud : le compteur du scratch est conservé (sinon la limite de 3 ne tiendrait jamais).
#include <unity.h>
#include <Arduino.h>
#include "core/SelfHeal.h"
#include "core/ScratchRegisters.h"
#include <hardware/structs/watchdog.h>

#define HEAL watchdog_hw->scratch[SCRATCH_SELFHEAL_REBOOT_COUNT]

void setUp() {}
void tearDown() {}

static void test_warm_reset_keeps_counter_and_enforces_limit() {
  *reinterpret_cast<int*>(&rp2040) = (int)RP2040::WDT_RESET;  // _reset_reason privé, seul membre
  HEAL = 3;
  TEST_ASSERT_FALSE(selfHealReboot());
  TEST_ASSERT_EQUAL_UINT32(3, HEAL);
}

int main() {
  UNITY_BEGIN();
  RUN_TEST(test_warm_reset_keeps_counter_and_enforces_limit);
  return UNITY_END();
}
