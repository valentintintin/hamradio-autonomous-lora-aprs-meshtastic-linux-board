#include <unity.h>
#include "core/RadioHealth.h"

void setUp() {}
void tearDown() {}

static void test_chip_state() {
  TEST_ASSERT_TRUE(radioChipState(0x52) == RadioChipState::Rx);      // RX, commande OK
  TEST_ASSERT_TRUE(radioChipState(0x2A) == RadioChipState::NotRx);   // STDBY_RC
  TEST_ASSERT_TRUE(radioChipState(0x6C) == RadioChipState::NotRx);   // TX
  TEST_ASSERT_TRUE(radioChipState(0x00) == RadioChipState::Dead);
  TEST_ASSERT_TRUE(radioChipState(0xFF) == RadioChipState::Dead);
}

int main() {
  UNITY_BEGIN();
  RUN_TEST(test_chip_state);
  return UNITY_END();
}
