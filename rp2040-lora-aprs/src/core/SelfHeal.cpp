#include "core/SelfHeal.h"
#include "core/Log.h"
#include "core/Reboot.h"
#include "core/ScratchRegisters.h"
#include <Arduino.h>
#include <hardware/structs/watchdog.h>

#define TAG "SELFHEAL"
#define SELFHEAL_MAX_REBOOTS 3
#define SELFHEAL_HEALTHY_MS  (10UL * 60UL * 1000UL)

static volatile unsigned long s_last_problem_ms = 0;
static bool s_loaded = false;

// Le scratch n'est valide qu'après un reset à chaud (cf. ScratchRegisters.h).
static uint32_t loadCount() {
  if (!s_loaded) {
    s_loaded = true;
    auto reason = rp2040.getResetReason();
    if (reason != RP2040::SOFT_RESET && reason != RP2040::WDT_RESET) {
      watchdog_hw->scratch[SCRATCH_SELFHEAL_REBOOT_COUNT] = 0;
    }
  }
  return watchdog_hw->scratch[SCRATCH_SELFHEAL_REBOOT_COUNT];
}

bool selfHealReboot() {
  uint32_t n = loadCount();
  if (n >= SELFHEAL_MAX_REBOOTS) {
    static bool warned = false;
    if (!warned) {
      warned = true;
      LOG_E(TAG, "%lu reboots d'auto-réparation consécutifs : mode dégradé, plus de reboot", (unsigned long)n);
    }
    return false;
  }
  watchdog_hw->scratch[SCRATCH_SELFHEAL_REBOOT_COUNT] = n + 1;  // avant : le reboot peut survenir tout de suite
  if (requestReboot(false, REBOOT_DELAY_LOCAL_MS) != RebootResult::Scheduled) {
    watchdog_hw->scratch[SCRATCH_SELFHEAL_REBOOT_COUNT] = n;
    return false;
  }
  return true;
}

void selfHealProblem() {
  s_last_problem_ms = millis();
}

void selfHealTick() {
  if (millis() >= SELFHEAL_HEALTHY_MS && millis() - s_last_problem_ms >= SELFHEAL_HEALTHY_MS && loadCount() != 0) {
    watchdog_hw->scratch[SCRATCH_SELFHEAL_REBOOT_COUNT] = 0;
    LOG_I(TAG, "10 min sans problème : compteur de reboots d'auto-réparation remis à zéro");
  }
}
