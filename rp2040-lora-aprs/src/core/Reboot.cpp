#include "core/Reboot.h"
#include "core/ScratchRegisters.h"
#include <Arduino.h>
#include <hardware/structs/watchdog.h>
#include <FreeRTOS.h>
#include <task.h>

namespace {

constexpr uint32_t REBOOT_TASK_STACK_WORDS = 2048;
constexpr uint32_t REBOOT_TASK_PRIORITY = 1;

bool reboot_dfu = false;
uint32_t reboot_delay_ms = 0;
bool reboot_pending = false;

void rebootTask(void*) {
  vTaskDelay(pdMS_TO_TICKS(reboot_delay_ms));
  if (reboot_dfu) {
    rp2040.rebootToBootloader();
  } else {
    rebootNow();
  }

  // Atteint seulement en natif (le reboot matériel ne revient pas).
  reboot_pending = false;
  vTaskDelete(nullptr);
}

}  // namespace

void rebootNow() {
  watchdog_hw->scratch[SCRATCH_WDT_REBOOT_COUNT] = WDT_COUNT_REBOOT_VOULU;
  rp2040.reboot();
}

RebootResult requestReboot(bool dfu, uint32_t delayMs) {
  // Prise de "pending" atomique : deux tâches (cœurs SMP) ne créent pas deux reboots.
  taskENTER_CRITICAL();
  const bool already = reboot_pending;
  reboot_pending = true;
  taskEXIT_CRITICAL();
  if (already) {
    return RebootResult::AlreadyPending;
  }

  // Les paramètres sont lus par la tâche après notre retour : état de fichier, pas de pile.
  reboot_dfu = dfu;
  reboot_delay_ms = delayMs;
  if (xTaskCreate(rebootTask, "reboot", REBOOT_TASK_STACK_WORDS, nullptr, REBOOT_TASK_PRIORITY, nullptr) != pdTRUE) {
    reboot_pending = false;
    return RebootResult::Failed;
  }

  return RebootResult::Scheduled;
}
