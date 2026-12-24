#include "core/RadioActivityNotify.h"
#include "tasks/task_heartbeat.h"

TaskHandle_t g_aprs_task_handle = nullptr;
TaskHandle_t g_mesh_task_handle = nullptr;

bool waitRadio433Irq(volatile bool& fired, uint32_t timeout_ms) {
  const unsigned long start = millis();
  while (!fired) {
    heartbeat(HB_APRS);
    const uint32_t elapsed = millis() - start;
    if (elapsed >= timeout_ms) {
      return false;
    }
    const uint32_t left = timeout_ms - elapsed;
    ulTaskNotifyTake(pdTRUE, pdMS_TO_TICKS(left < 5000 ? left : 5000));
  }
  return true;
}
