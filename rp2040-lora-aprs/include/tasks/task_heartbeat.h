#pragma once

#include <Arduino.h>
#include <FreeRTOS.h>
#include <task.h>

// task_watchdog.cpp ne nourrit le chien que si toutes les tâches sont à
// jour : le blocage d'une seule déclenche un reboot correcteur, même si la
// tâche watchdog elle-même tourne encore normalement.

enum HeartbeatTask {
  HB_MESH = 0,
  HB_APRS,
  HB_BEACON,
  HB_SENSORS,
  HB_ENERGY,
  HB_WEATHER,
  HB_CLI,
  HB_IMAGE,
  HB_COUNT
};

extern volatile unsigned long g_heartbeat_ms[HB_COUNT];

inline void heartbeat(HeartbeatTask task) {
  g_heartbeat_ms[task] = millis();
}

// Attente d'intervalle par tranches de 5 s max avec heartbeat à chaque tranche :
// le seuil du watchdog reste fixe même si l'intervalle change (ou est très long)
// pendant que la tâche dort encore sur l'ancienne valeur.
inline void sleepWithHeartbeat(HeartbeatTask task, uint32_t ms) {
  while (ms > 0) {
    const uint32_t slice = ms < 5000 ? ms : 5000;
    vTaskDelay(pdMS_TO_TICKS(slice));
    heartbeat(task);
    ms -= slice;
  }
}
