#include "tasks/tasks.h"
#include "target.h"
#include "core/Log.h"
#include "core/RadioActivityNotify.h"
#include "core/RadioHealth.h"
#include "mesh/MeshcoreRepeater.h"
#include "tasks/task_heartbeat.h"
#include <semphr.h>
#include <string.h>

extern MeshcoreRepeater the_mesh;

#define TAG "MESH-TSK"

// MeshCore programme des envois et traitements différés (retransmission,
// file RX retardée calcRxDelay, nouvel essai CAD, échantillonnage du noise
// floor) que rien ne réveille : le plafond doit rester court. Une interruption
// radio réveille la tâche immédiatement.
#define MESH_TASK_MAX_WAIT_MS 20

#define MESH_CMD_MAX 160
#define MESH_CMD_TIMEOUT_MS 5000

static char s_cmd[MESH_CMD_MAX];
static char s_reply[MESH_CMD_MAX];
static volatile bool s_cmd_pending = false;
static SemaphoreHandle_t s_cmd_done = nullptr;

MeshCmdResult meshRunCommand(const char* cmd, char* reply, size_t reply_size) {
  if (g_mesh_task_handle == nullptr) {
    return MESH_CMD_INACTIVE;
  }
  if (s_cmd_done == nullptr) {
    s_cmd_done = xSemaphoreCreateBinary();  // un seul appelant (tâche CLI) : pas de course
  }
  // Commande précédente abandonnée mais pas encore finie : on ne réutilise pas les tampons.
  if (s_cmd_pending) {
    return MESH_CMD_BUSY;
  }
  xSemaphoreTake(s_cmd_done, 0);  // purge un "terminé" périmé
  strlcpy(s_cmd, cmd, sizeof(s_cmd));
  __sync_synchronize();
  s_cmd_pending = true;
  xTaskNotifyGive(g_mesh_task_handle);
  if (xSemaphoreTake(s_cmd_done, pdMS_TO_TICKS(MESH_CMD_TIMEOUT_MS)) != pdTRUE) {
    return MESH_CMD_BUSY;
  }
  strlcpy(reply, s_reply, reply_size);
  return MESH_CMD_OK;
}

// Puce réinitialisée avec les defines de compilation : on remet les réglages MeshCore (prefs).
static bool meshRadioReinit() {
  if (!mesh_radio_reinit()) {
    return false;
  }
  the_mesh.applyRadioPrefs();
  return true;
}

void taskMeshLoop(void* params) {
  (void)params;
  LOG_D(TAG, "Task démarrée");
  g_mesh_task_handle = xTaskGetCurrentTaskHandle();
  unsigned long next_health_check = millis() + RADIO_HEALTH_PERIOD_MS;

  for (;;) {
    heartbeat(HB_MESH);

    if (s_cmd_pending && s_cmd_done) {
      s_reply[0] = '\0';
      the_mesh.handleCommand(0, s_cmd, s_reply);
      xSemaphoreGive(s_cmd_done);
      s_cmd_pending = false;  // après le give : le CLI ne relit s_reply qu'une fois le sémaphore obtenu
    }

    the_mesh.requestChannelReloadApply();
    the_mesh.loop();

    // Même tâche que MeshCore : pas de course avec ses accès radio. Le contrôle lui-même
    // ignore la radio hors RX (émission, CAD...).
    if ((long)(millis() - next_health_check) >= 0) {
      next_health_check = millis() + RADIO_HEALTH_PERIOD_MS;
      mesh_radio_health_check(meshRadioReinit);
    }

    // Le tick peut être manqué vu qu'on dort entre deux appels — sans gravité,
    // on a une vraie RTC en secours.
    rtc_clock.tick();
    sensors.loop();

    ulTaskNotifyTake(pdTRUE, pdMS_TO_TICKS(MESH_TASK_MAX_WAIT_MS));
  }
}
