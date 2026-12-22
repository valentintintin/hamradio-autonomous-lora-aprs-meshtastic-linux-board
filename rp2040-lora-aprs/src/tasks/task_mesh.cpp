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

// Période de recopie des compteurs MeshCore pour la commande `json`.
#define MESH_STATS_PERIOD_MS 1000

#define MESH_CMD_MAX 160
#define MESH_CMD_TIMEOUT_MS 5000

static char s_cmd[MESH_CMD_MAX];
static char s_reply[MESH_CMD_MAX];
static volatile bool s_cmd_pending = false;
// Numéro de la commande demandée / terminée : un « terminé » d'une commande abandonnée
// (délai dépassé) ne doit jamais être pris pour la réponse de la suivante.
static volatile uint32_t s_seq_req = 0;
static volatile uint32_t s_seq_done = 0;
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
  const uint32_t seq = s_seq_req + 1;
  s_seq_req = seq;
  __sync_synchronize();
  s_cmd_pending = true;
  xTaskNotifyGive(g_mesh_task_handle);
  const unsigned long start = millis();
  for (;;) {
    const unsigned long elapsed = millis() - start;
    if (elapsed >= MESH_CMD_TIMEOUT_MS ||
        xSemaphoreTake(s_cmd_done, pdMS_TO_TICKS(MESH_CMD_TIMEOUT_MS - elapsed)) != pdTRUE) {
      return MESH_CMD_BUSY;
    }
    if (s_seq_done == seq) {
      break;  // sinon : « terminé » périmé d'une commande abandonnée, on attend le nôtre
    }
  }
  __sync_synchronize();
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
  unsigned long next_stats = millis();

  for (;;) {
    heartbeat(HB_MESH);

    if (s_cmd_pending && s_cmd_done) {
      const uint32_t seq = s_seq_req;
      s_reply[0] = '\0';
      the_mesh.handleCommand(0, s_cmd, s_reply);
      s_seq_done = seq;
      __sync_synchronize();
      // Avant le give : l'appelant réveillé peut enchaîner une commande sans « busy » parasite.
      s_cmd_pending = false;
      xSemaphoreGive(s_cmd_done);
    }

    the_mesh.requestChannelReloadApply();
    the_mesh.loop();

    if ((long)(millis() - next_stats) >= 0) {
      next_stats = millis() + MESH_STATS_PERIOD_MS;
      the_mesh.publishStats();
    }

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
