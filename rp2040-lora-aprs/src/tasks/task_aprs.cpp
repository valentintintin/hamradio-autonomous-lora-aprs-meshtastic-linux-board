#include "tasks/tasks.h"
#include "target.h"
#include "core/Log.h"
#include "core/RadioActivityNotify.h"
#include "radio/aprs/AprsDispatcher.h"
#include "radio/Radio433Jobs.h"
#include "tasks/task_heartbeat.h"

extern AprsDispatcher aprs_dispatcher;

#define TAG "APRS-TSK"

// Une interruption radio ou un envoi réveille la tâche tout de suite ; ce plafond sert aux travaux
// à heure fixe (balises, météo, image), regardés à chaque tour.
#define APRS_TASK_MAX_WAIT_MS 200

// Seule tâche à toucher la radio 433 : aucun verrou sur son mode, chaque travail se fait à son tour.
void taskAprsLoop(void* params) {
  (void)params;
  LOG_D(TAG, "Task démarrée");
  g_aprs_task_handle = xTaskGetCurrentTaskHandle();

  for (;;) {
    heartbeat(HB_APRS);
    aprs_dispatcher.loop();
    beaconUpdate();

    if (!aprs_dispatcher.isSending()) {  // jamais au milieu d'une émission
      if (aprs_dispatcher.takeReconfigRequest()) {
        radio_433_hw.switchToLora();
        aprs_dispatcher.restartRadio();
      }
      weatherUpdate();
      imageUpdate();
    }

    uint32_t wait_ms = aprs_dispatcher.msUntilNextAction(millis());
    if (wait_ms > APRS_TASK_MAX_WAIT_MS) {
      wait_ms = APRS_TASK_MAX_WAIT_MS;
    }
    ulTaskNotifyTake(pdTRUE, pdMS_TO_TICKS(wait_ms));
  }
}
