#include "tasks/tasks.h"
#include "core/Log.h"
#include "mesh/MeshcoreRepeater.h"
#include "cli/CommandHandler.h"
#include "tasks/task_heartbeat.h"
#include <string.h>
#include <stdlib.h>
#include <ctype.h>

#ifdef NATIVE_BUILD
#include "SimCli.h"
#else
#include <AbSlot.h>
#include "core/Reboot.h"
#endif

extern CommandHandler command_handler;

#define TAG "CLI"
#define CLI_LINE_MAX 160

// Appelé pendant les transferts longs (img put/stream, ota) : la tâche reste vivante pour le watchdog.
static void beatCli() { heartbeat(HB_CLI); }

void taskCli(void* params) {
  (void)params;
  LOG_I(TAG, "Prêt. Tapez 'help'.");

  static char line[CLI_LINE_MAX];
  static char reply_buf[CLI_LINE_MAX];
  size_t line_len = 0;

  for (;;) {
    heartbeat(HB_CLI);

    while (Serial.available()) {
      char c = (char)Serial.read();
      if (c == '\r') {
        continue;
      }
      if (c == '\n') {
        // Un script peut enchaîner plusieurs commandes lentes dans le même tour
        // de boucle : un heartbeat par ligne (avant et après) évite le faux reboot.
        heartbeat(HB_CLI);
        line[line_len] = '\0';

        char* cmd = line;
        while (*cmd == ' ') {
          cmd++;
        }

        if (*cmd != '\0') {
          if (strncmp(cmd, "mesh ", 5) == 0) {
            reply_buf[0] = '\0';
            MeshCmdResult r = meshRunCommand(cmd + 5, reply_buf, sizeof(reply_buf));
            if (r == MESH_CMD_INACTIVE) {
              Serial.printf("  -> Radio 868 désactivée (mesh.enabled=false)\n");
            } else if (r == MESH_CMD_BUSY) {
              Serial.printf("  -> Mesh occupé, commande abandonnée\n");
            } else if (reply_buf[0]) {
              Serial.printf("  -> %s\n", reply_buf);
            }
            LOG_D(TAG, "MeshCore: %s", cmd + 5);
#ifndef NATIVE_BUILD
          } else if (strncmp(cmd, "img put ", 8) == 0) {
            imagePut(cmd + 8, Serial, Serial, beatCli);
          } else if (strncmp(cmd, "img stream ", 11) == 0) {
            imageStream(cmd + 11, Serial, Serial, beatCli);
          } else if (strncmp(cmd, "ota ", 4) == 0) {
            // Image installée dans l'autre slot, lancée à l'essai au reboot (retour auto sur l'ancien si elle ne tient pas).
            if (AbSlot::otaCommand(cmd + 4, Serial, beatCli)) {
              requestReboot(false, REBOOT_DELAY_LOCAL_MS);
            }
#else
          } else if (simHandleCommand(cmd, Serial)) {
#endif
          } else if (!command_handler.execute(cmd, Serial)) {
            LOG_W("CLI", "Commande inconnue: %s (tapez 'help')\n", cmd);
          }
        }

        heartbeat(HB_CLI);
        line_len = 0;
      } else if (line_len < sizeof(line) - 1) {
        line[line_len++] = c;
      }
      // au-delà de CLI_LINE_MAX, excédent ignoré jusqu'au prochain '\n'
    }
    vTaskDelay(pdMS_TO_TICKS(20));
  }
}
