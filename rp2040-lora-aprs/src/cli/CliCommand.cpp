#include "cli/CliCommand.h"
#include "cli/CommandHandler.h"
#include "core/Log.h"
#include "tasks/tasks.h"
#include "target.h"
#include <string.h>

extern CommandHandler command_handler;

#define TAG "CLI"
#define MESH_REPLY_MAX 160

bool cliRun(const char* cmd, Print& out) {
  if (strncmp(cmd, "mesh ", 5) == 0) {
    static char reply[MESH_REPLY_MAX];
    reply[0] = '\0';
    MeshCmdResult r = meshRunCommand(cmd + 5, reply, sizeof(reply));
    if (r == MESH_CMD_INACTIVE) {
      out.printf("  -> Radio 868 désactivée (mesh.enabled=false)\n");
    } else if (r == MESH_CMD_BUSY) {
      out.printf("  -> Mesh occupé, commande abandonnée\n");
    } else if (reply[0]) {
      out.printf("  -> %s\n", reply);
    }
    LOG_D(TAG, "MeshCore: %s", cmd + 5);
    return true;
  }
  return targetCommand(cmd, out) || command_handler.execute(cmd, out);
}

void cliRunRemote(const char* cmd, Print& out) {
  while (*cmd == ' ') {
    cmd++;
  }
  if (*cmd == '\0') {
    return;
  }
  // dfu : la carte resterait dans le bootloader jusqu'à une coupure d'alimentation.
  if (strncmp(cmd, "dfu", 3) == 0 || strncmp(cmd, "img rm", 6) == 0) {
    out.println("Commande refusée hors USB");
    return;
  }
  if (!cliRun(cmd, out)) {
    out.printf("Commande inconnue: %s (tapez 'help')\n", cmd);
  }
}
