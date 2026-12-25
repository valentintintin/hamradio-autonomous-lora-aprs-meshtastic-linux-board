#include "cli/CommandHandler.h"
#include "hal/eeprom/TelemetryHistory.h"
#include <cstring>

extern TelemetryHistory telemetry_history;
extern EventLogHistory event_log_history;

// `history` et `eventlog` : mêmes arguments, seul l'anneau EEPROM change. `name` : nom affiché dans les réponses.
template <typename History>
static void runHistoryCommand(History& history, const char* name, const char* args, Print& out, bool isLocal) {
  if (!history.isInitialized()) {
    out.printf("%s indisponible\n", name);
    return;
  }

  if (strcmp(args, "clear") == 0) {
    out.printf(history.clear() ? "%s effacé\n" : "%s : échec de l'effacement\n", name);
    return;
  }

  // Dump binaire brut : casserait le tampon texte APRS/mesh, réservé au port série local.
  if (strcmp(args, "dump") == 0 || strncmp(args, "dump ", 5) == 0) {
    if (!isLocal) {
      out.println("Série uniquement");
      return;
    }
    uint16_t n = 0;
    const char* nArg = (args[4] == ' ') ? args + 5 : "";
    if (nArg[0] >= '0' && nArg[0] <= '9') {
      n = strtol(nArg, nullptr, 10);
    }
    history.dumpBinary(out, n);
    return;
  }

  uint16_t n = 1;
  if (args[0] >= '0' && args[0] <= '9') {
    n = strtol(args, nullptr, 10);
  }

  // Tampon de réponse distant minuscule (~100-160 octets) : seul le dernier tient.
  if (!isLocal) {
    if (n != 1) {
      out.println("Distant: dernier seul");
      return;
    }
    history.dump(out, 1, false);
    return;
  }

  history.dump(out, n);
}

void CommandHandler::cmdHistory(const char* args, Print& out, bool isLocal) {
  runHistoryCommand(telemetry_history, "Historique", args, out, isLocal);
}

void CommandHandler::cmdEventLog(const char* args, Print& out, bool isLocal) {
  runHistoryCommand(event_log_history, "Eventlog", args, out, isLocal);
}
