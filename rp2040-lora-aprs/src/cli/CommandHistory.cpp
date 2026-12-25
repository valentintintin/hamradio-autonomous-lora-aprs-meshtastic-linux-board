#include "cli/CommandHandler.h"
#include "hal/eeprom/TelemetryHistory.h"
#include <cstring>

extern TelemetryHistory telemetry_history;
extern EventLogHistory event_log_history;

void CommandHandler::cmdHistory(const char* args, Print& out, bool isLocal) {
  if (!telemetry_history.isInitialized()) {
    out.println("Historique indisponible");
    return;
  }

  if (strcmp(args, "clear") == 0) {
    telemetry_history.clear();
    out.println("Historique effacé");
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
    telemetry_history.dumpBinary(out, n);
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
    telemetry_history.dump(out, 1, false);
    return;
  }

  telemetry_history.dump(out, n);
}

void CommandHandler::cmdEventLog(const char* args, Print& out, bool isLocal) {
  if (!event_log_history.isInitialized()) {
    out.println("Eventlog indisponible");
    return;
  }

  if (strcmp(args, "clear") == 0) {
    event_log_history.clear();
    out.println("Eventlog effacé");
    return;
  }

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
    event_log_history.dumpBinary(out, n);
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
    event_log_history.dump(out, 1, false);
    return;
  }

  event_log_history.dump(out, n);
}
