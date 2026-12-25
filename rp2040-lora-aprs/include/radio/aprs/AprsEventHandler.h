#pragma once

// Une trame APRS RF n'authentifie pas son callsign source (trivialement
// usurpable). Choix assumé : aucune commande n'exige de mot de passe, toutes
// celles reçues par message sont exécutées (cf. onAprsMessageReceived).

#include "AprsEngine.h"
#include "hal/Telemetry.h"
#include "cli/CommandHandler.h"
#include "config/Settings.h"
#include "hal/relay/Relay.h"

class AprsEventHandler : public AprsEventCallback {
public:
  void onAprsMessageReceived(const char* from, const char* message) override;
  void fillTelemetryData(aprs::Telemetry& telemetryAprs) override;
  void fillWeatherData(aprs::Weather& weather) override;
  void fillStatusText(char* buf, size_t len) override;
};
