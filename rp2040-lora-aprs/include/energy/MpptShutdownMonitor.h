#pragma once

#include "hal/chargers/MpptChargerHal.h"
#include "hal/eeprom/EventLogHistory.h"
#include "aprs/AprsEngine.h"

extern MpptChargerHal mppt;
extern AprsEngine aprs_engine;
extern EventLogHistory event_log_history;

class MpptShutdownMonitor {
public:
  // À appeler au démarrage de la tâche, pas au constructeur global : pinMode/attachInterrupt doivent
  // s'exécuter après l'init de l'Arduino core.
  void begin();

  void update();

private:
  bool _alert_sent = false;

  static void onShutdownAlert();
};
