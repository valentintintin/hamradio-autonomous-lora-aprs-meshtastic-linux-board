#pragma once

#include "hal/chargers/MpptChargerHal.h"
#include "hal/eeprom/EventLogHistory.h"
#include "radio/aprs/AprsEngine.h"

extern MpptChargerHal mppt;
extern AprsEngine aprs_engine;
extern EventLogHistory event_log_history;

class MpptShutdownMonitor {
public:
  void update();

private:
  bool _alert_sent = false;
};
