#pragma once

#include <RadioLib.h>
#include <helpers/radiolib/CustomSX1262.h>
#include "core/RadioHealth.h"

// À appeler depuis la tâche qui possède la radio (sous son verrou si elle en a un).
// `reinit` : reset matériel + reconfiguration complète + begin() du wrapper.
template <class Driver>
void sx126xHealthCheck(RadioId id, CustomSX1262& hw, Driver& drv, bool (*reinit)()) {
  // Hors RX (émission, CAD, pause, resetAGC...) : la radio n'est pas censée écouter.
  if (!drv.isInRecvMode()) {
    return;
  }
  RadioChipState st = radioChipState(hw.getStatus());
  if (st == RadioChipState::Rx) {
    radioHealthOk(id);
    return;
  }
  // L'état logiciel du wrapper reste RX : seule la puce est à remettre en réception.
  if (st == RadioChipState::NotRx && hw.startReceive() == RADIOLIB_ERR_NONE) {
    radioHealthRearmed(id);
    return;
  }
  radioHealthReinit(id, reinit());
}
