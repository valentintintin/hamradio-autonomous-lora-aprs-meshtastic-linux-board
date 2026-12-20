#pragma once

#include <RadioLib.h>
#include <helpers/radiolib/CustomSX1262.h>
#include "core/RadioHealth.h"

// À appeler depuis la tâche qui possède la radio (sous son verrou si elle en a un).
// `reinit` : reset matériel + reconfiguration complète + begin() du wrapper.
template <class Driver>
void sx126xHealthCheck(RadioId id, CustomSX1262& hw, Driver& drv, bool (*reinit)()) {
  // Seule une émission en cours explique que la puce ne soit pas en RX. Le reste (IDLE après
  // un échec d'émission, init ratée au boot, reset de la puce...) doit être détecté et réparé.
  if (drv.isTxPending()) {
    return;
  }
  RadioChipState st = radioChipState(hw.getStatus());
  if (st == RadioChipState::Rx && drv.isInRecvMode()) {
    radioHealthOk(id);
    return;
  }
  // Pas en RX, ou puce répondant en STDBY après reset (config perdue) : reset + reconfiguration complète.
  radioHealthReinit(id, reinit());
}
