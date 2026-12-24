#pragma once

#include <RadioLib.h>
#include <helpers/radiolib/CustomSX1262.h>
#include "core/RadioHealth.h"

// À appeler depuis la tâche qui possède la radio.
// `configured` : la dernière configuration est allée au bout. Sinon la puce peut être en RX avec de mauvais réglages :
// sourde, mais en bonne santé vue d'ici.
// `reinit` : reset matériel + reconfiguration complète + begin() du wrapper.
template <class Driver>
void sx126xHealthCheck(RadioId id, CustomSX1262& hw, Driver& drv, bool configured, bool (*reinit)()) {
  // Seule une émission en cours explique que la puce ne soit pas en RX. Le reste (IDLE après
  // un échec d'émission, init ratée au boot, reset de la puce...) doit être détecté et réparé.
  if (drv.isTxPending()) {
    return;
  }
  RadioChipState st = radioChipState(hw.getStatus());
  if (configured && st == RadioChipState::Rx && drv.isInRecvMode()) {
    radioHealthOk(id);
    return;
  }
  // Pas en RX, ou puce répondant en STDBY après reset (config perdue) : reset + reconfiguration complète.
  radioHealthReinit(id, reinit());
}
