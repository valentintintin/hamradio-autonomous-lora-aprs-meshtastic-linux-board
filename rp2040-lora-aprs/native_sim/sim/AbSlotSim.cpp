// Bootloader double slot simulé : un seul slot, toujours confirmé, pas d'OTA (pas de flash à réécrire).
#include <AbSlot.h>

namespace AbSlot {

int current() { return 0; }

const char* stateName(int slot) { return slot == 0 ? "OK" : "VIDE"; }

void printStatus(Print& out) { out.println("slot 0 OK ; autre slot : VIDE (simulateur)"); }

bool confirm() { return true; }

bool otaCommand(const char*, Stream& io, void (*)()) {
  io.println("ERREUR: OTA non simulé");
  return false;
}

}  // namespace AbSlot
