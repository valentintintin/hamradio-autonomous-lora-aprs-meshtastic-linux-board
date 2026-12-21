#pragma once

#include <stdint.h>

// Une émission FM et une écriture flash ne se recouvrent jamais : pendant l'émission le cœur 1 tourne avec les
// interruptions masquées (il ne peut plus être « idlé » par IdleCore1), et une écriture flash exige que l'autre
// cœur soit idlé (rp2040.idleOtherCore(), appelée par LittleFS et AbSlot). Sans cette garde, l'écrivain
// tournerait indéfiniment en attendant le cœur 1.
//
// Un seul mot d'état, pris par comparaison-échange des deux côtés : -1 = émission FM, n >= 0 = n sections
// d'écriture flash en cours (elles s'imbriquent : l'OTA en réserve une pour toute sa durée).

// Plafond d'une émission FM (de begin() à la sortie de la boucle). C'est le temps maximal qu'un écrivain flash
// attend : il doit rester sous le plus court seuil logiciel d'une tâche écrivante (CLI : 20 s, cf. task_watchdog.cpp)
// et sous les 8 s du watchdog matériel (la tâche watchdog, elle, ne bloque jamais : elle essaie sans attendre).
#define FM_MAX_EMISSION_MS 6000
static_assert(FM_MAX_EMISSION_MS < 8000, "un écrivain flash bloqué ne doit pas menacer le watchdog matériel de 8 s");

// Attente de begin() devant une écriture flash en cours (quelques ms à quelques centaines de ms).
#define FM_BEGIN_WAIT_MS 1000

class FmFlashGuard {
public:
  // Émission FM : refusée si une écriture flash est en cours ou réservée.
  bool tryEnterFm() {
    int32_t expected = 0;
    return __atomic_compare_exchange_n(&_state, &expected, -1, false, __ATOMIC_ACQ_REL, __ATOMIC_RELAXED);
  }
  void leaveFm() {
    int32_t expected = -1;  // sans effet si l'état n'est pas « FM » : un relâchement en trop ne casse rien
    __atomic_compare_exchange_n(&_state, &expected, 0, false, __ATOMIC_ACQ_REL, __ATOMIC_RELAXED);
  }

  // Écriture flash : refusée pendant une émission FM (l'appelant attend puis réessaie, ou renonce).
  bool tryEnterFlash() {
    int32_t s = __atomic_load_n(&_state, __ATOMIC_RELAXED);
    while (s >= 0) {
      if (__atomic_compare_exchange_n(&_state, &s, s + 1, false, __ATOMIC_ACQ_REL, __ATOMIC_RELAXED)) {
        return true;
      }
    }
    return false;
  }
  void leaveFlash() {
    int32_t s = __atomic_load_n(&_state, __ATOMIC_RELAXED);
    while (s > 0) {
      if (__atomic_compare_exchange_n(&_state, &s, s - 1, false, __ATOMIC_ACQ_REL, __ATOMIC_RELAXED)) {
        return;
      }
    }
  }

  bool fmActive() const { return __atomic_load_n(&_state, __ATOMIC_ACQUIRE) < 0; }
  bool flashBusy() const { return __atomic_load_n(&_state, __ATOMIC_ACQUIRE) > 0; }

private:
  int32_t _state = 0;
};

extern FmFlashGuard fm_flash_guard;  // définie dans variant/FmEngine.cpp (cible réelle seulement)
