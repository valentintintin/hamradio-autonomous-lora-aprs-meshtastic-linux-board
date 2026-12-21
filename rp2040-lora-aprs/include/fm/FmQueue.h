#pragma once

#include <stdint.h>

// Moteur FM : le SX1262 module la porteuse en réécrivant SetRfFrequency à 16 kHz ; un récepteur NFM entend
// l'audio. Les producteurs (CW, AFSK) posent des événements (fréquence audio, durée) dans une file,
// le moteur (cœur 1) les consomme à cadence fixe.

// Unité de durée : 1/16 µs. Le bit AFSK (833,33 µs) y tombe sans dérive cumulée ;
// 32 bits couvrent 268 s (le plus long événement, un espace de mot Morse, dure moins d'une seconde).
#define FM_UNITS_PER_US 16u

struct FmEvent {
  uint32_t dur;  // unités de 1/16 µs
  uint16_t hz;   // fréquence audio ; 0 = porteuse seule (silence, avec rampe)
};

// File circulaire monoproducteur/monoconsommateur sans verrou : seul le producteur écrit _head, seul le
// consommateur écrit _tail (indices libres, capacité N entière). clear() exige le consommateur arrêté.
template <uint32_t N>
class FmQueue {
  static_assert((N & (N - 1)) == 0, "N doit être une puissance de 2");

public:
  bool push(const FmEvent& e) {
    uint32_t h = _head;
    if (h - __atomic_load_n(&_tail, __ATOMIC_ACQUIRE) >= N) {
      return false;
    }
    _buf[h & (N - 1)] = e;
    __atomic_store_n(&_head, h + 1, __ATOMIC_RELEASE);
    return true;
  }

  inline __attribute__((always_inline)) bool pop(FmEvent& e) {
    uint32_t t = _tail;
    if (__atomic_load_n(&_head, __ATOMIC_ACQUIRE) == t) {
      return false;
    }
    e = _buf[t & (N - 1)];
    __atomic_store_n(&_tail, t + 1, __ATOMIC_RELEASE);
    return true;
  }

  uint32_t size() const { return __atomic_load_n(&_head, __ATOMIC_ACQUIRE) - __atomic_load_n(&_tail, __ATOMIC_ACQUIRE); }
  bool empty() const { return size() == 0; }
  bool full() const { return size() >= N; }
  void clear() { _head = _tail = 0; }
  static constexpr uint32_t capacity() { return N; }

private:
  FmEvent _buf[N];
  uint32_t _head = 0;
  uint32_t _tail = 0;
};
