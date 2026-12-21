#pragma once

#include <stdint.h>
#include <stddef.h>
#include "fm/FmQueue.h"

// Destination des événements. Les générateurs ci-dessous sont du code pur : la cible réelle est la file du
// moteur (put() y attend de la place), les tests y mettent un vecteur.
class FmSink {
public:
  virtual void put(uint16_t hz, uint32_t dur) = 0;  // dur en unités de 1/16 µs
};

inline uint32_t fmUs(uint32_t us) { return us * FM_UNITS_PER_US; }

// Mesure la durée d'un flux d'événements sans l'émettre (contrôle du plafond avant de passer la porteuse).
struct FmDurationSink : FmSink {
  uint64_t units = 0;
  void put(uint16_t, uint32_t dur) override { units += dur; }
  uint32_t ms() const { return (uint32_t)(units / (1000u * FM_UNITS_PER_US)); }
};

// Morse en MCW : note `toneHz` sur porteuse. Point = 1200/wpm ms ; se termine par l'espace de mot (7 points au total).
void fmMorse(FmSink& out, const char* text, uint8_t wpm, uint16_t toneHz = 800);
