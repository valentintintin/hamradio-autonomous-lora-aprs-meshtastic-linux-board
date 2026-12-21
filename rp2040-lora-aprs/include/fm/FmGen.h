#pragma once

#include <stdint.h>
#include <stddef.h>
#include "fm/FmQueue.h"

#ifdef NATIVE_BUILD
// RadioLib est exclue du build natif : copie des seuls types de protocols/SSTV/SSTV.h dont le générateur se sert
// (mêmes champs, mêmes codes VIS), pour tester sur PC avec les mêmes tables qu'en production.
#define RADIOLIB_SSTV_SCOTTIE_1 60
#define RADIOLIB_SSTV_SCOTTIE_2 56
#define RADIOLIB_SSTV_SCOTTIE_DX 76
#define RADIOLIB_SSTV_ROBOT_36 8
#define RADIOLIB_SSTV_ROBOT_72 12
struct tone_t {
  enum { GENERIC = 0, SCAN_GREEN_Y, SCAN_BLUE_CB, SCAN_RED_CR } type;
  uint32_t len;
  uint16_t freq;
};
struct SSTVMode_t {
  uint8_t visCode;
  uint16_t width, height, scanPixelLen;
  uint8_t numTones;
  tone_t tones[9];
};
#else
#include <RadioLib.h>
#endif

// Destination des événements. Les générateurs ci-dessous sont du code pur : la cible réelle est la file du
// moteur (put() y attend de la place), les tests y mettent un vecteur.
class FmSink {
public:
  virtual void put(uint16_t hz, uint32_t dur) = 0;  // dur en unités de 1/16 µs
};

inline uint32_t fmUs(uint32_t us) { return us * FM_UNITS_PER_US; }

// Morse en MCW : note `toneHz` sur porteuse. Point = 1200/wpm ms ; se termine par l'espace de mot (7 points au total).
void fmMorse(FmSink& out, const char* text, uint8_t wpm, uint16_t toneHz = 800);

// En-tête SSTV (leader, break, VIS + parité) puis une ligne image (RGB888, 3 octets/pixel, `y` = numéro de ligne,
// nécessaire à Robot36 et à la synchro de départ Scottie). Mêmes tons que SSTVClient de RadioLib, mais avec des
// durées exactes : RadioLib mesure chaque ton depuis son entrée et allonge les lignes (Robot36 +12,7 %).
void fmSstvHeader(FmSink& out, const SSTVMode_t& mode);
void fmSstvLine(FmSink& out, const SSTVMode_t& mode, uint16_t y, const uint8_t* rgb);
