#pragma once

#include <math.h>
#include "fm/FmQueue.h"

// File : 512 événements de 8 octets = 4 Ko de RAM, soit ~430 ms d'AFSK (1 événement par bit) d'avance pour
// absorber la préemption du producteur. Le producteur attend de la place : la file n'a pas à contenir une trame.
#define FM_QUEUE_EVENTS 512
typedef FmQueue<FM_QUEUE_EVENTS> FmEventQueue;

#define FM_SAMPLE_UNITS 1000u  // un échantillon = 62,5 µs = 16 kHz (1000 unités de 1/16 µs)
#define FM_RAMP_MS      5      // montée/descente de l'enveloppe : pas de clic en CW
#define FM_DEV_HZ       2500   // déviation crête pour un sinus pleine échelle (NFM 12,5 kHz)

// Pas du synthé SX126x : 32 MHz / 2^25 = 0,9537 Hz.
#define FM_FRF_STEP_HZ  (32000000.0 / 33554432.0)

// Plafond de la fréquence audio : garde le produit n * débit de phase dans 32 bits (cf. rateOf()). Largement
// au-dessus de la voix (tons CW/AFSK/SSTV : 2300 Hz au plus).
#define FM_MAX_AUDIO_HZ 3000u

// Synthétiseur FM sans matériel : à chaque échantillon, lit la file et rend le décalage de SetRfFrequency
// (en pas de synthé) autour de la porteuse. Un NCO sinus à phase continue ; la phase intègre la fréquence sur
// l'échantillon, même si un changement de ton tombe entre deux échantillons (un bit AFSK dure 13,3
// échantillons : sans cela sa durée serait arrondie à 13 ou 14).
// Seul le moteur (un seul cœur) appelle step() ; le producteur ne lit que idle()/underruns().
class FmSynth {
public:
  explicit FmSynth(FmEventQueue& q) : _q(q) {}

  void begin(uint32_t devHz) {
    if (!_lutReady) {
      for (int i = 0; i < 256; i++) {
        _lut[i] = (int16_t)(sinf(i * 6.2831853f / 256.0f) * 32767.0f);
      }
      _lutReady = true;
    }
    _dev = (int32_t)(((uint64_t)devHz << 25) / 32000000u);
    _hz = 0;
    _rate = 0;
    _rem = 0;
    _phase = 0;
    _frac = 0;
    _gain = 0;
    _primed = _starved = _draining = false;
    _underruns = 0;
  }

  // Fin de flux annoncée : une file vide n'est plus une sous-alimentation.
  void setDraining(bool d) { _draining = d; }

  // Tout consommé, enveloppe retombée à 0 : la porteuse peut être coupée.
  // Appelée depuis l'autre cœur : lectures atomiques plutôt que des membres volatile dans la boucle chaude.
  bool idle() const {
    return __atomic_load_n(&_primed, __ATOMIC_RELAXED) && __atomic_load_n(&_rem, __ATOMIC_RELAXED) == 0 &&
           __atomic_load_n(&_gain, __ATOMIC_RELAXED) == 0 && _q.empty();
  }
  uint32_t underruns() const { return _underruns; }

  inline __attribute__((always_inline)) int32_t step() {
    uint32_t left = FM_SAMPLE_UNITS, inc = 0;
    while (left) {
      if (_rem == 0) {
        FmEvent e;
        if (_q.pop(e)) {
          if (e.dur == 0) {
            continue;
          }
          _hz = e.hz > FM_MAX_AUDIO_HZ ? FM_MAX_AUDIO_HZ : e.hz;
          if (_hz) {
            _rate = rateOf(_hz);  // sinon la rampe de descente garde la note
          }
          _rem = e.dur;
          _primed = true;
          _starved = false;
          continue;
        }
        // File vide : on garde la dernière fréquence jusqu'au prochain événement (la ligne de temps ne
        // s'arrête pas), et on compte l'épisode une fois.
        if (_primed && !_draining && !_starved) {
          _starved = true;
          _underruns++;
        }
        _rem = left;
      }
      uint32_t n = left < _rem ? left : _rem;
      inc += n * _rate;  // 32 bits : n <= 1000 et _rate <= 3,2e6 (FM_MAX_AUDIO_HZ)
      _rem -= n;
      left -= n;
    }
    inc += _frac;  // fraction de phase (2 bits) gardée d'un échantillon à l'autre : aucune dérive
    _phase += inc >> 2;
    _frac = inc & 3;

    const int32_t target = _hz ? 32767 : 0;
    const int32_t ramp = (int32_t)(32767u * FM_SAMPLE_UNITS / (FM_RAMP_MS * 1000u * FM_UNITS_PER_US));
    if (_gain < target) {
      _gain = target - _gain < ramp ? target : _gain + ramp;
    } else if (_gain > target) {
      _gain = _gain - target < ramp ? target : _gain - ramp;
    }
    if (!_gain) {
      return 0;
    }
    int32_t d = ((int32_t)_lut[_phase >> 24] * _dev) >> 15;
    return (d * _gain) >> 15;
  }

private:
  // Débit de phase en 1/4 de cycle/2^32 par unité de 1/16 µs : f * 2^32 / 16e6 * 4 = f * 1073,741824, calculé
  // en 32 bits (pas de multiplication 64 bits, que l'on voulait hors de la boucle serrée en RAM).
  static inline __attribute__((always_inline)) uint32_t rateOf(uint32_t f) { return f * 1073u + ((f * 48617u) >> 16); }

  FmEventQueue& _q;
  int16_t _lut[256];
  bool _lutReady = false;
  int32_t _dev = 0;
  uint16_t _hz = 0;
  uint32_t _rem = 0, _phase = 0, _rate = 0, _frac = 0;
  int32_t _gain = 0;
  bool _primed = false, _starved = false;
  volatile bool _draining = false;
  volatile uint32_t _underruns = 0;
};
