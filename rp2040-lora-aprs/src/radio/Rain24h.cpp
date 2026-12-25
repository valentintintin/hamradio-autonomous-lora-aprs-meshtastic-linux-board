#include "radio/Rain24h.h"

float Rain24h::update(float counter_mm, uint32_t now_ms) {
  // Première trame, ou station muette 24 h : on ne sait pas quand la pluie est tombée, on repart de zéro.
  if (!_started || now_ms - _last_ms >= RAIN_HOURS * RAIN_HOUR_MS) {
    *this = Rain24h();
    _started = true;
    _hour_start_ms = now_ms;
    _last_counter_mm = counter_mm;
  }
  _last_ms = now_ms;

  while (now_ms - _hour_start_ms >= RAIN_HOUR_MS) {
    _hour_start_ms += RAIN_HOUR_MS;
    _current = (_current + 1) % RAIN_HOURS;
    _hours[_current] = 0;
    if (_elapsed < RAIN_HOURS) {
      _elapsed++;
    }
  }

  // Compteur qui recule : station remise à zéro (piles), on repart de sa nouvelle valeur.
  if (counter_mm > _last_counter_mm) {
    _hours[_current] += counter_mm - _last_counter_mm;
  }
  _last_counter_mm = counter_mm;

  if (_elapsed < RAIN_HOURS) {
    return -1;
  }
  float total = 0;
  for (float mm : _hours) {
    total += mm;
  }
  return total;
}
