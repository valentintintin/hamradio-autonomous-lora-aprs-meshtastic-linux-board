#pragma once

#include <stdint.h>

#define RAIN_HOURS    24
#define RAIN_HOUR_MS  3600000UL

// Pluie des dernières 24 h, à l'heure près. La WH65B ne donne qu'un compteur total : on range dans une case par
// heure ce qui est tombé entre deux trames. En RAM seulement : inconnue pendant 24 h après un reboot.
// Tâche aprs seulement.
class Rain24h {
public:
  // Renvoie la pluie des 24 dernières heures (mm), ou -1 si on n'a pas encore 24 h de mesures.
  float update(float counter_mm, uint32_t now_ms);

private:
  float _hours[RAIN_HOURS] = {};
  uint8_t _current = 0;     // case de l'heure en cours
  uint8_t _elapsed = 0;     // heures écoulées depuis la première trame, plafonné à RAIN_HOURS
  uint32_t _hour_start_ms = 0;
  uint32_t _last_ms = 0;
  float _last_counter_mm = 0;
  bool _started = false;
};
