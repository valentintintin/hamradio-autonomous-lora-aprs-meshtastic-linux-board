#include "hal/gpio/GpioHal.h"
#include <Arduino.h>

bool GpioHal::pulse(bool level, uint16_t ms) {
  if (!set(level)) {
    return false;
  }
  delay(ms);
  return set(!level);  // toujours !level, jamais un niveau relu (cf. Tca9555Hal::pulsePin)
}
