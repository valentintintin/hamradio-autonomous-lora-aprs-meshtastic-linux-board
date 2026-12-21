// Point unique par où passent toutes les écritures flash du firmware : arduino-pico les entoure de
// rp2040.idleOtherCore() / resumeOtherCore() (LittleFS : réglages et fichiers MeshCore ; AbSlot : OTA et
// confirmation du slot ; reboot USB 1200 bauds), qui sous FreeRTOS appellent ces deux fonctions. L'édition de liens
// les redirige ici (-Wl,--wrap dans platformio.ini) : l'écrivain attend la fin d'une émission FM, puis la garde
// interdit toute nouvelle émission jusqu'à resume (cf. fm/FmFlashGuard.h).
#include "FmEngine.h"
#include <Arduino.h>

extern "C" {
void __real___freertos_idle_other_core();
void __real___freertos_resume_other_core();

void __wrap___freertos_idle_other_core() {
  const uint32_t t0 = millis();
  bool aborted = false;
  while (!fm_flash_guard.tryEnterFlash()) {  // émission FM en cours : bornée par FM_MAX_EMISSION_MS
    if (!aborted && millis() - t0 > FM_MAX_EMISSION_MS + 2000) {
      fm_engine.abort();  // filet : le moteur ne devrait pas durer plus que son plafond
      aborted = true;
    }
    vTaskDelay(1);
  }
  __real___freertos_idle_other_core();
}

void __wrap___freertos_resume_other_core() {
  __real___freertos_resume_other_core();
  fm_flash_guard.leaveFlash();
}
}
