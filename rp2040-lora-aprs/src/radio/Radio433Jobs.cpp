#include "radio/Radio433Jobs.h"
#include "core/RadioActivityNotify.h"

// Travail demandé par une commande, exécuté par la tâche aprs (imageUpdate). Accès par __atomic_* : écrit en dernier
// par le demandeur, après job_start_ms. Remis à JOB_NONE à la fin.
static uint8_t job = JOB_NONE;
static uint32_t job_start_ms = 0;  // pas avant cette date

uint8_t currentJob() { return __atomic_load_n(&job, __ATOMIC_ACQUIRE); }
bool isReceiveJob(uint8_t j) { return j == JOB_RX_FSK || j == JOB_RX_LORA; }

// Appelée après takeBusy() : un seul demandeur à la fois.
void requestJob(ImageJob j, uint32_t delayMs) {
  job_start_ms = millis() + delayMs;
  __atomic_store_n(&job, j, __ATOMIC_RELEASE);
  xTaskNotifyGive(g_aprs_task_handle);
}

// Une seule opération image à la fois (émission, réception, put).
static volatile bool busy = false;
bool takeBusy() { return !__atomic_exchange_n(&busy, true, __ATOMIC_ACQ_REL); }
void freeBusy() { __atomic_store_n(&busy, false, __ATOMIC_RELEASE); }

void imageUpdate() {
  const uint8_t j = currentJob();
  if (j == JOB_NONE || (long)(millis() - job_start_ms) < 0) {
    return;
  }
  if (isReceiveJob(j)) {
    otaReceiveSession(j == JOB_RX_LORA);
  } else {
    sendRom();
  }
  __atomic_store_n(&job, JOB_NONE, __ATOMIC_RELEASE);
  freeBusy();
}
