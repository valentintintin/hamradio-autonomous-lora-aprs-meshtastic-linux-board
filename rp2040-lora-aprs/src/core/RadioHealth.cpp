#include "core/RadioHealth.h"
#include "core/Log.h"
#include "core/SelfHeal.h"
#include "hal/eeprom/EventLogHistory.h"
#include <Arduino.h>

extern EventLogHistory event_log_history;

#define TAG "RADIO-HEALTH"
#define RADIO_REINIT_MAX_FAILS 3
#define RADIO_EVENT_MIN_GAP_MS (60UL * 60UL * 1000UL)  // 1 événement EEPROM / type / radio / heure

enum { KIND_REARMED = 0, KIND_REINIT = 1 };

static uint8_t s_fails[3];
static unsigned long s_last_event_ms[3][2];
static bool s_event_done[3][2];

RadioChipState radioChipState(uint8_t status) {
  if (status == 0x00 || status == 0xFF) {
    return RadioChipState::Dead;
  }
  return (status & 0x70) == 0x50 ? RadioChipState::Rx : RadioChipState::NotRx;
}

// Une radio qui flappe ne doit pas user l'EEPROM.
static void logEvent(RadioId id, int kind, uint16_t code) {
  if (s_event_done[id][kind] && millis() - s_last_event_ms[id][kind] < RADIO_EVENT_MIN_GAP_MS) {
    return;
  }
  s_event_done[id][kind] = true;
  s_last_event_ms[id][kind] = millis();
  event_log_history.log(code, (int32_t)id);
}

void radioHealthOk(RadioId id) {
  s_fails[id] = 0;
}

void radioHealthRearmed(RadioId id) {
  LOG_W(TAG, "Radio %ld hors RX : remise en réception", (long)id);
  logEvent(id, KIND_REARMED, EVENT_RADIO_RX_RESTARTED);
}

void radioHealthReinit(RadioId id, bool ok) {
  selfHealProblem();
  if (ok) {
    s_fails[id] = 0;
    LOG_W(TAG, "Radio %ld muette : réinitialisée", (long)id);
  } else {
    LOG_E(TAG, "Radio %ld muette : réinitialisation en échec (%u/%d)", (long)id, s_fails[id] + 1, RADIO_REINIT_MAX_FAILS);
  }
  logEvent(id, KIND_REINIT, EVENT_RADIO_REINIT);

  if (!ok && ++s_fails[id] >= RADIO_REINIT_MAX_FAILS) {
    LOG_E(TAG, "Radio %ld irrécupérable : reboot", (long)id);
    // Journalisé seulement si le reboot part : en mode dégradé, un événement par minute écraserait le journal.
    if (selfHealReboot()) {
      event_log_history.log(EVENT_RADIO_DEAD_REBOOT, (int32_t)id);
    }
  }
}
