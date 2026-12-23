#include "aprs/AprsDispatcher.h"
#include "core/Log.h"
#include "core/LockGuard.h"
#include "core/RadioActivityNotify.h"
#include "config/Settings.h"
#include "core/RadioHealth.h"
#include "target.h"
#include <string.h>

#define TAG "APRS-DSP"

extern Settings settings;

// Comme mesh::Dispatcher (NOISE_FLOOR_CALIB_INTERVAL) : recalibre le noise floor
// et relit les réglages CAD/interférence à chaud.
#define NOISE_FLOOR_CALIB_INTERVAL  2000
// Période de polling quand le seuil d'interférence est actif (coûte de l'énergie).
#define NOISE_FLOOR_SAMPLE_MS       50
// Radio restée hors RX au-delà de ce délai => ERR_EVENT_STARTRX_TIMEOUT.
#define RADIO_NONRX_TIMEOUT_MS      8000

AprsDispatcher::AprsDispatcher(mesh::Radio& radio, mesh::MillisecondClock& ms)
  : _radio(&radio), _ms(&ms), _rx_callback(nullptr),
    _outbound_active(false), _outbound_len(0),
    _cad_busy_start(0), _next_tx_time(0),
    _next_floor_calib_time(0), _next_agc_reset_time(0), _next_health_check_time(0),
    _radio_nonrx_start(0), _prev_isrecv_mode(true), _err_flags(0),
    _paused(false),
    _total_air_time_tx(0), _total_air_time_rx(0),
    _n_sent(0), _n_recv(0)
{
  memset(_tx_pool, 0, sizeof(_tx_pool));
  _pool_mutex = xSemaphoreCreateMutex();
  _radio_mutex = xSemaphoreCreateRecursiveMutex();
}

void AprsDispatcher::begin() {
  _next_tx_time = _ms->getMillis();
  _n_sent = _n_recv = 0;
  _err_flags = 0;
  _radio_nonrx_start = _ms->getMillis();
  _next_health_check_time = futureMillis(RADIO_HEALTH_PERIOD_MS);

  _radio->begin();
  _prev_isrecv_mode = _radio->isInRecvMode();
}

int AprsDispatcher::getInterferenceThreshold() const {
  return settings.radio.aprs_interference_threshold;
}

bool AprsDispatcher::getCADEnabled() const {
  return settings.radio.aprs_cad_enabled;
}

int AprsDispatcher::getAGCResetInterval() const {
  return (int)settings.radio.aprs_agc_reset_interval_s * 1000;
}

// completed=false (timeout) : le TX n'est ni compté ni chronométré.
void AprsDispatcher::endSend(bool completed) {
  if (completed) {
    _total_air_time_tx += _ms->getMillis() - _outbound_start;
    _next_tx_time = _ms->getMillis();
    _n_sent++;
  }
  _radio->onSendFinished();
  _outbound_active = false;
}

bool AprsDispatcher::pause(TickType_t wait) {
  if (xSemaphoreTakeRecursive(_radio_mutex, wait) != pdTRUE) {
    return false;
  }
  _paused = true;
  LOG_D(TAG, "Pause demandée");

  unsigned long timeout = _ms->getMillis() + 10000;
  while (_outbound_active && (long)(_ms->getMillis() - timeout) < 0) {
    _radio->loop();
    if (_radio->isSendComplete()) {
      endSend(true);
    }
    delay(1);
  }
  if (_outbound_active) {
    LOG_W(TAG, "Timeout attente fin TX, forcé");
    endSend(false);
  }
  return true;
}

void AprsDispatcher::resume() {
  _radio->begin();
  _prev_isrecv_mode = _radio->isInRecvMode();
  _radio_nonrx_start = _ms->getMillis();
  _next_floor_calib_time = 0;  // réapplique CAD/seuil tout de suite (begin() remet le CAD à off)
  _next_health_check_time = futureMillis(2000);  // loop() remet d'abord en RX : sinon « radio muette » après chaque pause
  _paused = false;
  LOG_D(TAG, "Reprise");
  xSemaphoreGiveRecursive(_radio_mutex);
  // Réveille la tâche, qui dormait sans limite pendant la pause (handle nul = assert fatal).
  if (g_aprs_task_handle) {
    xTaskNotifyGive(g_aprs_task_handle);
  }
}

// Ne jamais bloquer dans loop() : une pause longue ferait dépasser le heartbeat watchdog.
struct RadioTryLock {
  SemaphoreHandle_t sem;
  bool ok;
  explicit RadioTryLock(SemaphoreHandle_t s) : sem(s), ok(xSemaphoreTakeRecursive(s, 0) == pdTRUE) {}
  ~RadioTryLock() { if (ok) xSemaphoreGiveRecursive(sem); }
};

void AprsDispatcher::loop() {
  RadioTryLock radio_lock(_radio_mutex);
  if (!radio_lock.ok || _paused) {
    return;
  }

  if (millisHasNowPassed(_next_floor_calib_time)) {
    _radio->triggerNoiseFloorCalibrate(getInterferenceThreshold());
    _radio->setCADEnabled(getCADEnabled());
    _next_floor_calib_time = futureMillis(NOISE_FLOOR_CALIB_INTERVAL);
  }
  _radio->loop();

  if (millisHasNowPassed(_next_health_check_time)) {
    _next_health_check_time = futureMillis(RADIO_HEALTH_PERIOD_MS);
    aprs_radio_health_check();
  }

  // radio "bloquée" hors RX
  bool is_recv = _radio->isInRecvMode();
  if (is_recv != _prev_isrecv_mode) {
    _prev_isrecv_mode = is_recv;
    if (!is_recv) {
      _radio_nonrx_start = _ms->getMillis();
    }
  }
  if (!is_recv && _ms->getMillis() - _radio_nonrx_start > RADIO_NONRX_TIMEOUT_MS) {
    if (!(_err_flags & ERR_EVENT_STARTRX_TIMEOUT)) {
      LOG_W(TAG, "Radio hors RX depuis plus de %d ms", RADIO_NONRX_TIMEOUT_MS);
    }
    _err_flags |= ERR_EVENT_STARTRX_TIMEOUT;
  }

  if (_outbound_active) {
    if (_radio->isSendComplete()) {
      endSend(true);
    } else if (millisHasNowPassed(_outbound_expiry)) {
      LOG_W(TAG, "TX timeout, abandon");
      endSend(false);
    } else {
      return;
    }
    // retour en réception
    _next_agc_reset_time = futureMillis(getAGCResetInterval());
  }

  if (getAGCResetInterval() > 0 && millisHasNowPassed(_next_agc_reset_time)) {
    _radio->resetAGC();
    _next_agc_reset_time = futureMillis(getAGCResetInterval());
  }

  checkRecv();
  checkSend();
}

void AprsDispatcher::checkRecv() {
  uint8_t raw[APRS_MAX_PACKET_SIZE];
  int len = _radio->recvRaw(raw, APRS_MAX_PACKET_SIZE);

  if (len > 0 && _rx_callback) {
    _n_recv++;
    float rssi = _radio->getLastRSSI();
    float snr = _radio->getLastSNR();
    uint32_t airtime = _radio->getEstAirtimeFor(len);
    _total_air_time_rx += airtime;

    _rx_callback->onAprsPacketReceived(raw, len, rssi, snr);
  }
}

void AprsDispatcher::checkSend() {
  if (getOutboundCount(_ms->getMillis()) == 0) {
    return;
  }

  if (!millisHasNowPassed(_next_tx_time)) {
    return;
  }

  if (_radio->isReceiving()) {
    if (_cad_busy_start == 0) {
      _cad_busy_start = _ms->getMillis();
    }
    if (_ms->getMillis() - _cad_busy_start > getCADFailMaxDuration()) {
      // channel busy trop longtemps (radio peut-être dans un mauvais état) : on force l'envoi
      _err_flags |= ERR_EVENT_CAD_TIMEOUT;
    } else {
      _next_tx_time = futureMillis(getCADFailRetryDelay());
      return;
    }
  }
  _cad_busy_start = 0;

  AprsQueuedPacket* pkt = getNextOutbound(_ms->getMillis());
  if (!pkt) {
    return;
  }

  memcpy(_outbound_data, pkt->data, pkt->len);
  _outbound_len = pkt->len;
  pkt->used = false;

  uint32_t max_airtime = _radio->getEstAirtimeFor(_outbound_len) * 3 / 2; // 1.5 pour calcul float
  _outbound_start = _ms->getMillis();

  bool success = _radio->startSendRaw(_outbound_data, _outbound_len);
  if (!success) {
    LOG_E(TAG, "startSendRaw FAIL %d bytes", _outbound_len);
    _outbound_active = false;
    return;
  }

  _outbound_active = true;
  _outbound_expiry = futureMillis(max_airtime);
}

bool AprsDispatcher::send(const uint8_t* data, uint8_t len, AprsPriority priority, uint32_t delay_ms) {
  if (len == 0 || len > APRS_MAX_PACKET_SIZE) {
    return false;
  }

  LockGuard lock(_pool_mutex);

  AprsQueuedPacket* slot = allocSlot();
  if (!slot) {
    LOG_W(TAG, "Queue TX pleine, paquet perdu (%d bytes)", len);
    return false;
  }

  memcpy(slot->data, data, len);
  slot->len = len;
  slot->priority = priority;
  slot->send_after = futureMillis(delay_ms);
  slot->used = true;

  // Sur RP2040, xTaskNotifyGive avec handle nul déclenche un configASSERT
  // fatal (contrairement au shim natif, qui ignore silencieusement) : send()
  // peut être appelé avant que taskAprsLoop() ait renseigné ce handle.
  if (g_aprs_task_handle) {
    xTaskNotifyGive(g_aprs_task_handle);
  }

  return true;
}

AprsQueuedPacket* AprsDispatcher::allocSlot() {
  for (int i = 0; i < APRS_TX_QUEUE_SIZE; i++) {
    if (!_tx_pool[i].used) {
      return &_tx_pool[i];
    }
  }
  return nullptr;
}

AprsQueuedPacket* AprsDispatcher::getNextOutbound(unsigned long now) {
  AprsQueuedPacket* best = nullptr;

  for (int i = 0; i < APRS_TX_QUEUE_SIZE; i++) {
    if (!_tx_pool[i].used) {
      continue;
    }
    if (!millisHasNowPassed(_tx_pool[i].send_after)) {
      continue;
    }

    if (!best || _tx_pool[i].priority < best->priority) {
      best = &_tx_pool[i];
    }
  }
  return best;
}

int AprsDispatcher::getOutboundCount(unsigned long now) const {
  int count = 0;
  for (int i = 0; i < APRS_TX_QUEUE_SIZE; i++) {
    if (_tx_pool[i].used && millisHasNowPassed(_tx_pool[i].send_after)) {
      count++;
    }
  }
  return count;
}

bool AprsDispatcher::millisHasNowPassed(unsigned long timestamp) const {
  return (long)(_ms->getMillis() - timestamp) > 0;
}

unsigned long AprsDispatcher::futureMillis(int millis_from_now) const {
  return _ms->getMillis() + millis_from_now;
}

// Contrairement à mesh::Dispatcher (qui tourne en polling), la tâche dort entre
// deux événements : on ne la réveille pour le travail périodique que s'il est activé.
uint32_t AprsDispatcher::msUntilNextAction(unsigned long now) const {
  // Pause : loop() sort tout de suite, inutile de tourner à vide (resume() réveille la tâche).
  if (_paused) {
    return 0xFFFFFFFFu;
  }
  uint32_t wait = msUntilNextTxAction(now);

  long health = (long)(_next_health_check_time - now);
  uint32_t health_wait = health > 0 ? (uint32_t)health : 0;
  if (health_wait < wait) wait = health_wait;

  if (getAGCResetInterval() > 0) {
    long remaining = (long)(_next_agc_reset_time - now);
    uint32_t agc = remaining > 0 ? (uint32_t)remaining : 0;
    if (agc < wait) wait = agc;
  }
  // Seuil d'interférence : le noise floor s'échantillonne à chaque loop(), il faut un polling rapide.
  if (getInterferenceThreshold() != 0 && wait > NOISE_FLOOR_SAMPLE_MS) {
    wait = NOISE_FLOOR_SAMPLE_MS;
  }
  return wait;
}

uint32_t AprsDispatcher::msUntilNextTxAction(unsigned long now) const {
  if (_outbound_active) {
    long remaining = (long)(_outbound_expiry - now);
    return remaining > 0 ? (uint32_t)remaining : 0;
  }

  bool any = false;
  unsigned long earliest = 0;
  for (int i = 0; i < APRS_TX_QUEUE_SIZE; i++) {
    if (_tx_pool[i].used && (!any || (long)(_tx_pool[i].send_after - earliest) < 0)) {
      earliest = _tx_pool[i].send_after;
      any = true;
    }
  }

  if (!any) {
    return 0xFFFFFFFFu;
  }

  if ((long)(_next_tx_time - earliest) > 0) {
    earliest = _next_tx_time;
  }

  long remaining = (long)(earliest - now);
  return remaining > 0 ? (uint32_t)remaining : 0;
}
