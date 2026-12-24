#pragma once

// Pas de plafond duty cycle : bande amateur, contrairement aux bandes ISM/SRD.
// Seul le CAD (écoute avant transmission) limite l'émission.

#include <Dispatcher.h>
#include <stdint.h>
#include <FreeRTOS.h>
#include <semphr.h>

#define APRS_MAX_PACKET_SIZE    256
#define APRS_TX_QUEUE_SIZE      16
#define APRS_RX_QUEUE_SIZE      8

// Plus petit = plus prioritaire (getNextOutbound() compare les valeurs).
enum class AprsPriority : uint8_t {
  AckMessage = 0,
  Digipeat,
  Beacon,
  Low,
};

struct AprsQueuedPacket {
  uint8_t data[APRS_MAX_PACKET_SIZE];
  uint8_t len;
  AprsPriority priority;
  uint32_t send_after;
  bool     used;
};

class AprsRxCallback {
public:
  virtual void onAprsPacketReceived(const uint8_t* data, uint8_t len, float rssi, float snr) = 0;
};

class AprsDispatcher {
public:
  AprsDispatcher(mesh::Radio& radio, mesh::MillisecondClock& ms);

  void begin();
  void loop();

  bool send(const uint8_t* data, uint8_t len, AprsPriority priority, uint32_t delay_ms = 0);

  void setRxCallback(AprsRxCallback* cb) { _rx_callback = cb; }

  // loop(), isSending(), restartRadio() et takeReconfigRequest() : tâche aprs seulement, seule à toucher la radio 433.
  bool isSending() const { return _outbound_active; }
  // Après un autre usage de la radio (météo, image, réglages), une fois repassée en LoRa.
  void restartRadio();
  // Depuis n'importe quelle tâche : réglages radio.aprs.* changés, appliqués par la tâche aprs hors émission.
  void requestReconfig();
  bool takeReconfigRequest();

  uint32_t getTotalAirTimeTx() const { return _total_air_time_tx; }
  uint32_t getTotalAirTimeRx() const { return _total_air_time_rx; }
  uint32_t getPacketsSent() const { return _n_sent; }
  uint32_t getPacketsReceived() const { return _n_recv; }

  uint32_t msUntilNextAction(unsigned long now) const;

  uint16_t getErrFlags() const { return _err_flags; }
  // Dernier plancher de bruit mesuré (dBm, 0 = pas encore mesuré) : valeur en cache, pas d'accès SPI.
  int getNoiseFloor() const { return _radio->getNoiseFloor(); }
  void resetErrFlags() { _err_flags = 0; }

private:
  mesh::Radio* _radio;
  mesh::MillisecondClock* _ms;
  AprsRxCallback* _rx_callback;

  // Mutex : send() peut être appelé concurremment par plusieurs tâches
  // (beacon, CLI, mesh, RX du dispatcher) ; protège allocSlot()+écriture
  // contre deux producteurs choisissant le même slot libre.
  AprsQueuedPacket _tx_pool[APRS_TX_QUEUE_SIZE];
  SemaphoreHandle_t _pool_mutex;

  uint8_t _outbound_data[APRS_MAX_PACKET_SIZE];
  uint8_t _outbound_len;
  bool    _outbound_active;
  unsigned long _outbound_start;
  unsigned long _outbound_expiry;

  unsigned long _cad_busy_start;
  unsigned long _next_tx_time;
  unsigned long _next_floor_calib_time;
  unsigned long _next_agc_reset_time;
  unsigned long _next_health_check_time;
  unsigned long _radio_nonrx_start;
  bool _prev_isrecv_mode;
  uint16_t _err_flags;

  bool _reconfig_requested = false;  // __atomic_* seulement

  unsigned long _total_air_time_tx;
  unsigned long _total_air_time_rx;
  uint32_t _n_sent;
  uint32_t _n_recv;

  void checkRecv();
  void checkSend();
  void endSend(bool completed);
  uint32_t msUntilNextTxAction(unsigned long now) const;

  // Mêmes valeurs/rôles que mesh::Dispatcher (qui lit ses prefs MeshCore, nous settings).
  int getInterferenceThreshold() const;
  bool getCADEnabled() const;
  int getAGCResetInterval() const;  // ms, 0 = désactivé

  uint32_t getCADFailRetryDelay() const { return 200; }
  uint32_t getCADFailMaxDuration() const { return 4000; }

  AprsQueuedPacket* allocSlot();
  AprsQueuedPacket* getNextOutbound(unsigned long now);
  int getOutboundCount(unsigned long now) const;

  bool millisHasNowPassed(unsigned long timestamp) const;
  unsigned long futureMillis(int millis_from_now) const;
};
