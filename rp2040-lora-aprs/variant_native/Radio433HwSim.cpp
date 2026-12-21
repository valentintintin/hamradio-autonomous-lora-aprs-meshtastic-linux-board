#include "Radio433HwSim.h"
#include "SimWorld.h"
#include <FineOffsetWH65B.h>
#include "core/Log.h"
#include <Arduino.h>
#include <cstring>
#include <mutex>
#include <vector>

#define TAG "APRS-RADIO"
#define CW_TAG "CW"

bool Radio433HwSim::switchToFskWh65bWeather() {
  SimWorld::instance().fsk_mode = true;
  LOG_D(TAG, "FSK simulé : injectez une trame WH65B via 'sim rx fsk <hex>' ou le dashboard web");
  return true;
}

bool Radio433HwSim::switchToLora() {
  SimWorld::instance().fsk_mode = false;
  return true;
}

bool Radio433HwSim::receiveWh65bFrame(uint32_t timeoutMs, uint8_t* outBuf, float* outRssi) {
  auto& w = SimWorld::instance();
  unsigned long start = millis();

  for (;;) {
    RxQueueEntry entry;
    bool got = false;
    {
      std::lock_guard<std::mutex> lock(w.mutex);
      if (!w.fsk_rx_queue.empty()) {
        entry = std::move(w.fsk_rx_queue.front());
        w.fsk_rx_queue.pop_front();
        got = true;
      }
    }

    if (got) {
      memset(outBuf, 0, WH65B_PAYLOAD_LEN);
      size_t n = entry.data.size() < (size_t)WH65B_PAYLOAD_LEN ? entry.data.size() : (size_t)WH65B_PAYLOAD_LEN;
      memcpy(outBuf, entry.data.data(), n);

      {
        std::lock_guard<std::mutex> lock(w.mutex);
        RadioLogEntry e;
        e.tx = false;
        e.millis_ts = millis();
        e.data.assign(outBuf, outBuf + WH65B_PAYLOAD_LEN);
        e.rssi = entry.rssi; // -55dBm par défaut si non précisé via "sim rx fsk rssi <dBm> ..."
        w.pushLog(w.fsk_log, std::move(e));
      }

      if (outRssi) {
        *outRssi = entry.rssi;
      }
      return true;
    }

    if (millis() - start > timeoutMs) {
      return false;
    }
    vTaskDelay(pdMS_TO_TICKS(10));
  }
}

bool Radio433HwSim::relayWh65bFrame(const uint8_t* data, size_t len, int8_t /*powerDbm*/) {
  SimWorld::instance().logTx(SimWorld::instance().fsk_log, data, (int)len);
  return true;
}

void Radio433HwSim::transmitCw(const char* callsign, uint8_t repeats, uint8_t wpm, float freqMhz, int8_t powerDbm,
                               HeartbeatTask hb) {
  (void)hb;
  LOG_I(CW_TAG, "[SIM] CW indicatif '%s' x%d (%d WPM, %.3f MHz, %d dBm)", callsign, repeats, wpm, freqMhz, powerDbm);
}

bool Radio433HwSim::transmitAfsk(const uint8_t* ax25, size_t len, float freqMhz, int8_t powerDbm, HeartbeatTask hb) {
  (void)ax25;
  (void)hb;
  LOG_I(CW_TAG, "[SIM] AFSK %u octets (%.3f MHz, %d dBm)", (unsigned)len, freqMhz, powerDbm);
  return true;
}
