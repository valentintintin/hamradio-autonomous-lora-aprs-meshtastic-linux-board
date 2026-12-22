#include "Radio433HwSim.h"
#include "SimWorld.h"
#include <FineOffsetWH65B.h>
#include "core/Log.h"
#include <Arduino.h>
#include <cstring>
#include <mutex>
#include <vector>

#define TAG "APRS-RADIO"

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

// Les paquets d'image sont journalisés comme les trames FSK émises (fsk_log) : les tests relisent la séquence.
bool Radio433HwSim::imageFskStart(const uint8_t* pkt, size_t len) {
  SimWorld::instance().logTx(SimWorld::instance().fsk_log, pkt, (int)len);
  return true;
}

// Paquets injectés dans fsk_rx_queue ; une entrée vide simule une trame au CRC faux.
int Radio433HwSim::otaReceive(uint32_t timeoutMs, uint8_t* buf, size_t maxLen, float* rssi) {
  auto& w = SimWorld::instance();
  unsigned long start = millis();
  for (;;) {
    {
      std::lock_guard<std::mutex> lock(w.mutex);
      if (!w.fsk_rx_queue.empty()) {
        RxQueueEntry e = std::move(w.fsk_rx_queue.front());
        w.fsk_rx_queue.pop_front();
        if (rssi) *rssi = e.rssi;
        if (e.data.empty()) return -1;
        size_t n = e.data.size() < maxLen ? e.data.size() : maxLen;
        memcpy(buf, e.data.data(), n);
        return (int)n;
      }
    }
    if (millis() - start > timeoutMs) return 0;
    vTaskDelay(pdMS_TO_TICKS(10));
  }
}
