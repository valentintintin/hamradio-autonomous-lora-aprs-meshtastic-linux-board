#include "AprsRadioHwSim.h"
#include "SimWorld.h"
#include <FineOffsetWH65B.h>
#include "core/Log.h"
#include <Arduino.h>
#include <cstring>
#include <mutex>
#include <vector>

#define TAG "APRS-RADIO"

bool AprsRadioHwSim::switchToFskWh65bWeather() {
  SimWorld::instance().fsk_mode = true;
  LOG_D(TAG, "FSK simulé : injectez une trame WH65B via 'sim rx fsk <hex>' ou le dashboard web");
  return true;
}

bool AprsRadioHwSim::switchToLora() {
  SimWorld::instance().fsk_mode = false;
  return true;
}

bool AprsRadioHwSim::receiveWh65bFrame(uint32_t timeoutMs, uint8_t* outBuf, float* outRssi) {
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

bool AprsRadioHwSim::relayWh65bFrame(const uint8_t* data, size_t len, int8_t /*powerDbm*/) {
  SimWorld::instance().logTx(SimWorld::instance().fsk_log, data, (int)len);
  return true;
}

#define SSTV_TAG "SSTV"

void AprsRadioHwSim::transmitCwSstv(const char* callsign, uint8_t cwRepeats, uint8_t cwWpm, float freqMhz,
                                    int8_t powerDbm, uint8_t modeIndex, const char* modeName,
                                    uint16_t width, uint16_t height, File& image) {
  (void)modeIndex;
  LOG_I(SSTV_TAG, "[SIM] Début transmission (mode=%s, %dx%d)", modeName, width, height);
  LOG_I(SSTV_TAG, "[SIM] CW indicatif '%s' x%d (%d WPM, %.3f MHz)", callsign, cwRepeats, cwWpm, freqMhz);
  LOG_I(SSTV_TAG, "[SIM] SSTV début (%.3f MHz, %d dBm)", freqMhz, powerDbm);

  static uint8_t rgb[640 * 3];
  uint16_t lines_ok = 0;
  for (uint16_t y = 0; y < height; y++) {
    size_t n = image.read(rgb, (size_t)width * 3);
    if (n != (size_t)width * 3) {
      LOG_E(SSTV_TAG, "[SIM] Lecture image incomplète ligne %d (%u/%u octets)", y, (unsigned)n, (unsigned)(width * 3));
      break;
    }
    lines_ok++;
  }
  LOG_I(SSTV_TAG, "[SIM] SSTV: %d/%d lignes envoyées", lines_ok, height);

  LOG_I(SSTV_TAG, "[SIM] CW indicatif '%s' x%d (fin)", callsign, cwRepeats);
}
