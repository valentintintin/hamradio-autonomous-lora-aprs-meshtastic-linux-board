#include "AprsRadioHwReal.h"
#include "config/Settings.h"
#include "core/Log.h"
#include <Arduino.h>
#include <RadioLib.h>
#include <FineOffsetWH65B.h>
#include "aprs/SstvTransmitter.h"
#include <task.h>
#include <target.h>

extern Settings settings;

#define TAG "APRS-RADIO"

#define WH65B_FREQ        433.92f
#define WH65B_BITRATE     8.21f
#define WH65B_FREQ_DEV    57.136f
#define WH65B_RX_BW       270.0f
#define WH65B_SYNC_WORD_0 0xAA
#define WH65B_SYNC_WORD_1 0x2D

// RadioLib exige un pointeur de fonction C brut pour setPacketReceivedAction()
static TaskHandle_t fsk_waiting_task = nullptr;
static void onFskRxDone() {
  if (fsk_waiting_task) {
    BaseType_t woken = pdFALSE;
    vTaskNotifyGiveFromISR(fsk_waiting_task, &woken);
    portYIELD_FROM_ISR(woken);
  }
}

bool AprsRadioHwReal::switchToFskWh65bWeather() {
  _hw.clearPacketReceivedAction();

  int16_t state = _hw.beginFSK(
    WH65B_FREQ, WH65B_BITRATE, WH65B_FREQ_DEV, WH65B_RX_BW, settings.weather.resend_power_dbm, 8);

  if (state != RADIOLIB_ERR_NONE) {
    LOG_E(TAG, "beginFSK: %d", state);
    return false;
  }

  state = _hw.setEncoding(RADIOLIB_ENCODING_NRZ);
  if (state != RADIOLIB_ERR_NONE) {
    LOG_E(TAG, "setEncoding: %d", state);
    return false;
  }

  state = _hw.setCRC(0);
  if (state != RADIOLIB_ERR_NONE) {
    LOG_E(TAG, "setCRC: %d", state);
    return false;
  }

  state = _hw.fixedPacketLengthMode(WH65B_PAYLOAD_LEN);
  if (state != RADIOLIB_ERR_NONE) {
    LOG_E(TAG, "fixedPacketLen: %d", state);
    return false;
  }

  uint8_t sync[] = { WH65B_SYNC_WORD_0, WH65B_SYNC_WORD_1 };
  state = _hw.setSyncWord(sync, 2);
  if (state != RADIOLIB_ERR_NONE) {
    LOG_E(TAG, "setSyncWord: %d", state);
    return false;
  }

  _hw.setDio2AsRfSwitch(APRS_DIO2_AS_RF_SWITCH);
  _hw.setRfSwitchPins(APRS_RXEN, RADIOLIB_NC);
  _hw.setPacketReceivedAction(onFskRxDone);

  LOG_D(TAG, "FSK configuré, écoute...");
  return true;
}

bool AprsRadioHwReal::switchToLora() {
  _hw.clearPacketReceivedAction();

  int16_t state = _hw.begin(
    settings.radio.aprs_freq, settings.radio.aprs_bw, settings.radio.aprs_sf, settings.radio.aprs_cr,
    RADIOLIB_SX126X_SYNC_WORD_PRIVATE, settings.radio.aprs_tx_power, 8);

  if (state != RADIOLIB_ERR_NONE) {
    state = _hw.begin(
      settings.radio.aprs_freq, settings.radio.aprs_bw, settings.radio.aprs_sf, settings.radio.aprs_cr,
      RADIOLIB_SX126X_SYNC_WORD_PRIVATE, settings.radio.aprs_tx_power, 8, 0);
  }

  if (state != RADIOLIB_ERR_NONE) {
    LOG_E(TAG, "Retour LoRa FAIL: %d", state);
    return false;
  }

  _hw.setCRC(2);
  _hw.setCurrentLimit(APRS_CURRENT_LIMIT);
  _hw.setDio2AsRfSwitch(APRS_DIO2_AS_RF_SWITCH);
  _hw.setRxBoostedGainMode(APRS_RX_BOOSTED_GAIN);
  _hw.setRfSwitchPins(APRS_RXEN, RADIOLIB_NC);

  PacketMillis pm = aprs_radio_driver.calcMaxPacketMillis(
    settings.radio.aprs_sf, settings.radio.aprs_bw, settings.radio.aprs_cr,
    RadioLibWrapper::preambleLengthForSF(settings.radio.aprs_sf));
  _hw.setPreambleMillis(pm.preambleMillis);
  _hw.setMaxPayloadMillis(pm.payloadMillis);

  aprs_radio_driver.setCADEnabled(settings.radio.aprs_cad_enabled);

  LOG_D(TAG, "Retour LoRa OK");
  return true;
}

bool AprsRadioHwReal::receiveWh65bFrame(uint32_t timeoutMs, uint8_t* outBuf, float* outRssi) {
  fsk_waiting_task = xTaskGetCurrentTaskHandle();

  int16_t state = _hw.startReceive();
  if (state != RADIOLIB_ERR_NONE) {
    LOG_E(TAG, "startReceive FSK: %d", state);
    fsk_waiting_task = nullptr;
    return false;
  }

  uint32_t got = ulTaskNotifyTake(pdTRUE, pdMS_TO_TICKS(timeoutMs));
  fsk_waiting_task = nullptr;
  if (!got) {
    return false;
  }

  state = _hw.readData(outBuf, WH65B_PAYLOAD_LEN);
  if (state != RADIOLIB_ERR_NONE) {
    LOG_E(TAG, "readData: %d", state);
    return false;
  }

  if (outRssi) {
    *outRssi = _hw.getRSSI();
  }
  return true;
}

bool AprsRadioHwReal::relayWh65bFrame(const uint8_t* data, size_t len, int8_t powerDbm) {
  _hw.setOutputPower(powerDbm);
  int16_t state = _hw.transmit(data, len);
  if (state != RADIOLIB_ERR_NONE) {
    LOG_E(TAG, "Relais FSK: %d", state);
    return false;
  }
  return true;
}

// ---- CW + SSTV ----

#define SSTV_TAG "SSTV"

namespace {

#define SSTV_MODE_PTR_ENTRY(idx, name, mode, w, h) &mode,
const SSTVMode_t* const SSTV_MODE_PTRS[SSTV_MODE_COUNT] = {
  SSTV_MODE_LIST(SSTV_MODE_PTR_ENTRY)
};
#undef SSTV_MODE_PTR_ENTRY

void sendCallsignMorse(MorseClient& morse, const char* callsign, uint8_t repeats) {
  for (uint8_t i = 0; i < repeats; i++) {
    morse.println(callsign);
  }
}

}  // namespace

void AprsRadioHwReal::transmitCwSstv(const char* callsign, uint8_t cwRepeats, uint8_t cwWpm, float freqMhz,
                                     int8_t powerDbm, uint8_t modeIndex, const char* modeName,
                                     uint16_t width, uint16_t height, File& image) {
  LOG_I(SSTV_TAG, "Début transmission (mode=%s, %dx%d)", modeName, width, height);

  // switchToFsk() est réutilisée ici car RadioLib SX126x::directMode() refuse
  // le mode direct hors GFSK ; la fréquence WH65B qu'elle configure n'a pas
  // d'importance, Morse/SSTVClient retendent la porteuse eux-mêmes.
  bool ok = switchToFskWh65bWeather();
  if (ok) {
    _hw.setOutputPower(powerDbm);

    MorseClient morse(&_hw);
    morse.begin(freqMhz, cwWpm);
    sendCallsignMorse(morse, callsign, cwRepeats);

    SSTVClient sstv(&_hw);
    int16_t state = sstv.begin(freqMhz, *SSTV_MODE_PTRS[modeIndex]);
    if (state == RADIOLIB_ERR_NONE) {
      sstv.sendHeader();

      static uint32_t line[640];  // largeur max supportée, modes actuels: 320px
      static uint8_t rgb[640 * 3];
      for (uint16_t y = 0; y < height; y++) {
        size_t n = image.read(rgb, (size_t)width * 3);
        if (n != (size_t)width * 3) {
          LOG_E(SSTV_TAG, "Lecture image incomplète ligne %d (%u/%u octets)", y, (unsigned)n, (unsigned)(width * 3));
          break;
        }
        for (uint16_t x = 0; x < width; x++) {
          line[x] = ((uint32_t)rgb[x * 3] << 16) | ((uint32_t)rgb[x * 3 + 1] << 8) | (uint32_t)rgb[x * 3 + 2];
        }
        sstv.sendLine(line);
      }
    } else {
      LOG_E(SSTV_TAG, "SSTVClient::begin: %d", state);
    }

    sendCallsignMorse(morse, callsign, cwRepeats);
    _hw.standby();
  }

  switchToLora();

  LOG_I(SSTV_TAG, "Transmission terminée");
}
