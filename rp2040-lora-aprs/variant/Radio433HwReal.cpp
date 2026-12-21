#include "Radio433HwReal.h"
#include "config/Settings.h"
#include "core/Log.h"
#include <Arduino.h>
#include <RadioLib.h>
#include <FineOffsetWH65B.h>
#include "FmEngine.h"
#include <task.h>
#include <target.h>

extern Settings settings;

#define TAG "APRS-RADIO"

#define WH65B_BITRATE     8.21f
#define WH65B_FREQ_DEV    57.136f
#define WH65B_RX_BW       270.0f
#define WH65B_SYNC_WORD_0 0xAA
#define WH65B_SYNC_WORD_1 0x2D

#define CW_TAG "CW"

// Périphérique SPI de la radio 433 (objet Arduino `SPI`), vu par le moteur FM.
#define APRS_SPI_HW spi0

// RadioLib exige un pointeur de fonction C brut pour setPacketReceivedAction()
static TaskHandle_t fsk_waiting_task = nullptr;
static void onFskRxDone() {
  if (fsk_waiting_task) {
    BaseType_t woken = pdFALSE;
    vTaskNotifyGiveFromISR(fsk_waiting_task, &woken);
    portYIELD_FROM_ISR(woken);
  }
}

bool Radio433HwReal::switchToFskWh65bWeather() {
  _hw.clearPacketReceivedAction();

  int16_t state = _hw.beginFSK(
    settings.weather.wh65b_freq_mhz, WH65B_BITRATE, WH65B_FREQ_DEV, WH65B_RX_BW, settings.weather.resend_power_dbm, 8);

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

bool Radio433HwReal::switchToLora() {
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

  LOG_D(TAG, "Retour LoRa OK");
  return true;
}

bool Radio433HwReal::receiveWh65bFrame(uint32_t timeoutMs, uint8_t* outBuf, float* outRssi) {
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

bool Radio433HwReal::relayWh65bFrame(const uint8_t* data, size_t len, int8_t powerDbm) {
  _hw.setOutputPower(powerDbm);
  int16_t state = _hw.transmit(data, len);
  if (state != RADIOLIB_ERR_NONE) {
    LOG_E(TAG, "Relais FSK: %d", state);
    return false;
  }
  return true;
}

void Radio433HwReal::transmitCw(const char* callsign, uint8_t repeats, uint8_t wpm, float freqMhz, int8_t powerDbm,
                                HeartbeatTask hb) {
  LOG_I(CW_TAG, "Début CW (%s x%u, %u WPM, %.3f MHz, %d dBm)", callsign, repeats, wpm, freqMhz, powerDbm);

  // beginFSK() (via switchToFsk...) met la puce en GFSK avec DIO2 en commutateur RF, seul état où RadioLib
  // accepte transmitDirect(). Sa fréquence importe peu : setFrequency() règle ensuite la porteuse CW.
  if (switchToFskWh65bWeather() && _hw.setFrequency(freqMhz) == RADIOLIB_ERR_NONE) {
    _hw.setOutputPower(powerDbm);
    // Porteuse non modulée par RadioLib ; le moteur prend alors la SPI jusqu'à finish().
    if (_hw.transmitDirect() == RADIOLIB_ERR_NONE) {
      const uint32_t frf = (uint32_t)((double)freqMhz * 1e6 / FM_FRF_STEP_HZ + 0.5);
      if (fm_engine.begin(APRS_SPI_HW, P_APRS_NSS, P_APRS_BUSY, frf, hb)) {
        for (uint8_t i = 0; i < repeats; i++) {
          fmMorse(fm_engine, callsign, wpm);
        }
        fm_engine.finish();
      }
    }
    _hw.standby();  // après le moteur : la SPI est rendue
  }

  switchToLora();

  LOG_I(CW_TAG, "CW terminée");
}
