#include "Radio433HwReal.h"
#include "config/Settings.h"
#include "core/Log.h"
#include <Arduino.h>
#include <RadioLib.h>
#include <FineOffsetWH65B.h>
#include <task.h>
#include <target.h>

extern Settings settings;

#define TAG "APRS-RADIO"

// Mesurés au SDR sur la station réelle.
#define WH65B_BITRATE     17.24f
#define WH65B_FREQ_DEV    35.7f
#define WH65B_RX_BW       270.0f
#define WH65B_SYNC_WORD_0 0x2D
#define WH65B_SYNC_WORD_1 0xD4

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

// Image FSK : trame RadioLib par défaut (variable, sync 0x12AD, CRC16 matériel, NRZ), mise en forme gaussienne BT 0,5.
// Même détournement de DIO1 que l'écoute WH65B : la tâche appelante est réveillée à la fin de chaque paquet.
static TaskHandle_t fsk_tx_task = nullptr;
static void onFskTxDone() {
  if (fsk_tx_task) {
    BaseType_t woken = pdFALSE;
    vTaskNotifyGiveFromISR(fsk_tx_task, &woken);
    portYIELD_FROM_ISR(woken);
  }
}

bool Radio433HwReal::imageFskBegin(float kbps, float devKhz, float rxBwKhz, float freqMhz, int8_t powerDbm, uint16_t preambleBits) {
  _hw.clearPacketReceivedAction();

  int16_t state = _hw.beginFSK(freqMhz, kbps, devKhz, rxBwKhz, powerDbm, preambleBits);
  if (state == RADIOLIB_ERR_NONE) state = _hw.setDataShaping(RADIOLIB_SHAPING_0_5);
  if (state != RADIOLIB_ERR_NONE) {
    LOG_E(TAG, "image FSK: %d", state);
    return false;
  }

  _hw.setCurrentLimit(APRS_CURRENT_LIMIT);
  _hw.setDio2AsRfSwitch(APRS_DIO2_AS_RF_SWITCH);
  _hw.setRfSwitchPins(APRS_RXEN, RADIOLIB_NC);
  fsk_tx_task = xTaskGetCurrentTaskHandle();
  _hw.setPacketReceivedAction(onFskTxDone);
  _rx_armed = false;
  return true;
}

bool Radio433HwReal::imageFskStart(const uint8_t* pkt, size_t len) {
  ulTaskNotifyTake(pdTRUE, 0);  // notification périmée éventuelle
  int16_t state = _hw.startTransmit(pkt, len);
  if (state != RADIOLIB_ERR_NONE) {
    LOG_E(TAG, "image startTransmit: %d", state);
    return false;
  }
  return true;
}

bool Radio433HwReal::imageFskWait(uint32_t timeoutMs) {
  return ulTaskNotifyTake(pdTRUE, pdMS_TO_TICKS(timeoutMs)) != 0;
}

void Radio433HwReal::imageFskEnd() {
  _hw.clearPacketReceivedAction();
  fsk_tx_task = nullptr;
  _hw.finishTransmit();
}

// Réception OTA LoRa : même trame que l'APRS (sync privé, CRC), autres paramètres. DIO1 réveille la tâche comme en FSK.
bool Radio433HwReal::otaLoraBegin(float freqMhz, float bwKhz, uint8_t sf, uint8_t cr) {
  _hw.clearPacketReceivedAction();
  int16_t state = _hw.begin(freqMhz, bwKhz, sf, cr, RADIOLIB_SX126X_SYNC_WORD_PRIVATE, settings.radio.aprs_tx_power, 8);
  if (state == RADIOLIB_ERR_NONE) state = _hw.setCRC(2);
  if (state != RADIOLIB_ERR_NONE) {
    LOG_E(TAG, "OTA LoRa: %d", state);
    return false;
  }
  _hw.setCurrentLimit(APRS_CURRENT_LIMIT);
  _hw.setDio2AsRfSwitch(APRS_DIO2_AS_RF_SWITCH);
  _hw.setRxBoostedGainMode(APRS_RX_BOOSTED_GAIN);
  _hw.setRfSwitchPins(APRS_RXEN, RADIOLIB_NC);
  fsk_tx_task = xTaskGetCurrentTaskHandle();
  _hw.setPacketReceivedAction(onFskTxDone);
  _rx_armed = false;
  return true;
}

int Radio433HwReal::otaReceive(uint32_t timeoutMs, uint8_t* buf, size_t maxLen, float* rssi) {
  if (!_rx_armed) {
    ulTaskNotifyTake(pdTRUE, 0);  // notification périmée éventuelle
    int16_t state = _hw.startReceive();
    if (state != RADIOLIB_ERR_NONE) {
      LOG_E(TAG, "startReceive OTA: %d", state);
      return -1;
    }
    _rx_armed = true;
  }
  if (!ulTaskNotifyTake(pdTRUE, pdMS_TO_TICKS(timeoutMs))) return 0;
  _rx_armed = false;
  size_t len = _hw.getPacketLength();
  if (len > maxLen) len = maxLen;
  int16_t state = _hw.readData(buf, len);
  if (rssi) *rssi = _hw.getRSSI();
  return state == RADIOLIB_ERR_NONE ? (int)len : -1;
}
