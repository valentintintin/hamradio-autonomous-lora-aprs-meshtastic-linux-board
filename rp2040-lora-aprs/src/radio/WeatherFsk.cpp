#include "radio/Radio433Jobs.h"
#include "radio/Rain24h.h"
#include "target.h"
#include "core/Log.h"
#include "config/Settings.h"
#include "radio/aprs/AprsDispatcher.h"
#include "hal/Telemetry.h"
#include "tasks/task_heartbeat.h"
#include <FineOffsetWH65B.h>
#include <string.h>

extern AprsDispatcher aprs_dispatcher;
extern TelemetryData telemetry;
extern Settings settings;

#define TAG "WEATHER"

static uint32_t last_valid_ms = 0;
static Rain24h rain_24h;

// Garde l'ancienne valeur si le capteur ne la fournit pas (NaN).
static void setIfPresent(float& dst, float v) {
  if (!isnan(v)) dst = v;
}

// raw_out (optionnel) reçoit une copie des octets bruts pour le relais FSK ;
// non rempli si retour false avant lecture d'un paquet.
static bool listenAndDecode(uint8_t* raw_out = nullptr) {
  uint8_t buffer[WH65B_PAYLOAD_LEN] = {0};
  float rssi = 0;

  if (!radio_433_hw.receiveWh65bFrame(settings.weather.wh65b_rx_timeout_ms, buffer, &rssi)) {
    LOG_W(TAG, "Timeout %lums, aucun paquet WH65B", settings.weather.wh65b_rx_timeout_ms);
    return false;
  }

  if (raw_out) {
    memcpy(raw_out, buffer, WH65B_PAYLOAD_LEN);
  }

  WH65BData data = FineOffsetWH65B::decode(buffer);

  if (!data.crc_ok) {
    LOG_W(TAG, "CRC invalide");
    return false;
  }
  // NaN : toutes les comparaisons sont fausses, test explicite. WH65B : -40 °C.
  if (isnan(data.temperature_C) || data.temperature_C >= 70 || data.temperature_C < -40) {
    LOG_W(TAG, "Température hors limites: %.1f", data.temperature_C);
    return false;
  }

  last_valid_ms = millis();
  telemetry.weather_outside.base.temperature_c = data.temperature_C;
  telemetry.weather_outside.base.humidity = (float)data.humidity;
  setIfPresent(telemetry.weather_outside.wind_avg_ms, data.wind_avg_m_s);
  setIfPresent(telemetry.weather_outside.wind_max_ms, data.wind_max_m_s);
  telemetry.weather_outside.wind_dir_deg = data.wind_dir_deg;
  telemetry.weather_outside.rain_mm = data.rainfall_mm;
  telemetry.weather_outside.rain_24h_mm = rain_24h.update(data.rainfall_mm, last_valid_ms);
  setIfPresent(telemetry.weather_outside.light_lux, data.light_lux);
  telemetry.weather_outside.uv_index = data.uvi;
  // En dernier : un lecteur (APRS, json) qui voit is_valid ne doit pas lire des champs pas encore écrits.
  telemetry.weather_outside.is_valid = true;

  LOG_I(TAG, "WH65B T:%.1fC H:%d%% V:%.1fm/s D:%d R:%.1fmm UV:%d RSSI:%.0f",
    data.temperature_C, data.humidity, data.wind_avg_m_s,
    data.wind_dir_deg, data.rainfall_mm, data.uvi, rssi);

  return true;
}

static void weatherCycle() {
  LOG_T(TAG, "Début cycle FSK");
  if (radio_433_hw.switchToFskWh65bWeather()) {
    uint8_t raw[WH65B_PAYLOAD_LEN];
    if (listenAndDecode(raw) && settings.weather.resend_enabled) {
      // Relais RF protocole brut (pas une conversion APRS) : le délai
      // laisse le temps à la station d'origine de finir son propre TX.
      sleepWithHeartbeat(HB_APRS, settings.weather.resend_delay_ms);
      if (radio_433_hw.relayWh65bFrame(raw, WH65B_PAYLOAD_LEN, settings.weather.resend_power_dbm)) {
        LOG_D(TAG, "Trame WH65B relayée (%d dBm)", settings.weather.resend_power_dbm);
      } else {
        LOG_E(TAG, "Relais FSK échoué");
      }
    }
  }
  // Repart des settings radio.aprs.* : restaure automatiquement la
  // puissance normale après le resend_power_dbm ci-dessus.
  radio_433_hw.switchToLora();
  aprs_dispatcher.restartRadio();
  LOG_T(TAG, "Fin cycle, retour APRS");
}

void weatherUpdate() {
  static bool first = true;
  static unsigned long last_cycle_ms = 0;

  // Péremption : 3 intervalles (min 15 min) sans trame valide.
  uint32_t max_age = 3 * settings.weather.wh65b_interval_ms;
  if (max_age < 15 * 60 * 1000UL) max_age = 15 * 60 * 1000UL;
  if (telemetry.weather_outside.is_valid && millis() - last_valid_ms > max_age) {
    telemetry.weather_outside.is_valid = false;
    LOG_W(TAG, "Station météo muette, données périmées");
  }

  const uint32_t wait_ms = first ? WEATHER_BOOT_DELAY_MS : settings.weather.wh65b_interval_ms;
  if (millis() - last_cycle_ms < wait_ms) {
    return;
  }
  first = false;
  if (settings.weather.wh65b_enabled) {
    weatherCycle();
  }
  last_cycle_ms = millis();  // l'intervalle part de la fin de l'écoute
}
