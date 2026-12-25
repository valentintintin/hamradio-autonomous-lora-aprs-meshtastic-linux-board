#include "radio/aprs/AprsEventHandler.h"
#include "core/Log.h"
#include <string.h>
#include <stdio.h>
#include <math.h>

#include "hal/relay/RelayHal.h"
#include "hal/chargers/ChargeControllerHal.h"

#define TAG "APRS-EVT"

extern TelemetryData telemetry;
extern CommandHandler command_handler;
extern Settings settings;
extern AprsEngine aprs_engine;
extern RelayHal relay_hal;
extern ChargeControllerHal* active_charger;

void AprsEventHandler::onAprsMessageReceived(const char* from, const char* message) {
  char cmd_buf[128];
  strncpy(cmd_buf, message, sizeof(cmd_buf) - 1);
  cmd_buf[sizeof(cmd_buf) - 1] = '\0';

  char* cmd = cmd_buf;
  while (*cmd == ' ') {
    cmd++;
  }

  char reply[CLI_RADIO_REPLY_MAX_LEN];
  reply[0] = '\0';
  if (!command_handler.execute(cmd, reply, sizeof(reply))) {
    LOG_I(TAG, "Commande inconnue de %s: %s", from, cmd);
    return;  // pas de réponse : deux stations automatiques se répondraient sans fin
  }

  // Un message APRS ne contient pas de saut de ligne (réponses à plusieurs lignes : version, list).
  for (char* p = reply; *p; p++) {
    if (*p == '\n' || *p == '\r') *p = ' ';
  }
  if (reply[0]) {
    aprs_engine.sendMessage(from, reply);
  }
}

static void setAnalog(aprs::AnalogChannel& ch, const char* name, const char* unit, double value) {
  strncpy(ch.name, name, sizeof(ch.name) - 1);
  strncpy(ch.unit, unit, sizeof(ch.unit) - 1);
  ch.value = value;
}

static void setBool(aprs::BooleanChannel& ch, const char* name, bool value) {
  strncpy(ch.name, name, sizeof(ch.name) - 1);
  ch.value = value;
}

void AprsEventHandler::fillTelemetryData(aprs::Telemetry& telemetryAprs) {
  setAnalog(telemetryAprs.analog[0], "BattV", "V",  telemetry.battery_mppt.voltage_mv / 1000.0);
  setAnalog(telemetryAprs.analog[1], "SolV",  "V",  telemetry.solar_mppt.voltage_mv / 1000.0);
  setAnalog(telemetryAprs.analog[2], "BattI", "mA", telemetry.battery_mppt.current_ma);
  setAnalog(telemetryAprs.analog[3], "SolI",  "mA", telemetry.solar_mppt.current_ma);
  setAnalog(telemetryAprs.analog[4], "HumP",  "%", telemetry.weather_inside.base.humidity);

  setBool(telemetryAprs.boolean[0], "WiFi", relay_hal.getState(0));
  setBool(telemetryAprs.boolean[1], "Cam", relay_hal.getState(1));
  setBool(telemetryAprs.boolean[2], "Pi", relay_hal.getState(2));

  strncpy(telemetryAprs.projectName, "LoRa APRS Meshcore Cam", sizeof(telemetryAprs.projectName) - 1);
}

void AprsEventHandler::fillWeatherData(aprs::Weather& weather) {
  // BME280 dans le boîtier : seule sa pression vaut pour l'extérieur (température et humidité faussées).
  // Pression nulle : absent ou muet (un 0 passerait pour une mesure).
  if (telemetry.weather_inside.pressure_hpa > 0) {
    weather.usePressure = true;
    weather.pressure = (uint16_t)lroundf(telemetry.weather_inside.pressure_hpa);  // hPa entiers : la lib code x10 elle-même
  }

  if (telemetry.weather_outside.is_valid) {
    weather.useTemperature = true;
    weather.useHumidity = telemetry.weather_outside.base.humidity >= 0;  // -1 : la station n'a pas la mesure
    weather.temperatureFahrenheit = (int16_t)lroundf(telemetry.weather_outside.base.temperature_c * 1.8f + 32.0f);
    weather.humidity = (uint8_t)telemetry.weather_outside.base.humidity;

    weather.useWindDirection = telemetry.weather_outside.wind_dir_deg >= 0;  // idem
    weather.windDirectionDegrees = (uint16_t)telemetry.weather_outside.wind_dir_deg;

    weather.useWindSpeed = true;
    weather.windSpeedMph = (uint16_t)(telemetry.weather_outside.wind_avg_ms * 2.23694f);

    weather.useGustSpeed = true;
    weather.gustSpeedMph = (uint16_t)(telemetry.weather_outside.wind_max_ms * 2.23694f);

    weather.useRain24Hour = telemetry.weather_outside.rain_24h_mm >= 0;
    const long rain = lroundf(telemetry.weather_outside.rain_24h_mm * 3.93701f);  // centièmes de pouce
    weather.rain24HourHundredthsOfAnInch = (uint16_t)constrain(rain, 0L, 999L);  // 3 chiffres dans la trame
  }
}

void AprsEventHandler::fillStatusText(char* buf, size_t len) {
  float soc;
  if (!active_charger || !active_charger->getSoc(telemetry, soc)) {
    snprintf(buf, len, "UNK");  // aucune mesure : ne pas afficher OK à tort
    return;
  }

  // shortcut: seuils codés en dur, à passer en réglages si la batterie change.
  const float low = 30.0f, crit = 15.0f;
  const float margin = 5.0f;  // hystérésis : évite de rebasculer (et d'émettre) autour d'un seuil

  static int level = 0;  // 0 OK, 1 LOW, 2 CRIT
  int worse = soc < crit ? 2 : soc < low ? 1 : 0;
  int better = soc < crit + margin ? 2 : soc < low + margin ? 1 : 0;
  level = worse > level ? worse : (better < level ? better : level);

  // Texte volontairement sans valeur qui varie : il ne change qu'aux transitions.
  snprintf(buf, len, "%s", level == 2 ? "CRIT" : level == 1 ? "LOW" : "OK");
}
