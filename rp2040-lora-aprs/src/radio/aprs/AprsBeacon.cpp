#include "radio/Radio433Jobs.h"
#include "target.h"
#include "core/Log.h"
#include "config/Settings.h"
#include "radio/aprs/AprsEngine.h"
#include <Timer.h>

extern AprsEngine aprs_engine;
extern Settings settings;

#define TAG "BEACON"

#define BEACON_CHECK_PERIOD (10 * 1000)

// Première série après le boot, espacée pour laisser le canal aux autres.
enum BeaconStep : uint8_t { BOOT_POSITION, BOOT_PARAMS, BOOT_WEATHER, PERIODIC };
static BeaconStep step = BOOT_POSITION;
static unsigned long next_ms = BEACON_BOOT_DELAY_MS;

static Timer position_timer;
static Timer telemetry_timer;
static Timer weather_timer;

static void sendDueBeacons() {
  position_timer.setInterval(settings.aprs.intervalPosition_ms, false);
  telemetry_timer.setInterval(settings.aprs.intervalTelemetry_ms, false);
  weather_timer.setInterval(settings.aprs.intervalWeather_ms, false);

  if (position_timer.hasExpired()) {
    LOG_T(TAG, "TX position");
    aprs_engine.sendPosition(settings.aprs.comment);
    position_timer.restart();
  }

  if (telemetry_timer.hasExpired()) {
    LOG_T(TAG, "TX telemetry");
    aprs_engine.sendTelemetry();
    telemetry_timer.restart();
  }

  if (weather_timer.hasExpired()) {
    LOG_T(TAG, "TX météo");
    aprs_engine.sendWeather();
    weather_timer.restart();
  }

  if (aprs_engine.sendStatusIfChanged(settings.aprs.intervalStatus_ms)) {
    LOG_T(TAG, "TX statut");
  }
}

void beaconUpdate() {
  if ((long)(millis() - next_ms) < 0) {
    return;
  }
  // Un `history` tient ce verrou plus de 10 s : ne pas l'attendre, la radio serait sourde. Réessai au prochain tour.
  if (xSemaphoreTakeRecursive(aprs_engine.getMutex(), 0) != pdTRUE) {
    return;
  }

  uint32_t wait_ms = BEACON_CHECK_PERIOD;
  switch (step) {
    case BOOT_POSITION:
      aprs_engine.sendPosition(settings.aprs.comment);
      step = BOOT_PARAMS;
      wait_ms = 5000;
      break;
    case BOOT_PARAMS:
      aprs_engine.sendTelemetryParams();
      step = BOOT_WEATHER;
      wait_ms = 3000;
      break;
    case BOOT_WEATHER:
      aprs_engine.sendWeather();
      position_timer.restart();
      telemetry_timer.restart();
      weather_timer.restart();
      step = PERIODIC;
      wait_ms = 0;
      break;
    case PERIODIC:
      sendDueBeacons();
      break;
  }
  next_ms = millis() + wait_ms;
  xSemaphoreGiveRecursive(aprs_engine.getMutex());
}
