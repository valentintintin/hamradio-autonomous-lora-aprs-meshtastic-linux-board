#pragma once

#include <stdint.h>
#include <stddef.h>
#include "tasks/task_heartbeat.h"

class I433RadioHw {
public:
  virtual bool switchToFskWh65bWeather() = 0;
  virtual bool switchToLora() = 0;

  virtual bool receiveWh65bFrame(uint32_t timeoutMs, uint8_t* outBuf, float* outRssi) = 0;
  virtual bool relayWh65bFrame(const uint8_t* data, size_t len, int8_t powerDbm) = 0;

  // Émission CW (indicatif en Morse, `repeats` fois) en FM par le moteur FM (note de 800 Hz sur porteuse, audible
  // en NFM). Sort du mode LoRa le temps de l'émission puis y revient. L'appelant tient la radio
  // (AprsDispatcher::pause() ... resume()) et donne sa tâche en `hb` : elle reste vivante pour le watchdog
  // pendant l'émission (jusqu'à plusieurs dizaines de secondes).
  virtual void transmitCw(const char* callsign, uint8_t repeats, uint8_t wpm, float freqMhz, int8_t powerDbm,
                          HeartbeatTask hb) = 0;

  // Émission AFSK Bell 202 1200 bauds d'une trame AX.25 UI (sans FCS, cf. fmAx25Ui()), même moteur et mêmes
  // règles que transmitCw(). Rend false si la radio n'a pas pu démarrer ou si le moteur a signalé une anomalie.
  virtual bool transmitAfsk(const uint8_t* ax25, size_t len, float freqMhz, int8_t powerDbm, HeartbeatTask hb) = 0;

  virtual void standby() = 0;
};
