#pragma once

#include <Arduino.h>
#include <RadioLib.h>
#include "tasks/task_heartbeat.h"

// Une puce muette fait durer begin() de 10 s à plus d'une minute (10 essais de RadioLib, délais bornés), au-delà du watchdog
// matériel (8 s) : la carte redémarrait sans fin et une seule radio morte privait aussi des relais et de l'autre radio.
// RadioLib passe par delay() ou yield() dans chacune de ses attentes : on y signale que ça avance.
class FeedingRadioHal : public ArduinoHal {
public:
  // `task` : poignée de la tâche propriétaire, nulle tant que setup() n'est pas fini.
  FeedingRadioHal(SPIClass& spi, SPISettings settings, TaskHandle_t& task, HeartbeatTask hb)
    : ArduinoHal(spi, settings), _task(task), _hb(hb) {}

  void delay(RadioLibTime_t ms) override {
    alive();
    ArduinoHal::delay(ms);
  }
  void yield() override {
    alive();
    ArduinoHal::yield();
  }

private:
  TaskHandle_t& _task;
  HeartbeatTask _hb;

  void alive() {
    if (_task) {
      heartbeat(_hb);
    } else {
      rp2040.wdt_reset();
    }
  }
};
