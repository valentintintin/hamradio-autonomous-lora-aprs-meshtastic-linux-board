#pragma once

#include "fm/FmGen.h"
#include "fm/FmFlashGuard.h"
#include "fm/FmSynth.h"
#include "tasks/task_heartbeat.h"
#include <hardware/spi.h>
#include <task.h>

// Moteur FM sur la radio 433 : une tâche FreeRTOS épinglée sur le cœur 1 réécrit SetRfFrequency toutes les
// 62,5 µs pour moduler la porteuse (cf. fm/FmSynth.h). Les producteurs (CW, AFSK) posent des événements dans la
// file depuis leur propre tâche, via put().
//
// Contrat : la radio est déjà en TX continuous wave (transmitDirect) et la tâche appelante tient la radio 433
// (AprsDispatcher::pause()). Entre begin() et finish() la SPI appartient au cœur 1 : RadioLib ne doit pas toucher
// au module. Pendant la boucle le cœur 1 tourne interruptions masquées (rien ne peut le retarder) : voir
// fm/FmFlashGuard.h pour ce que cela interdit aux écrivains flash. À la sortie le moteur remet la SPI à sa vitesse et met la puce en veille (la porteuse ne reste
// jamais allumée, même si l'appelant a disparu).
class FmEngine : public FmSink {
public:
  FmEngine() : _synth(_queue) {}

  bool begin(spi_inst_t* spi, uint8_t nss, uint8_t busy, uint32_t frf, HeartbeatTask hb);
  void put(uint16_t hz, uint32_t dur) override;  // attend de la place (heartbeat) ; ignoré si le moteur est tombé
  bool finish();                                 // vide la file, rampe de fin, rend la SPI ; false si anomalie
  void abort() { _fault = true; _stop = true; }  // arrêt immédiat (à l'échantillon suivant), depuis n'importe quelle tâche

private:
  static void taskEntry(void* self);
  void run();
  void releaseGuard();  // la garde flash n'est rendue qu'une fois, par la boucle ou par begin() en échec

  FmEventQueue _queue;
  FmSynth _synth;
  TaskHandle_t _task = nullptr;
  spi_inst_t* _spi = nullptr;
  uint8_t _nss = 0, _busy = 0;
  uint32_t _frf = 0, _savedBaud = 0;
  HeartbeatTask _hb = HB_CLI;

  volatile bool _guardHeld = false;  // begin() a pris fm_flash_guard
  volatile bool _running = false;  // begin() fait, finish() pas encore terminé
  volatile bool _active = false;   // la boucle serrée tourne
  volatile bool _stop = false;
  volatile bool _fault = false;
  volatile uint32_t _nvicMask = 0;  // IRQ activées sur le cœur 1 au démarrage de la boucle
  volatile uint32_t _samples = 0, _late = 0, _maxLagUs = 0, _busyTimeouts = 0;
};

extern FmEngine fm_engine;
