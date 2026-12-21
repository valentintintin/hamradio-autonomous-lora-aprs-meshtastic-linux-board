#include "FmEngine.h"
#include "core/Log.h"
#include <Arduino.h>
#include <hardware/gpio.h>
#include <hardware/timer.h>
#include <hardware/regs/m0plus.h>
#include <hardware/sync.h>
#include <pico/platform.h>

#define TAG "FM"

FmEngine fm_engine;
FmFlashGuard fm_flash_guard;

#define FM_SPI_BAUD        16000000u    // maximum du SX126x
#define FM_PRIORITY        (configMAX_PRIORITIES - 2)  // juste sous IdleCore1 (31), qui doit pouvoir geler le cœur pour une écriture flash
#define FM_STACK_WORDS     512
#define FM_LATE_US         20           // échantillon "en retard" au-delà (le jitter normal est de quelques µs)
#define FM_RESYNC_US       250          // au-delà (4 échantillons : écriture flash, IRQ longue) on perd le temps plutôt que de rattraper en rafale
#define FM_BUSY_TIMEOUT_US 1000         // mesuré : BUSY max 38 µs ; une puce muette ne doit pas bloquer le cœur
#define FM_BUSY_FAULT      20           // BUSY expirés consécutifs : radio morte, on abandonne
#define FM_MAX_US          (FM_MAX_EMISSION_MS * 1000u)  // plafond d'une émission, en temps réel (pas en échantillons : un moteur lent ne doit pas dépasser) ; borne l'attente des écrivains flash
#define FM_RAMP_TAIL_US    6000         // silence final : plus long que la rampe de 5 ms
#define FM_STALL_MS        2000         // plus aucun échantillon consommé : moteur tombé

// Une commande SPI vers la puce, en RAM (pas de défaut de cache XIP). Rend false si BUSY reste haut.
static inline __attribute__((always_inline)) bool sendCmd(spi_hw_t* hw, uint8_t nss, uint8_t busy, const uint8_t* c, uint8_t n) {
  const uint32_t t0 = time_us_32();
  while (gpio_get(busy)) {  // la puce verrouille son PLL : c'est ce temps qui borne le débit
    if (time_us_32() - t0 > FM_BUSY_TIMEOUT_US) {
      return false;
    }
  }
  gpio_put(nss, 0);
  for (uint8_t i = 0; i < n; i++) {
    hw->dr = c[i];  // FIFO d'émission de 8 mots, vide au départ
  }
  while (hw->sr & SPI_SSPSR_BSY_BITS) {
  }
  while (hw->sr & SPI_SSPSR_RNE_BITS) {
    (void)hw->dr;
  }
  hw->icr = SPI_SSPICR_RORIC_BITS;
  gpio_put(nss, 1);
  return true;
}

void FmEngine::releaseGuard() {
  if (__atomic_exchange_n(&_guardHeld, false, __ATOMIC_ACQ_REL)) {
    fm_flash_guard.leaveFm();
  }
}

void FmEngine::taskEntry(void* self) {
  FmEngine* e = static_cast<FmEngine*>(self);
  for (;;) {
    ulTaskNotifyTake(pdTRUE, portMAX_DELAY);  // bloquée au repos : le cœur 1 sert aux autres tâches
    e->run();
    e->releaseGuard();  // hors de run() : celle-ci ne contient aucun appel (tout en RAM), la garde utilise des atomiques en flash
    e->_active = false;  // après la garde : un begin() qui enchaîne doit la retrouver libre
  }
}

// Boucle serrée du cœur 1, échéances absolues (62/63 µs en alternance = 62,5 µs sans dérive). Pas de log ici.
void __not_in_flash_func(FmEngine::run)() {
  spi_hw_t* hw = spi_get_hw(_spi);
  const uint32_t startUs = time_us_32();
  uint32_t next = startUs, n = 0, late = 0, maxLag = 0, timeouts = 0, consecutive = 0;
  // IRQ activées sur ce cœur (l'activation est propre à chaque cœur) : seule celle du FIFO inter-cœurs de FreeRTOS est attendue.
  _nvicMask = *(volatile uint32_t*)(PPB_BASE + M0PLUS_NVIC_ISER_OFFSET);
  _active = true;
  // Rien ne retarde un échantillon : IPI de FreeRTOS et IRQ éventuelles restent en attente et passent à la restauration.
  // La sortie est garantie par _stop, les BUSY expirés et le plafond de durée ; la garde flash empêche tout écrivain
  // d'attendre ce cœur.
  const uint32_t irqState = save_and_disable_interrupts();
  while (!_stop) {
    uint32_t now;
    while ((int32_t)((now = time_us_32()) - next) < 0) {
    }
    const int32_t lag = (int32_t)(now - next);
    if (lag > FM_LATE_US) {
      late++;
      if ((uint32_t)lag > maxLag) {
        maxLag = lag;
      }
      if (lag > FM_RESYNC_US) {
        next = now;
      }
    }
    next += (n & 1) ? 63 : 62;

    const uint32_t frf = _frf + _synth.step();
    const uint8_t cmd[5] = {0x86, (uint8_t)(frf >> 24), (uint8_t)(frf >> 16), (uint8_t)(frf >> 8), (uint8_t)frf};  // SetRfFrequency
    if (sendCmd(hw, _nss, _busy, cmd, 5)) {
      consecutive = 0;
    } else {
      timeouts++;
      if (++consecutive >= FM_BUSY_FAULT) {
        _fault = true;
        break;
      }
    }
    _samples = ++n;
    if (now - startUs >= FM_MAX_US) {
      _fault = true;
      break;
    }
  }
  const uint8_t standby[2] = {0x80, 0x00};  // SetStandby(STDBY_RC) : la porteuse ne reste jamais allumée
  sendCmd(hw, _nss, _busy, standby, 2);
  restore_interrupts(irqState);
  _late = late;
  _maxLagUs = maxLag;
  _busyTimeouts = timeouts;
}

bool FmEngine::begin(spi_inst_t* spi, uint8_t nss, uint8_t busy, uint32_t frf, HeartbeatTask hb) {
  if (_active) {
    return false;
  }
  if (_running) {  // reste d'une émission abandonnée : la SPI est à rendre
    spi_set_baudrate(_spi, _savedBaud);
    _running = false;
  }
  // Une écriture flash en cours (quelques ms) passe d'abord ; la garde empêche ensuite toute écriture jusqu'à la fin.
  const uint32_t t0 = millis();
  while (!fm_flash_guard.tryEnterFm()) {
    if (millis() - t0 > FM_BEGIN_WAIT_MS) {
      LOG_W(TAG, "Écriture flash en cours, émission refusée");
      return false;
    }
    vTaskDelay(1);
    heartbeat(hb);
  }
  _guardHeld = true;
  if (!_task && xTaskCreateAffinitySet(taskEntry, "fm", FM_STACK_WORDS, this, FM_PRIORITY, 1u << 1, &_task) != pdPASS) {
    _task = nullptr;
    releaseGuard();
    LOG_E(TAG, "Création de la tâche impossible");
    return false;
  }
  _spi = spi;
  _nss = nss;
  _busy = busy;
  _frf = frf;
  _hb = hb;
  _queue.clear();  // consommateur arrêté
  _synth.begin(FM_DEV_HZ);
  _stop = _fault = false;
  _samples = _late = _maxLagUs = _busyTimeouts = 0;
  _savedBaud = spi_get_baudrate(spi);
  spi_set_baudrate(spi, FM_SPI_BAUD);
  _running = true;
  xTaskNotifyGive(_task);
  for (int i = 0; i < 50 && !_active; i++) {
    vTaskDelay(1);
  }
  if (!_active) {
    _stop = true;  // si la tâche démarre quand même, elle sort aussitôt
    spi_set_baudrate(spi, _savedBaud);
    _running = false;
    releaseGuard();
    LOG_E(TAG, "Le moteur ne démarre pas");
    return false;
  }
  return true;
}

void FmEngine::put(uint16_t hz, uint32_t dur) {
  if (!_running || !_active) {
    return;  // moteur tombé : on vide le producteur sans bloquer
  }
  const FmEvent e = {dur, hz};
  uint32_t lastSamples = _samples, since = millis();
  while (!_queue.push(e)) {
    vTaskDelay(pdMS_TO_TICKS(2));
    heartbeat(_hb);
    if (!_active) {
      return;
    }
    if (_samples != lastSamples) {
      lastSamples = _samples;
      since = millis();
    } else if (millis() - since > FM_STALL_MS) {
      _fault = true;
      _stop = true;
      return;
    }
  }
}

bool FmEngine::finish() {
  if (!_running) {
    return false;
  }
  put(0, fmUs(FM_RAMP_TAIL_US));
  _synth.setDraining(true);
  uint32_t lastSamples = _samples, since = millis();
  while (_active && !_synth.idle()) {
    vTaskDelay(pdMS_TO_TICKS(2));
    heartbeat(_hb);
    if (_samples != lastSamples) {
      lastSamples = _samples;
      since = millis();
    } else if (millis() - since > FM_STALL_MS) {
      _fault = true;
      break;
    }
  }
  _stop = true;
  for (int i = 0; i < 50 && _active; i++) {
    vTaskDelay(1);  // la boucle sort à l'échantillon suivant
  }
  if (_active) {
    _fault = true;  // ne devrait pas arriver : SPI laissée au moteur
  } else {
    spi_set_baudrate(_spi, _savedBaud);
  }
  _running = false;
  LOG_I(TAG, "%lu échantillons, %lu en retard (max %lu µs), %lu sous-alimentations, %lu BUSY expirés%s", (unsigned long)_samples,
        (unsigned long)_late, (unsigned long)_maxLagUs, (unsigned long)_synth.underruns(), (unsigned long)_busyTimeouts,
        _fault ? ", ANOMALIE" : "");
  if (_nvicMask != (1u << SIO_IRQ_PROC1)) {  // IRQ de périphérique sur le cœur 1 : une tâche radio mal épinglée ?
    LOG_W(TAG, "IRQ actives sur le cœur 1 : 0x%08lx (attendu 0x%08lx), reportées pendant l'émission", (unsigned long)_nvicMask,
          (unsigned long)(1u << SIO_IRQ_PROC1));
  }
  return !_fault;
}
