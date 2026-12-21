#include "tasks/tasks.h"
#include "target.h"
#include "core/Log.h"
#include "core/Boot.h"
#include "core/ScratchRegisters.h"
#include "core/SelfHeal.h"
#include "config/Settings.h"
#include "hal/eeprom/EventLogHistory.h"
#include "hal/i2c/I2CBus.h"
#include "tasks/task_heartbeat.h"
#include <hardware/structs/watchdog.h>
#include <Timer.h>
#ifndef NATIVE_BUILD
#include <AbSlot.h>
#include "fm/FmFlashGuard.h"
#endif

// Le compteur de reboots watchdog consécutifs vit dans un registre "scratch"
// du périphérique watchdog (survit à un reset matériel, contrairement à la
// RAM normale) : au-delà de WATCHDOG_MAX_CONSECUTIVE_REBOOTS, le chien n'est
// plus réarmé pour ce cycle — mieux vaut un appareil up en mode dégradé
// qu'une boucle de reboot infinie sur un site difficile d'accès.

extern Settings settings;
extern EventLogHistory event_log_history;
extern I2CBus i2c_bus;
extern I2CBus i2c_bus1;

#define TAG "WDT"
#define WATCHDOG_TIMEOUT_MS         8000              // proche du max matériel RP2040 (~8.3s)
#define WATCHDOG_FEED_PERIOD_MS     2000
#define WATCHDOG_HEALTHY_UPTIME_MS  (5UL * 60UL * 1000UL)  // 5 min sans blocage = boot considéré sain
#define WATCHDOG_MAX_CONSECUTIVE_REBOOTS 5

#define WDT_SCRATCH_REBOOT_COUNT SCRATCH_WDT_REBOOT_COUNT

static bool isTaskStale(HeartbeatTask task, uint32_t max_age_ms) {
  unsigned long last = g_heartbeat_ms[task];
  if (last == 0) {
    return false; // pas encore démarrée / pas créée dans ce mode : jamais "figée"
  }
  return (millis() - last) > max_age_ms;
}

// HB_MESH/HB_APRS ne se rafraîchissent qu'au réveil radio réel (jusqu'à
// *_TASK_MAX_WAIT_MS = 60s), donc leur marge doit rester bien au-dessus pour
// ne pas confondre un silence radio normal avec une tâche bloquée.
#define HB_RADIO_STALE_MS 90000
static bool allTasksAlive() {
  if (isTaskStale(HB_MESH, HB_RADIO_STALE_MS)) {
    LOG_E(TAG, "Tâche mesh bloquée");
    return false;
  }
  if (isTaskStale(HB_APRS, HB_RADIO_STALE_MS)) {
    LOG_E(TAG, "Tâche APRS bloquée");
    return false;
  }
  // 60 s : un dump d'historique (~13 s) tient le verrou AprsEngine.
  if (isTaskStale(HB_BEACON, 60000)) {
    LOG_E(TAG, "Tâche beacon bloquée");
    return false;
  }
  // Seuils fixes : les tâches à intervalle réglable dorment par tranches de 5 s
  // avec heartbeat (sleepWithHeartbeat), donc indépendants de l'intervalle courant.
  // Pire cas sensors/energy : lectures I2C + attente de verrou bus.
  if (isTaskStale(HB_SENSORS, 30000)) {
    LOG_E(TAG, "Tâche sensors bloquée");
    return false;
  }
  if (isTaskStale(HB_ENERGY, 30000)) {
    LOG_E(TAG, "Tâche energy bloquée");
    return false;
  }
  // Un cycle : écoute FSK + délai de renvoi + attente de fin d'émission de pause() (15 s) + 30 s de marge.
  if (isTaskStale(HB_WEATHER, settings.weather.wh65b_rx_timeout_ms + settings.weather.resend_delay_ms + 15000 + 30000)) {
    LOG_E(TAG, "Tâche weather bloquée");
    return false;
  }
  // set radio.aprs.* : pause() jusqu'à 2 s + fin d'émission jusqu'à 10 s, en une seule commande.
  if (isTaskStale(HB_CLI, 20000)) {
    LOG_E(TAG, "Tâche CLI bloquée");
    return false;
  }
  return true;
}

#define I2C_PROBE_PERIOD_MS 60000
#define I2C_DEAD_MS         (10UL * 60UL * 1000UL)

// Bus I2C muet alors que des composants y répondaient au boot : un esclave qui tient SDA bas
// ne se voit pas autrement. D'abord déblocage à chaud à chaque sonde ratée ; reboot en dernier
// recours si le bus reste muet 10 min (réinitialise aussi les HAL).
// Un état par bus : 0 = Wire (capteurs, EEPROM, RTC), 1 = Wire1 (relais).
struct I2cWatch {
  I2CBus* bus;
  unsigned long next_probe;
  bool logged;
};
static I2cWatch i2c_watch[] = {{&i2c_bus, 0, false}, {&i2c_bus1, 0, false}};

static void checkI2cBus(I2cWatch& w, uint8_t num) {
  I2CBus& bus = *w.bus;
  if (!bus.hasDetected()) {
    return;
  }
  if ((long)(millis() - w.next_probe) >= 0) {
    w.next_probe = millis() + I2C_PROBE_PERIOD_MS;
    bool busy;
    if (!bus.probe(&busy) && !busy) {  // verrou pris ailleurs : bus occupé, pas une panne
      selfHealProblem();
      if (bus.recover() && bus.probe()) {
        LOG_W(TAG, "Bus I2C%u débloqué à chaud", num);
      }
    }
  }
  if (bus.msSinceOk() < I2C_DEAD_MS) {
    return;
  }
  selfHealProblem();
  if (!w.logged) {
    w.logged = true;
    LOG_E(TAG, "Bus I2C%u muet depuis %lu s : reboot (limité à 3 consécutifs)", num, bus.msSinceOk() / 1000);
    // data1 = numéro du bus ; échoue si l'EEPROM est sur ce bus : sans conséquence
    event_log_history.log(EVENT_I2C_DEAD_REBOOT, (int32_t)(bus.msSinceOk() / 1000), num);
  }
  selfHealReboot();  // false une fois la limite atteinte : mode dégradé
}

uint32_t g_wdt_reboot_count = 0;
bool g_wdt_disarmed_by_reboots = false;

// Appelée tout en tête de setup() : un blocage pendant le boot doit aussi
// être rattrapé. Ni log ni EEPROM ici, pas encore prêts (repris par taskWatchdog).
void watchdogEarlyInit() {
  uint32_t count = watchdog_hw->scratch[WDT_SCRATCH_REBOOT_COUNT];
  if (rp2040.getResetReason() == RP2040::WDT_RESET) {
    count++;
  } else {
    count = 0;
  }
  watchdog_hw->scratch[WDT_SCRATCH_REBOOT_COUNT] = count;
  g_wdt_reboot_count = count;
  // Au-delà du max, on n'arme pas : sinon un blocage récurrent dans setup() boucle à l'infini.
  g_wdt_disarmed_by_reboots = count > WATCHDOG_MAX_CONSECUTIVE_REBOOTS;
  if (!g_wdt_disarmed_by_reboots) {
    rp2040.wdt_begin(WATCHDOG_TIMEOUT_MS);
  }
}

void taskWatchdog(void* params) {
  (void)params;

  // Armement et comptabilité des reboots déjà faits en tête de setup() (watchdogEarlyInit).
  bool wdt_armed = !g_wdt_disarmed_by_reboots;
  bool disarmed_by_reboots = g_wdt_disarmed_by_reboots;

  if (g_wdt_reboot_count > 0) {
    LOG_E(TAG, "Reboot cause par watchdog (#%lu)", (unsigned long)g_wdt_reboot_count);
    event_log_history.log(EVENT_WATCHDOG_REBOOT, (int32_t)g_wdt_reboot_count);
  }
  if (disarmed_by_reboots) {
    LOG_E(TAG, "Trop de reboots watchdog consécutifs (%lu) : watchdog désarmé pour ce cycle, "
               "l'appareil reste up en mode dégradé plutôt que de boucler indéfiniment",
               (unsigned long)g_wdt_reboot_count);
    event_log_history.log(EVENT_WATCHDOG_TOO_MANY_REBOOTS, (int32_t)g_wdt_reboot_count);
  } else {
    LOG_I(TAG, "Watchdog matériel armé (%d ms)", WATCHDOG_TIMEOUT_MS);
  }

  Timer healthy_uptime_timer(WATCHDOG_HEALTHY_UPTIME_MS);
  bool healthy_uptime_reached = false;
  bool slot_confirm_pending = false;  // posé à l'uptime sain, tenté sans attendre (cf. garde flash/FM)
  Timer rtc_retry_timer(60000);  // sans puce RTC, une tentative par minute seulement

  i2c_bus.scan();  // relevé des composants qui répondent, une fois le boot terminé
  i2c_bus1.scan();

  for (;;) {
    // Retenté ici tant que la puce RTC externe n'est pas détectée (glitch I2C
    // au boot, etc.), une fois par minute ; s'arrête de lui-même une fois isPresent() vrai.
    if (!externalRtc.isPresent()) {
      if (rtc_retry_timer.hasExpired()) {
        rtc_retry_timer.restart();
        bootInitRtc();
      }
    } else {
      currentTime = rtc_clock.getCurrentTime();
    }

    selfHealTick();
    checkI2cBus(i2c_watch[0], 0);
    checkI2cBus(i2c_watch[1], 1);

    if (!wdt_armed) {
      // Une série transitoire de reboots ne doit pas laisser la carte sans
      // protection pendant des mois : réarmement après un uptime sain continu.
      if (disarmed_by_reboots) {
        if (!allTasksAlive()) {
          healthy_uptime_timer.restart();
        } else if (healthy_uptime_timer.hasExpired()) {
          rp2040.wdt_begin(WATCHDOG_TIMEOUT_MS);
          wdt_armed = true;
          disarmed_by_reboots = false;
          healthy_uptime_reached = true;
          watchdog_hw->scratch[WDT_SCRATCH_REBOOT_COUNT] = 0;
          LOG_I(TAG, "Uptime sain : watchdog réarmé (%d ms)", WATCHDOG_TIMEOUT_MS);
        }
      }
    } else if (allTasksAlive()) {
      rp2040.wdt_reset();

      if (!healthy_uptime_reached && healthy_uptime_timer.hasExpired()) {
        healthy_uptime_reached = true;
        watchdog_hw->scratch[WDT_SCRATCH_REBOOT_COUNT] = 0;
        LOG_D(TAG, "Uptime sain atteint, compteur de reboots watchdog remis à zéro");
#ifndef NATIVE_BUILD
        slot_confirm_pending = true;
#endif
      }
#ifndef NATIVE_BUILD
      // Slot à l'essai (après un ota) : le bootloader revient à l'ancien tant qu'il n'est pas confirmé. Cette tâche ne
      // doit jamais attendre (le chien matériel est à 8 s) : pendant une émission FM la confirmation est reportée.
      if (slot_confirm_pending && fm_flash_guard.tryEnterFlash()) {
        slot_confirm_pending = false;
        if (!AbSlot::confirm()) {
          LOG_E(TAG, "Confirmation du slot impossible");
        }
        fm_flash_guard.leaveFlash();
      }
#endif
    } else {
      LOG_E(TAG, "Watchdog non nourri — reboot correcteur imminent (<=%dms)", WATCHDOG_TIMEOUT_MS);
    }

    vTaskDelay(pdMS_TO_TICKS(WATCHDOG_FEED_PERIOD_MS));
  }
}
