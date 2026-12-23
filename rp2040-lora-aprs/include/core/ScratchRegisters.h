#pragma once

// watchdog_hw->scratch[0..7] survivent à un reset "à chaud" mais pas à un POR/BOR : ne jamais les lire comme
// valides sans vérifier rp2040.getResetReason() (WDT_RESET ou SOFT_RESET : reboot()) d'abord. scratch[4..7] réservés par
// pico-sdk (watchdog_reboot()) — ne pas y toucher.
#define SCRATCH_WDT_REBOOT_COUNT   0  // tasks/task_watchdog.cpp : compteur de reboots watchdog consécutifs
#define WDT_COUNT_REBOOT_VOULU     0xFFFFFFFFu  // posé dans le registre 0 avant un reboot volontaire (core/Reboot.cpp)
#define SCRATCH_RELAY_STATE_MASK   1  // hal/relay/RelayHal.cpp   : bit i = état ON/OFF du relais i (0..RELAY_COUNT-1), bit 8+i = coupé par sous-tension
#define SCRATCH_SELFHEAL_REBOOT_COUNT 2  // core/SelfHeal.cpp     : compteur de reboots d'auto-réparation consécutifs (radio sourde, bus I2C mort)
