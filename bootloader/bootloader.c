#include "pico/stdlib.h"
#include "hardware/watchdog.h"
#include "hardware/structs/watchdog.h"
#include "hardware/structs/scb.h"
#include "slot_ctl.h"
#include "boot_logic.h"

// Aligné sur le watchdog de l'app (8 s) : couvre le blocage avant que son setup() n'arme le sien.
#define TRIAL_WATCHDOG_MS 8000

static void __noinline jump_to_firmware(uint32_t header_offset) {
    asm volatile (
        "mov r0, %[vector]\n"    // r0 = address of vector table
        "ldr r1, =%[vtor]\n"     // r1 = address of SCB->VTOR
        "str r0, [r1]\n"         // write to VTOR
        "ldmia r0, {r0, r1}\n"   // r0 = initial MSP, r1 = reset handler
        "msr msp, r0\n"          // set stack pointer
        "bx  r1\n"               // jump to reset handler
        :
        : [vector] "r" (XIP_BASE + header_offset + VECTOR_TABLE_OFFSET),
                  [vtor]   "X" (PPB_BASE + M0PLUS_VTOR_OFFSET)
                  : "r0", "r1"
    );
    __builtin_unreachable();
}

int main(void) {
    // Une app figée en essai nous revient par un reset du watchdog, resté armé : on le coupe
    // d'emblée, sinon il se redéclenche pendant qu'on écrit en flash.
    hw_clear_bits(&watchdog_hw->ctrl, WATCHDOG_CTRL_ENABLE_BITS);

    const firmware_header_t *h[FIRMWARE_SLOT_COUNT];
    for (int i = 0; i < FIRMWARE_SLOT_COUNT; i++) {
        h[i] = (const firmware_header_t *)FLASH_PTR(slot_flash_offset(i));
    }
    const boot_plan_t p = boot_plan(h);

    for (int i = 0; i < FIRMWARE_SLOT_COUNT; i++) {
        if (p.invalidate & (1u << i)) slot_header_patch(i, SLOT_STATE_INVALID, h[i]->tries);
    }

    if (p.boot >= 0) {
        if (p.count_try >= 0) {
            // shortcut: un échec d'écriture flash du compteur est ignoré (le slot bootera sans limite d'essais), à traiter si on le rencontre.
            slot_header_patch(p.boot, h[p.boot]->state, trial_next(h[p.boot]->tries));
        }
        if (h[p.boot]->state == SLOT_STATE_TRIAL) watchdog_enable(TRIAL_WATCHDOG_MS, true);
        jump_to_firmware(slot_flash_offset(p.boot));
    }

    // Aucun slot valide : on se relance toutes les secondes (une lecture flash ratée peut être passagère).
    watchdog_enable(1000, true);
    while (true) tight_loop_contents();
}
