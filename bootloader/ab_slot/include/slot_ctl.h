#pragma once
// Écriture des en-têtes de slot, partagée par le bootloader et l'application.
#include <string.h>
#include "hardware/flash.h"
#include "hardware/sync.h"
#include "flash.h"
#include "boot_logic.h"

extern char __flash_binary_start;  // posé par le linker script, dans l'image qui tourne

// Slot dans lequel tourne ce code, déduit de son adresse : il ne peut donc pas diverger du
// linker script. -1 hors d'un slot (image lancée directement par SWD, sans bootloader).
static inline int slot_current(void) {
    return slot_of_offset((uint32_t)&__flash_binary_start - XIP_BASE);
}

// Programmation flash. Dans un bootloader mono-cœur, couper les interruptions suffit. Une application
// bi-cœur définit AB_CUSTOM_FLASH_OPS et fournit sa propre ab_flash_program() (arrêt de l'autre cœur).
#ifndef AB_CUSTOM_FLASH_OPS
static inline void ab_flash_program(uint32_t off, const uint8_t *buf, size_t n) {
    uint32_t irq = save_and_disable_interrupts();
    flash_range_program(off, buf, n);
    restore_interrupts(irq);
}
#endif

// Réécrit l'en-tête SANS effacement : seuls des bits 1->0 sont possibles. Refuse (false) toute
// modification qui en demanderait un 0->1, et relit pour vérifier.
static inline bool slot_header_patch(int slot, uint8_t state, uint8_t tries) {
    const uint32_t off = slot_flash_offset(slot);
    uint8_t page[FLASH_PAGE_SIZE];
    memcpy(page, FLASH_PTR(off), sizeof page);
    firmware_header_t *h = (firmware_header_t *)page;
    if ((state & ~h->state) || (tries & ~h->tries)) return false;
    if (state == h->state && tries == h->tries) return true;
    h->state = state;
    h->tries = tries;
    ab_flash_program(off, page, FLASH_PAGE_SIZE);
    return memcmp(FLASH_PTR(off), page, sizeof page) == 0;
}

// Pour l'écrivain, juste avant de poser l'en-tête : le corps déjà écrit dans le slot (relu en XIP, donc
// transfert ET écriture flash vérifiés) correspond-il à l'en-tête reçu, encore en RAM ?
static inline bool slot_body_matches(int slot, const firmware_header_t *hdr) {
    return slot >= 0 && slot < FIRMWARE_SLOT_COUNT &&
           body_crc_ok(hdr, FLASH_PTR(slot_flash_offset(slot)) + sizeof *hdr);
}

// À appeler par l'app quand elle se juge saine. Ordre voulu : si le courant saute entre les deux
// écritures, l'ancien slot est déjà invalide et le nouveau reste en essai (il redémarre).
static inline bool slot_confirm(int self) {
    if (self < 0) return false;
    const firmware_header_t *other = (const firmware_header_t *)FLASH_PTR(slot_flash_offset(1 - self));
    if (memcmp(other->magic, FIRMWARE_MAGIC, FIRMWARE_MAGIC_LEN) == 0 &&
        !slot_header_patch(1 - self, SLOT_STATE_INVALID, other->tries)) {
        return false;
    }
    const firmware_header_t *me = (const firmware_header_t *)FLASH_PTR(slot_flash_offset(self));
    return slot_header_patch(self, SLOT_STATE_OK, me->tries);
}
