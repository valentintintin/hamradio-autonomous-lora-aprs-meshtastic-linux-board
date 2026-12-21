#pragma once
// Écriture d'une image dans le slot inactif. Sans SDK : testable sur PC avec une flash simulée
// (test_slot_writer.c). Le flux attendu est l'image complète telle que produite par patch_header.py :
// en-tête de 256 octets puis corps.
//
// Garanties, parce qu'une mise à jour ratée ne se rattrape pas à distance :
//  - rien n'est effacé tant que l'en-tête reçu n'est pas valide (mauvais fichier : slot intact) ;
//  - l'en-tête reste en RAM et n'est écrit QU'À LA FIN, après relecture du corps en flash et
//    vérification de son CRC32 : transfert et écriture flash contrôlés. Avant cela le slot est invalide ;
//  - l'état est posé à TRIAL, compteur d'essais à 0xFF, quel que soit celui de l'image reçue.
#include <string.h>
#include "boot_logic.h"

#define SLOT_SECTOR_SIZE 4096

typedef struct {
    void (*erase)(uint32_t off);                         // efface un secteur de 4 Ko
    void (*program)(uint32_t off, const uint8_t *page);  // programme une page de 256 octets
    const uint8_t *(*read)(uint32_t off);                // lecture contiguë (XIP, ou flash simulée)
} slot_flash_ops_t;

typedef enum {
    SLOT_W_OK = 0,
    SLOT_W_STATE,       // appel hors séquence, ou après une erreur
    SLOT_W_SIZE,        // taille annoncée hors limites
    SLOT_W_OVERFLOW,    // plus d'octets que annoncé
    SLOT_W_INCOMPLETE,  // moins d'octets que annoncé
    SLOT_W_MAGIC,       // pas une image de slot (en-tête absent)
    SLOT_W_LENGTH,      // taille annoncée != 256 + firmware_size de l'en-tête
    SLOT_W_CRC,         // CRC32 du corps relu en flash != en-tête
    SLOT_W_VERIFY,      // en-tête écrit != attendu à la relecture
} slot_w_err_t;

typedef struct {
    const slot_flash_ops_t *ops;
    uint32_t base;               // offset flash du slot
    uint32_t total, received;
    bool started;
    firmware_header_t hdr;       // en-tête reçu, tenu en RAM jusqu'à la fin
    uint8_t sector[SLOT_SECTOR_SIZE];
} slot_writer_t;

static inline slot_w_err_t slot_writer_fail(slot_writer_t *w, slot_w_err_t e) {
    w->started = false;
    return e;
}

static inline slot_w_err_t slot_writer_begin(slot_writer_t *w, const slot_flash_ops_t *ops, int slot, uint32_t total) {
    if (slot < 0 || slot >= FIRMWARE_SLOT_COUNT) return SLOT_W_STATE;
    if (total <= sizeof(firmware_header_t) || total > FIRMWARE_FLASH_SIZE) return SLOT_W_SIZE;
    w->ops = ops;
    w->base = slot_flash_offset(slot);
    w->total = total;
    w->received = 0;
    w->started = true;
    return SLOT_W_OK;
}

// Écrit le secteur tamponné (len octets utiles). Le 1er secteur est contrôlé AVANT d'effacer quoi que ce soit.
static inline slot_w_err_t slot_writer_flush(slot_writer_t *w, uint32_t start, uint32_t len) {
    if (start == 0) {
        memcpy(&w->hdr, w->sector, sizeof w->hdr);
        if (memcmp(w->hdr.magic, FIRMWARE_MAGIC, FIRMWARE_MAGIC_LEN) != 0) return SLOT_W_MAGIC;
        if (w->total != sizeof w->hdr + w->hdr.firmware_size) return SLOT_W_LENGTH;
    }
    memset(w->sector + len, 0xFF, SLOT_SECTOR_SIZE - len);
    w->ops->erase(w->base + start);
    for (uint32_t p = 0; p < len; p += FLASH_PAGE_SIZE) {
        if (start == 0 && p == 0) continue;  // l'en-tête n'est écrit qu'à la fin
        w->ops->program(w->base + start + p, w->sector + p);
    }
    return SLOT_W_OK;
}

static inline slot_w_err_t slot_writer_write(slot_writer_t *w, const uint8_t *data, uint32_t n) {
    if (!w->started) return SLOT_W_STATE;
    if (n > w->total - w->received) return slot_writer_fail(w, SLOT_W_OVERFLOW);
    while (n) {
        uint32_t fill = w->received % SLOT_SECTOR_SIZE;
        uint32_t c = SLOT_SECTOR_SIZE - fill;
        if (c > n) c = n;
        memcpy(w->sector + fill, data, c);
        data += c;
        n -= c;
        w->received += c;
        if (fill + c == SLOT_SECTOR_SIZE) {
            slot_w_err_t e = slot_writer_flush(w, w->received - SLOT_SECTOR_SIZE, SLOT_SECTOR_SIZE);
            if (e != SLOT_W_OK) return slot_writer_fail(w, e);
        }
    }
    return SLOT_W_OK;
}

// Termine : écrit le dernier secteur, vérifie le CRC sur la flash, puis pose l'en-tête (état TRIAL).
static inline slot_w_err_t slot_writer_end(slot_writer_t *w) {
    if (!w->started) return SLOT_W_STATE;
    if (w->received != w->total) return slot_writer_fail(w, SLOT_W_INCOMPLETE);
    uint32_t tail = w->received % SLOT_SECTOR_SIZE;
    if (tail) {
        slot_w_err_t e = slot_writer_flush(w, w->received - tail, tail);
        if (e != SLOT_W_OK) return slot_writer_fail(w, e);
    }
    if (!body_crc_ok(&w->hdr, w->ops->read(w->base + sizeof w->hdr))) return slot_writer_fail(w, SLOT_W_CRC);

    uint8_t page[FLASH_PAGE_SIZE];
    memcpy(page, &w->hdr, sizeof page);
    ((firmware_header_t *)page)->state = SLOT_STATE_TRIAL;
    ((firmware_header_t *)page)->tries = 0xFF;
    w->ops->program(w->base, page);
    if (memcmp(w->ops->read(w->base), page, sizeof page) != 0) return slot_writer_fail(w, SLOT_W_VERIFY);
    w->started = false;
    return SLOT_W_OK;
}
