#pragma once
// Décision de boot, sans dépendance au SDK : testable sur PC (test_boot_logic.c).
#include <string.h>
#include "crc32.h"
#include "flash.h"

#define TRIAL_MAX 3  // boots en essai autorisés avant de déclarer le slot mort

// 0xFF -> 0xFE -> 0xFC -> 0xF8 : un bit effacé par boot, programmable sans effacement.
static inline int trial_used(uint8_t tries) { return 8 - __builtin_popcount(tries); }
static inline uint8_t trial_next(uint8_t tries) { return (uint8_t)(tries << 1); }

// Intégrité d'une image : le CRC des firmware_size octets de `body` correspond-il à l'en-tête ?
// `body` suit normalement l'en-tête en flash, mais l'écrivain vérifie le corps déjà écrit contre
// un en-tête encore en RAM (pas encore posé en flash).
static inline bool body_crc_ok(const firmware_header_t *h, const uint8_t *body) {
    if (h->firmware_size == 0 || h->firmware_size > FIRMWARE_FLASH_SIZE - sizeof *h) return false;
    return crc32_ieee(0, body, h->firmware_size) == h->crc32;
}
static inline bool image_crc_ok(const firmware_header_t *h) {
    return body_crc_ok(h, (const uint8_t *)(h + 1));
}

typedef struct {
    int boot;               // slot à lancer, -1 = aucun
    int count_try;          // slot dont le compteur d'essais doit avancer avant le saut, -1 = aucun
    unsigned invalidate;    // masque des slots à marquer invalides (corrompus, ou essais épuisés hors dernier recours)
} boot_plan_t;

// Un slot en essai (avec des essais restants) passe avant le slot confirmé : c'est la nouvelle
// version. Deux slots confirmés ne devraient pas coexister (slot_confirm invalide l'ancien) ;
// si c'est le cas (flash initiale par SWD), le slot 0 gagne.
// Dernier recours : si rien d'autre n'est lançable, un slot en essai épuisé continue de démarrer
// (mieux vaut un firmware douteux que pas de firmware, et l'app peut encore se confirmer).
// Le CRC n'est vérifié que pour un slot en essai (une fois par mise à jour) : il est invalidé tout
// de suite s'il est corrompu, sans gâcher 3 essais, et jamais lancé, même en dernier recours.
// Un slot confirmé n'est pas revérifié : mieux vaut qu'il tourne que de n'avoir rien.
static inline boot_plan_t boot_plan(const firmware_header_t *const h[FIRMWARE_SLOT_COUNT]) {
    boot_plan_t p = { -1, -1, 0 };
    int trial = -1, ok = -1;
    unsigned dead = 0, bad = 0;
    for (int i = 0; i < FIRMWARE_SLOT_COUNT; i++) {
        if (memcmp(h[i]->magic, FIRMWARE_MAGIC, FIRMWARE_MAGIC_LEN) != 0) continue;
        if (h[i]->state == SLOT_STATE_TRIAL) {
            if (!image_crc_ok(h[i])) bad |= 1u << i;
            else if (trial_used(h[i]->tries) >= TRIAL_MAX) dead |= 1u << i;
            else if (trial < 0) trial = i;
        } else if (h[i]->state == SLOT_STATE_OK && ok < 0) {
            ok = i;
        }
    }
    if (trial >= 0) { p.boot = trial; p.count_try = trial; }
    else if (ok >= 0) p.boot = ok;
    else if (dead) { p.boot = __builtin_ctz(dead); dead &= dead - 1; }
    p.invalidate = dead | bad;
    return p;
}
