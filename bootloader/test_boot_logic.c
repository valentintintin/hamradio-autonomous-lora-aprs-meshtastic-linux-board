// Test hôte de la décision de boot : ./test.sh [image_patchee.bin]
#include <assert.h>
#include <stdio.h>
#include <stdlib.h>
#include "boot_logic.h"

// Un slot en mémoire : en-tête suivi de ses données, comme en flash.
typedef struct __attribute__((packed)) { firmware_header_t h; uint8_t body[32]; } slot_img_t;

static slot_img_t mk(uint8_t state, uint8_t tries) {
    slot_img_t s;
    memset(&s, 0xFF, sizeof s);
    memcpy(s.h.magic, FIRMWARE_MAGIC, FIRMWARE_MAGIC_LEN);
    s.h.state = state;
    s.h.tries = tries;
    for (unsigned i = 0; i < sizeof s.body; i++) s.body[i] = (uint8_t)(i * 7 + 1);
    s.h.firmware_size = sizeof s.body;
    s.h.crc32 = crc32_ieee(0, s.body, sizeof s.body);
    return s;
}
static boot_plan_t plan(const slot_img_t *a, const slot_img_t *b) {
    const firmware_header_t *h[2] = { &a->h, &b->h };
    return boot_plan(h);
}

int main(int argc, char **argv) {
    assert(crc32_ieee(0, (const uint8_t *)"123456789", 9) == 0xCBF43926u);                // vecteur de référence CRC-32

    slot_img_t erased; memset(&erased, 0xFF, sizeof erased);
    slot_img_t inv = mk(SLOT_STATE_INVALID, 0xFF);
    slot_img_t ok = mk(SLOT_STATE_OK, 0xFF);
    slot_img_t t0 = mk(SLOT_STATE_TRIAL, 0xFF), t2 = mk(SLOT_STATE_TRIAL, 0xFC), t3 = mk(SLOT_STATE_TRIAL, 0xF8);
    slot_img_t badmagic = mk(SLOT_STATE_OK, 0xFF); badmagic.h.magic[0] = 'X';
    boot_plan_t p;

    p = plan(&erased, &inv);  assert(p.boot == -1 && p.count_try == -1 && !p.invalidate);   // rien de valide
    p = plan(&ok, &erased);   assert(p.boot == 0 && p.count_try == -1 && !p.invalidate);    // régime normal
    p = plan(&erased, &ok);   assert(p.boot == 1 && p.count_try == -1);
    p = plan(&ok, &t0);       assert(p.boot == 1 && p.count_try == 1);                      // nouvelle version à l'essai
    p = plan(&t2, &ok);       assert(p.boot == 0 && p.count_try == 0);                      // dernier essai
    p = plan(&ok, &t3);       assert(p.boot == 0 && p.count_try == -1 && p.invalidate == 2); // essais épuisés : retour sur l'ancien
    p = plan(&inv, &t3);      assert(p.boot == 1 && p.count_try == -1 && !p.invalidate);    // dernier recours : seul slot, on continue
    p = plan(&ok, &ok);       assert(p.boot == 0);                                          // ambigu : le slot 0 gagne
    p = plan(&badmagic, &ok); assert(p.boot == 1);                                          // magic faux = ignoré
    p = plan(&t3, &t3);       assert(p.boot == 0 && p.invalidate == 2);                     // deux épuisés : le slot 0 en dernier recours

    // CRC d'un slot en essai
    slot_img_t bad = t0; bad.body[5] ^= 1;                                                  // une donnée corrompue
    p = plan(&ok, &bad);      assert(p.boot == 0 && p.count_try == -1 && p.invalidate == 2); // invalidé tout de suite, retour sur l'ancien
    p = plan(&erased, &bad);  assert(p.boot == -1 && p.invalidate == 2);                    // jamais lancé, même en dernier recours
    slot_img_t bad3 = t3; bad3.body[0] ^= 1;
    p = plan(&inv, &bad3);    assert(p.boot == -1 && p.invalidate == 2);                    // idem, essais épuisés
    slot_img_t nosize = t0; nosize.h.firmware_size = 0;
    p = plan(&ok, &nosize);   assert(p.boot == 0 && p.invalidate == 2);                     // taille nulle
    nosize.h.firmware_size = FIRMWARE_FLASH_SIZE;
    p = plan(&ok, &nosize);   assert(p.boot == 0 && p.invalidate == 2);                     // taille hors du slot
    slot_img_t okbad = ok; okbad.body[5] ^= 1;
    p = plan(&okbad, &erased); assert(p.boot == 0 && !p.invalidate);                        // un slot confirmé n'est pas revérifié

    // Écrivain : en-tête en RAM, corps ailleurs (déjà écrit dans le slot)
    slot_img_t rx = mk(SLOT_STATE_TRIAL, 0xFF);
    assert(body_crc_ok(&rx.h, rx.body));
    rx.body[31] ^= 0x80;
    assert(!body_crc_ok(&rx.h, rx.body));                                                   // corps altéré (transfert ou écriture flash)
    rx = mk(SLOT_STATE_TRIAL, 0xFF); rx.h.crc32 ^= 1;
    assert(!body_crc_ok(&rx.h, rx.body));                                                   // en-tête altéré

    assert(slot_of_offset(FIRMWARE_SLOT0_FLASH_OFFSET) == 0);                               // slot courant d'après l'adresse
    assert(slot_of_offset(FIRMWARE_SLOT1_FLASH_OFFSET - 1) == 0);
    assert(slot_of_offset(FIRMWARE_SLOT1_FLASH_OFFSET) == 1);
    assert(slot_of_offset(DATA_FLASH_OFFSET - 1) == 1);
    assert(slot_of_offset(DATA_FLASH_OFFSET) == -1 && slot_of_offset(0x100) == -1);

    uint8_t t = 0xFF;                                                                       // compteur : 1 bit par essai, jamais de 0->1
    for (int i = 0; i < TRIAL_MAX + 1; i++) {
        assert(trial_used(t) == i);
        uint8_t n = trial_next(t);
        assert((n & (uint8_t)~t) == 0);
        t = n;
    }

    if (argc > 1) {                                                                         // image patchée par patch_header.py : mêmes offsets et même CRC que le C
        FILE *f = fopen(argv[1], "rb");
        assert(f);
        static uint8_t img[FIRMWARE_FLASH_SIZE];
        size_t n = fread(img, 1, sizeof img, f);
        fclose(f);
        assert(n > sizeof(firmware_header_t));
        assert(image_crc_ok((const firmware_header_t *)img));
        img[n - 1] ^= 1;
        assert(!image_crc_ok((const firmware_header_t *)img));
    }
    puts("test_boot_logic OK");
    return 0;
}
