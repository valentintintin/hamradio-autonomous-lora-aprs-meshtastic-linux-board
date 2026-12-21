// Test hôte de l'écrivain de slot sur une flash simulée (mêmes règles que la vraie : on n'écrit que
// sur du effacé, un programme ne fait que passer des bits à 0). Lancé par ./test.sh
#include <assert.h>
#include <stdio.h>
#include <stdlib.h>
#include "slot_writer.h"

#define FLASH_SIZE 0x200000u
static uint8_t fl[FLASH_SIZE];
static unsigned erases, programs;

static void f_erase(uint32_t off) { assert(off % 4096 == 0 && off + 4096 <= FLASH_SIZE); memset(fl + off, 0xFF, 4096); erases++; }
static void f_program(uint32_t off, const uint8_t *p) {
    assert(off % 256 == 0 && off + 256 <= FLASH_SIZE);
    for (int i = 0; i < 256; i++) fl[off + i] &= p[i];      // un programme ne remet jamais un bit à 1
    programs++;
}
static const uint8_t *f_read(uint32_t off) { return fl + off; }
static const slot_flash_ops_t ops = { f_erase, f_program, f_read };

static slot_writer_t W;

// Image complète : en-tête (état OK volontairement, le writer doit le passer à TRIAL) + corps.
static uint8_t *make_image(uint32_t body, uint8_t seed) {
    uint8_t *img = malloc(256 + body);
    memset(img, 0xFF, 256);
    firmware_header_t *h = (firmware_header_t *)img;
    memcpy(h->magic, FIRMWARE_MAGIC, FIRMWARE_MAGIC_LEN);
    h->state = SLOT_STATE_OK;
    for (uint32_t i = 0; i < body; i++) img[256 + i] = (uint8_t)(i * 31 + seed + (i >> 8));
    h->firmware_size = body;
    h->crc32 = crc32_ieee(0, img + 256, body);
    return img;
}

static slot_w_err_t send(const uint8_t *img, uint32_t len, uint32_t announced, uint32_t chunk, int slot) {
    slot_w_err_t e = slot_writer_begin(&W, &ops, slot, announced);
    if (e) return e;
    for (uint32_t o = 0; o < len; o += chunk) {
        e = slot_writer_write(&W, img + o, (len - o < chunk) ? len - o : chunk);
        if (e) return e;
    }
    return slot_writer_end(&W);
}
static const firmware_header_t *hdr_of(int slot) { return (const firmware_header_t *)(fl + slot_flash_offset(slot)); }
static boot_plan_t plan_now(void) { const firmware_header_t *h[2] = { hdr_of(0), hdr_of(1) }; return boot_plan(h); }

int main(void) {
    const uint32_t sizes[] = { 1, 100, 3840, 3841, 4096, 4352, 8192, 20000, 700000, FIRMWARE_FLASH_SIZE - 256 };
    const uint32_t chunks[] = { 1, 7, 256, 4096, 5000 };

    for (unsigned si = 0; si < sizeof sizes / sizeof *sizes; si++) {
        for (unsigned ci = 0; ci < sizeof chunks / sizeof *chunks; ci++) {
            if (sizes[si] > 100000 && chunks[ci] < 256) continue;    // 1 octet à la fois sur 700 Ko : inutile
            for (int slot = 0; slot < 2; slot++) {
                memset(fl, 0x00, FLASH_SIZE);                        // flash pleine de 0 : un oubli d'effacement se verrait
                memset(fl + slot_flash_offset(1 - slot), 0xA5, FIRMWARE_FLASH_SIZE);   // l'autre slot : ne doit pas bouger
                uint8_t *img = make_image(sizes[si], (uint8_t)si);
                assert(send(img, 256 + sizes[si], 256 + sizes[si], chunks[ci], slot) == SLOT_W_OK);
                const firmware_header_t *h = hdr_of(slot);
                assert(h->state == SLOT_STATE_TRIAL && h->tries == 0xFF);                      // état imposé, pas celui de l'image
                assert(memcmp(fl + slot_flash_offset(slot) + 256, img + 256, sizes[si]) == 0); // corps identique
                assert(memcmp(h->magic, FIRMWARE_MAGIC, FIRMWARE_MAGIC_LEN) == 0 && h->crc32 == ((firmware_header_t *)img)->crc32);
                for (uint32_t i = 0; i < FIRMWARE_FLASH_SIZE; i++) assert(fl[slot_flash_offset(1 - slot) + i] == 0xA5);
                boot_plan_t p = plan_now();                          // le bootloader choisirait bien ce slot, à l'essai
                assert(p.boot == slot && p.count_try == slot);
                free(img);
            }
        }
    }

    // Mauvais fichier : refusé AVANT tout effacement (l'ancien contenu du slot reste intact)
    memset(fl, 0x00, FLASH_SIZE);
    memset(fl + slot_flash_offset(1), 0xA5, FIRMWARE_FLASH_SIZE);
    uint8_t *img = make_image(20000, 1);
    uint8_t *junk = malloc(20256); memset(junk, 0x5A, 20256);
    erases = programs = 0;
    assert(send(junk, 20256, 20256, 256, 1) == SLOT_W_MAGIC);
    assert(erases == 0 && programs == 0 && fl[slot_flash_offset(1)] == 0xA5);
    assert(send(img, 20256, 20255, 256, 1) == SLOT_W_LENGTH && erases == 0);             // annonce incohérente avec l'en-tête : refusée avant d'effacer
    assert(send(img, 20256, 20300, 256, 1) == SLOT_W_LENGTH && erases == 0);
    uint8_t *img2 = realloc(make_image(20100, 2), 20356 + 100);                          // annonce cohérente (20356), mais 100 octets de trop envoyés
    assert(send(img2, 20456, 20356, 256, 1) == SLOT_W_OVERFLOW);
    assert(send(img, 10000, 20256, 256, 1) == SLOT_W_INCOMPLETE);                        // flux interrompu avant la fin
    assert(erases > 0 && hdr_of(1)->state != SLOT_STATE_TRIAL && plan_now().boot == -1); // le slot a été touché mais reste invalide
    free(img2);
    ((firmware_header_t *)img)->firmware_size = 19999;                                   // en-tête incohérent avec la taille annoncée
    memset(fl + slot_flash_offset(1), 0xA5, FIRMWARE_FLASH_SIZE);
    erases = 0;
    assert(send(img, 20256, 20256, 256, 1) == SLOT_W_LENGTH && erases == 0);
    free(img); free(junk);

    // Tailles annoncées hors limites, slot invalide, appel hors séquence
    assert(slot_writer_begin(&W, &ops, 1, 256) == SLOT_W_SIZE);
    assert(slot_writer_begin(&W, &ops, 1, 0) == SLOT_W_SIZE);
    assert(slot_writer_begin(&W, &ops, 1, FIRMWARE_FLASH_SIZE + 1) == SLOT_W_SIZE);
    assert(slot_writer_begin(&W, &ops, 2, 5000) == SLOT_W_STATE && slot_writer_begin(&W, &ops, -1, 5000) == SLOT_W_STATE);
    W.started = false;
    assert(slot_writer_write(&W, (const uint8_t *)"x", 1) == SLOT_W_STATE && slot_writer_end(&W) == SLOT_W_STATE);

    // Corps corrompu à l'écriture (bit qui ne se programme pas) : CRC faux, slot invalide, rien de lançable
    memset(fl, 0xFF, FLASH_SIZE);
    img = make_image(30000, 9);
    assert(slot_writer_begin(&W, &ops, 0, 30256) == SLOT_W_OK);
    for (uint32_t o = 0; o < 30256; o += 256) assert(slot_writer_write(&W, img + o, (30256 - o < 256) ? 30256 - o : 256) == SLOT_W_OK);
    fl[slot_flash_offset(0) + 256 + 12345] ^= 0x10;                                      // la flash « se corrompt » avant la vérification
    assert(slot_writer_end(&W) == SLOT_W_CRC);
    assert(hdr_of(0)->state == 0xFF && plan_now().boot == -1);                           // en-tête jamais écrit
    // Interrompu en cours de route (coupure de courant) : idem
    assert(slot_writer_begin(&W, &ops, 0, 30256) == SLOT_W_OK);
    assert(slot_writer_write(&W, img, 10000) == SLOT_W_OK);
    assert(hdr_of(0)->state == 0xFF && plan_now().boot == -1);
    free(img);

    puts("test_slot_writer OK");
    return 0;
}
