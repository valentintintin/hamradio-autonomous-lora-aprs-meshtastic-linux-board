#include <AbSlot.h>
#include <new>
#include <stdlib.h>
#include <string.h>
#include "hardware/flash.h"

// Mêmes règles que LittleFS dans arduino-pico : autre cœur arrêté pendant l'accès flash, interruptions
// coupées sauf sous FreeRTOS (qui s'en charge).
static inline void ab_flash_erase(uint32_t off, size_t n) {
#ifndef __FREERTOS
    noInterrupts();
#endif
    rp2040.idleOtherCore();
    flash_range_erase(off, n);
    rp2040.resumeOtherCore();
#ifndef __FREERTOS
    interrupts();
#endif
}
static inline void ab_flash_program(uint32_t off, const uint8_t *buf, size_t n) {
#ifndef __FREERTOS
    noInterrupts();
#endif
    rp2040.idleOtherCore();
    flash_range_program(off, buf, n);
    rp2040.resumeOtherCore();
#ifndef __FREERTOS
    interrupts();
#endif
}
#define AB_CUSTOM_FLASH_OPS
#include "slot_ctl.h"
#include "slot_writer.h"

namespace AbSlot {

static void opErase(uint32_t off) { ab_flash_erase(off, SLOT_SECTOR_SIZE); }
static void opProgram(uint32_t off, const uint8_t *page) { ab_flash_program(off, page, FLASH_PAGE_SIZE); }
static const uint8_t *opRead(uint32_t off) { return FLASH_PTR(off); }
static const slot_flash_ops_t kOps = { opErase, opProgram, opRead };

static const firmware_header_t *header(int slot) {
    return (const firmware_header_t *)FLASH_PTR(slot_flash_offset(slot));
}

int current() { return slot_current(); }

const char *stateName(int slot) {
    if (slot < 0 || slot >= FIRMWARE_SLOT_COUNT) return "?";
    const firmware_header_t *h = header(slot);
    if (memcmp(h->magic, FIRMWARE_MAGIC, FIRMWARE_MAGIC_LEN) != 0) return "VIDE";
    switch (h->state) {
        case SLOT_STATE_OK: return "OK";
        case SLOT_STATE_TRIAL: return "TRIAL";
        default: return "INVALID";
    }
}

void printStatus(Print &out) {
    const int s = current();
    if (s < 0) {
        out.println("slot : hors bootloader (image lancée directement)");
        return;
    }
    out.printf("slot %d %s", s, stateName(s));
    if (header(s)->state == SLOT_STATE_TRIAL) out.printf(" (essai %d/%d)", trial_used(header(s)->tries), TRIAL_MAX);
    out.printf(" ; autre slot : %s\n", stateName(1 - s));
}

bool confirm() {
    const int s = current();
    if (s < 0) return false;
    if (header(s)->state == SLOT_STATE_OK) return true;
    return slot_confirm(s);
}

struct Updater::Impl {
    slot_writer_t w;
};

static bool gActive = false;  // une seule installation à la fois

static const char *message(slot_w_err_t e) {
    switch (e) {
        case SLOT_W_OK: return "";
        case SLOT_W_STATE: return "séquence invalide";
        case SLOT_W_SIZE: return "taille hors limites";
        case SLOT_W_OVERFLOW: return "plus d'octets que annoncé";
        case SLOT_W_INCOMPLETE: return "image incomplète";
        case SLOT_W_MAGIC: return "ce n'est pas une image de slot";
        case SLOT_W_LENGTH: return "taille annoncée != taille de l'en-tête";
        case SLOT_W_CRC: return "CRC32 faux après écriture";
        case SLOT_W_VERIFY: return "relecture de l'en-tête fausse";
    }
    return "?";
}

bool Updater::begin(uint32_t totalSize) {
    if (_w || gActive) { _error = "installation déjà en cours"; return false; }
    const int cur = current();
    if (cur < 0) { _error = "hors bootloader"; return false; }
    if (header(cur)->state != SLOT_STATE_OK) { _error = "slot courant non confirmé"; return false; }
    _w = new (std::nothrow) Impl;
    if (!_w) { _error = "mémoire insuffisante"; return false; }
    const slot_w_err_t e = slot_writer_begin(&_w->w, &kOps, 1 - cur, totalSize);
    if (e != SLOT_W_OK) { _error = message(e); delete _w; _w = nullptr; return false; }
    gActive = true;
    return true;
}

bool Updater::write(const uint8_t *data, uint32_t len) {
    if (!_w) { _error = "séquence invalide"; return false; }
    const slot_w_err_t e = slot_writer_write(&_w->w, data, len);
    if (e == SLOT_W_OK) return true;
    _error = message(e);
    abort();
    return false;
}

bool Updater::end() {
    if (!_w) { _error = "séquence invalide"; return false; }
    const slot_w_err_t e = slot_writer_end(&_w->w);
    _error = message(e);
    abort();
    return e == SLOT_W_OK;
}

void Updater::abort() {
    if (!_w) return;
    delete _w;
    _w = nullptr;
    gActive = false;
}

uint32_t Updater::received() const { return _w ? _w->w.received : 0; }

// Après une erreur en cours de flux, l'émetteur continue d'envoyer : on jette ces octets jusqu'à 500 ms de
// silence (30 s au plus), sinon la CLI les lirait comme des commandes.
static void drain(Stream &io, void (*tick)()) {
    const unsigned long start = millis();
    unsigned long last = start;
    while (millis() - last < 500 && millis() - start < 30000) {
        if (tick) tick();
        if (io.available()) {
            while (io.available()) io.read();
            last = millis();
        } else {
            delay(2);
        }
    }
}

bool otaCommand(const char *args, Stream &io, void (*tick)()) {
    while (*args == ' ') args++;
    const int cur = current();
    if (strcmp(args, "info") == 0) {
        if (cur < 0) io.println("slot=- state=- send=-");
        else io.printf("slot=%d state=%s send=%d\n", cur, stateName(cur), 1 - cur);
        return false;
    }

    const uint32_t size = (uint32_t)strtoul(args, nullptr, 10);
    Updater up;
    if (!up.begin(size)) {
        io.printf("ERREUR: %s\n", up.error());
        return false;
    }
    io.println("OK");

    static uint8_t buf[256];
    uint32_t got = 0;
    unsigned long last = millis();
    while (got < size) {
        if (tick) tick();
        size_t avail = io.available();
        if (avail == 0) {
            if (millis() - last > 10000) {
                io.println("ERREUR: timeout (10 s sans donnée)");
                return false;
            }
            delay(2);
            continue;
        }
        size_t n = io.readBytes(buf, min(avail, min(sizeof buf, (size_t)(size - got))));
        if (!up.write(buf, n)) {
            io.printf("ERREUR: %s\n", up.error());
            drain(io, tick);
            return false;
        }
        got += n;
        last = millis();
    }
    if (!up.end()) {
        io.printf("ERREUR: %s\n", up.error());
        drain(io, tick);
        return false;
    }
    io.println("OTA OK");
    return true;
}

}  // namespace AbSlot
