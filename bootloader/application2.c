#include <stdio.h>
#include "pico/stdlib.h"
#include "flash.h"

__attribute__((section(".firmware_header")))
const firmware_header_t firmware_header = {
    .magic = FIRMWARE_MAGIC,
    .state = SLOT_STATE_TRIAL,
    .firmware_size = 0,
    .crc32 = 0,         // posé par l'écrivain
    .tries = 0xFF
};

// Test du retour automatique : une appli en essai qui ne confirme jamais et se fige.
// Attendu : 3 boots (~8 s chacun, watchdog du bootloader), puis le slot 1 est invalidé et l'appli 1 démarre.
void main(void) {
    while (1) { }
}
