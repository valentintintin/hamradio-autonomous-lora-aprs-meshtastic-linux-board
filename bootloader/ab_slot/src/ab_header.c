// En-tête de slot (256 octets, au tout début de l'image). firmware_size et crc32 sont posés après le
// build par tools/patch_header.py. L'état OK permet un flash manuel direct ; une mise à jour par
// l'écrivain le remplace par TRIAL.
#include "flash.h"

__attribute__((section(".firmware_header"), used))
const firmware_header_t firmware_header = {
    .magic = FIRMWARE_MAGIC,
    .state = SLOT_STATE_OK,
    .tries = 0xFF,
};
