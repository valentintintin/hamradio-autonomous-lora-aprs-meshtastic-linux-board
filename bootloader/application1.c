#include <stdio.h>
#include "pico/stdlib.h"
#include "flash.h"

__attribute__((section(".firmware_header")))
const firmware_header_t firmware_header = {
    .magic = FIRMWARE_MAGIC,
    .state = SLOT_STATE_OK,
    .firmware_size = 0,
    .crc32 = 0,         // posé par l'écrivain
    .tries = 0xFF
};

void main(void) {
    stdio_init_all();
    while (!stdio_usb_connected()) sleep_ms(10);
    printf("\n=== Application 1 (slot 0, confirmée) ===\n");
    while (1) sleep_ms(500);
}
