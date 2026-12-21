#pragma once
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#define FIRMWARE_MAGIC "inki_firmware"
#define FIRMWARE_MAGIC_LEN (sizeof(FIRMWARE_MAGIC) - 1)
_Static_assert(FIRMWARE_MAGIC_LEN == 13, "FIRMWARE_MAGIC_LEN mismatch");

/*
 * RP2040 Flash Memory Map (2 MB = 0x200000)
 * ┌──────────────┬──────────────────────┬────────────┬──────────────────────────────────────┐
 * │   Address    │       Region         │   Size     │              Description             │
 * ├──────────────┼──────────────────────┼────────────┼──────────────────────────────────────┤
 * │ 0x000000     │ Bootloader           │  64 KB     │ boot2 (256 B) + bootloader           │
 * │ 0x010000     │ Firmware Slot 0      │ 768 KB     │ FIRMWARE_FLASH_SIZE = 0xC0000        │
 * │ 0x0D0000     │ Firmware Slot 1      │ 768 KB     │ FIRMWARE_FLASH_SIZE = 0xC0000        │
 * │ 0x190000     │ Données (LittleFS…)  │ 448 KB     │ jamais touché par le bootloader      │
 * │ 0x200000     │ Flash End            │            │                                      │
 * └──────────────┴──────────────────────┴────────────┴──────────────────────────────────────┘
 *
 * Les offsets des slots doivent rester identiques dans application{1,2}_memmap.ld et flash.sh.
 * Un slot doit être un multiple de 4 Ko : effacer le premier secteur d'un slot ne doit jamais
 * entamer le slot précédent (le découpage d'origine, 0xEB800, ne l'était pas).
 */

#define BOOTLOADER_FLASH_OFFSET           0x000000
#define FIRMWARE_SLOT_COUNT               2
#define FIRMWARE_FLASH_SIZE               0xC0000
#define FIRMWARE_SLOT0_FLASH_OFFSET       0x010000
#define FIRMWARE_SLOT1_FLASH_OFFSET       (FIRMWARE_SLOT0_FLASH_OFFSET + FIRMWARE_FLASH_SIZE)
#define DATA_FLASH_OFFSET                 (FIRMWARE_SLOT1_FLASH_OFFSET + FIRMWARE_FLASH_SIZE)
#define VECTOR_TABLE_OFFSET               0x100  // les 256 premiers octets du slot = firmware_header_t, puis la table des vecteurs ; pas de boot2

#ifndef FLASH_PAGE_SIZE
#define FLASH_PAGE_SIZE                   256
#endif

_Static_assert(FIRMWARE_FLASH_SIZE % 0x1000 == 0, "un slot doit être un multiple de 4 Ko (secteur)");
_Static_assert(FIRMWARE_SLOT0_FLASH_OFFSET % 0x1000 == 0, "slot 0 non aligné sur un secteur");
_Static_assert(DATA_FLASH_OFFSET <= 0x200000, "layout hors de la flash 2 Mo");

#define FLASH_PTR(offset)          ((const uint8_t *)(XIP_BASE + (offset)))

static inline uint32_t slot_flash_offset(int slot) {
    return FIRMWARE_SLOT0_FLASH_OFFSET + (uint32_t)slot * FIRMWARE_FLASH_SIZE;
}

// Slot qui contient cet offset de flash (depuis le début de la flash), -1 s'il est hors des slots.
static inline int slot_of_offset(uint32_t off) {
    if (off < FIRMWARE_SLOT0_FLASH_OFFSET || off >= DATA_FLASH_OFFSET) return -1;
    return (int)((off - FIRMWARE_SLOT0_FLASH_OFFSET) / FIRMWARE_FLASH_SIZE);
}

/*
 * États d'un slot. Ne font que perdre des bits (1 -> 0) : une transition ne demande donc
 * qu'une reprogrammation de page, jamais d'effacement. 0xFF (flash effacée) = pas un état valide.
 *   TRIAL  -> OK       : l'app se juge saine (slot_confirm)
 *   TRIAL  -> INVALID  : essais épuisés (bootloader)
 *   OK     -> INVALID  : un autre slot vient d'être confirmé
 */
#define SLOT_STATE_INVALID 0x00
#define SLOT_STATE_OK      0x01
#define SLOT_STATE_TRIAL   0x03

// Seul le bootloader et l'écrivain lisent ce header ; la version du firmware est celle de l'app, pas ici.
typedef struct __attribute__((packed)) {
    char magic[13];             // "inki_firmware"
    uint8_t state;              // SLOT_STATE_*
    uint8_t tries;              // compteur d'essais : 0xFF au départ, décalé d'un bit à gauche à chaque boot en essai
    uint32_t firmware_size;     // taille des données, vérifiée par l'écrivain avant de poser l'en-tête
    uint32_t crc32;             // CRC32 des données, idem (le bootloader ne le relit pas au boot)
    uint8_t reserved[233];
} firmware_header_t;
_Static_assert(sizeof(firmware_header_t) == 256, "Firmware header must be exactly 256 bytes");
_Static_assert(offsetof(firmware_header_t, firmware_size) == 15 && offsetof(firmware_header_t, crc32) == 19,
               "offsets attendus par patch_header.py");
