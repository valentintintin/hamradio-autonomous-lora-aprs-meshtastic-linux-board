#pragma once
// CRC-32 IEEE (celui de zlib/PNG), par quartets : 64 octets de table, ~4x plus rapide que le calcul
// bit à bit. Identique à zlib.crc32() côté PC (patch_header.py).
#include <stddef.h>
#include <stdint.h>

static inline uint32_t crc32_ieee(uint32_t crc, const uint8_t *p, size_t n) {
    static const uint32_t tab[16] = {
        0x00000000, 0x1DB71064, 0x3B6E20C8, 0x26D930AC, 0x76DC4190, 0x6B6B51F4, 0x4DB26158, 0x5005713C,
        0xEDB88320, 0xF00F9344, 0xD6D6A3E8, 0xCB61B38C, 0x9B64C2B0, 0x86D3D2D4, 0xA00AE278, 0xBDBDF21C };
    crc = ~crc;
    while (n--) {
        crc ^= *p++;
        crc = (crc >> 4) ^ tab[crc & 15];
        crc = (crc >> 4) ^ tab[crc & 15];
    }
    return ~crc;
}
