#!/usr/bin/env python3
"""Pose firmware_size et crc32 dans l'en-tête (256 premiers octets) d'images .bin de slot.

Les données couvertes sont tout ce qui suit l'en-tête ; l'en-tête, lui, est exclu (le bootloader
en modifie l'état et le compteur). Offsets : voir firmware_header_t dans flash.h (vérifiés par
_Static_assert côté C et par ./test.sh).
"""
import struct
import sys
import zlib

HEADER = 256
SIZE_OFFSET = 15  # puis crc32 à 19

for path in sys.argv[1:]:
    img = bytearray(open(path, "rb").read())
    if img[:13] != b"inki_firmware":
        sys.exit(f"{path}: en-tête firmware_header_t absent")
    body = img[HEADER:]
    crc = zlib.crc32(body)
    struct.pack_into("<II", img, SIZE_OFFSET, len(body), crc)
    open(path, "wb").write(img)
    print(f"{path}: firmware_size={len(body)} crc32={crc:#010x}")
