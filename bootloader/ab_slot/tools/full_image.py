#!/usr/bin/env python3
"""Assemble l'image de flash initiale : bootloader + slot 0, slot 1 vide, pour un flash sans OTA.

    full_image.py pico_bootloader.bin firmware_slot0.bin -o full.bin
    picotool load -v -o 0x10000000 full.bin      # en BOOTSEL, puis : picotool reboot

L'image couvre aussi le 1er secteur du slot 1 (effacé) : le slot 1 est ainsi garanti vide.
"""
import argparse
import os
import re

HERE = os.path.dirname(os.path.realpath(__file__))
text = open(os.path.join(HERE, "..", "include", "flash.h")).read()
defs = dict(re.findall(r"^#define\s+(\w+)\s+(.+?)\s*(?://.*)?$", text, re.M))


def val(name):
    expr = re.sub(r"\b[A-Z_][A-Z0-9_]*\b", lambda m: str(val(m.group())) if m.group() in defs else m.group(), defs[name])
    return eval(expr, {})  # noqa: S307


SLOT0, SLOT1 = val("FIRMWARE_SLOT0_FLASH_OFFSET"), val("FIRMWARE_SLOT1_FLASH_OFFSET")

ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
ap.add_argument("bootloader")
ap.add_argument("slot0")
ap.add_argument("-o", "--out", default="full.bin")
a = ap.parse_args()

bl, app = open(a.bootloader, "rb").read(), open(a.slot0, "rb").read()
if len(bl) > SLOT0:
    raise SystemExit("bootloader trop gros pour sa région (%d > %d)" % (len(bl), SLOT0))
if len(app) > SLOT1 - SLOT0:
    raise SystemExit("image trop grosse pour le slot 0 (%d > %d)" % (len(app), SLOT1 - SLOT0))
if app[:13] != b"inki_firmware":
    raise SystemExit("slot0 : pas une image de slot (en-tête absent)")
img = bytearray(b"\xff" * (SLOT1 + 0x1000))
img[: len(bl)] = bl
img[SLOT0 : SLOT0 + len(app)] = app
open(a.out, "wb").write(img)
print("%s : %d octets (bootloader %d, slot 0 %d, slot 1 vide)" % (a.out, len(img), len(bl), len(app)))
