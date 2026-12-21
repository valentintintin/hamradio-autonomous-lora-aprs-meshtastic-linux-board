#!/bin/bash
# Test de la logique de décision et du CRC sur PC (sans SDK ni carte).
set -e
cd "$(dirname "$0")"
gcc -std=c11 -Wall -Wextra -Iab_slot/include -o /tmp/test_boot_logic test_boot_logic.c

# Image factice patchée par patch_header.py : vérifie que le Python et le C s'accordent sur offsets et CRC.
IMG=$(mktemp /tmp/slot_img.XXXXXX)
trap 'rm -f "$IMG"' EXIT
python3 - "$IMG" <<'PY'
import os, sys
open(sys.argv[1], "wb").write(b"inki_firmware" + bytes([3, 0xFF]) + b"\xff" * 241 + os.urandom(3000))
PY
python3 ab_slot/tools/patch_header.py "$IMG" >/dev/null
/tmp/test_boot_logic "$IMG"

gcc -std=c11 -O1 -Wall -Wextra -Iab_slot/include -o /tmp/test_slot_writer test_slot_writer.c
/tmp/test_slot_writer
