#!/usr/bin/env python3
"""Envoie une mise à jour par le port série de la carte (commande « ota »).

    ota_send.py --port /dev/ttyACM0 --slot0 .pio/build/app_slot0/firmware.bin --slot1 .pio/build/app_slot1/firmware.bin

La carte indique elle-même dans quel slot elle tourne (« ota info ») ; l'outil choisit le .bin de l'AUTRE slot.
Une fois l'image installée, la carte redémarre dessus à l'essai : elle se confirme d'elle-même si elle est saine,
sinon l'ancienne version reprend toute seule.
"""
import argparse
import sys
import time

import serial

ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
ap.add_argument("--port", required=True)
ap.add_argument("--slot0", required=True, help=".bin lié pour le slot 0")
ap.add_argument("--slot1", required=True, help=".bin lié pour le slot 1")
ap.add_argument("--baud", type=int, default=115200)
a = ap.parse_args()


def readline(s, timeout=10):
    end = time.time() + timeout
    while time.time() < end:
        line = s.readline().decode(errors="replace").strip()
        if line:
            return line
    raise SystemExit("timeout : pas de réponse de la carte")


def reply(s, expected, timeout=10):
    """Attend la réponse à « ota » : les lignes de log qui arrivent entre-temps sont sautées."""
    end = time.time() + timeout
    while True:
        line = readline(s, end - time.time())
        if line == expected or line.startswith("ERREUR"):
            return line


with serial.Serial(a.port, a.baud, timeout=1) as s:
    s.reset_input_buffer()
    s.write(b"ota info\n")
    info = {}
    while "slot" not in info:
        line = readline(s)
        if line.startswith("slot="):
            info = dict(kv.split("=") for kv in line.split())
    if info["send"] == "-":
        raise SystemExit("la carte ne tourne pas dans un slot")
    if info["state"] != "OK":
        raise SystemExit("slot %s en état %s : attendre sa confirmation" % (info["slot"], info["state"]))
    path = a.slot1 if info["send"] == "1" else a.slot0
    data = open(path, "rb").read()
    print("carte : slot %s (%s) -> envoi de %s (%d octets)" % (info["slot"], info["state"], path, len(data)))

    s.write(b"ota %d\n" % len(data))
    line = reply(s, "OK")
    if line != "OK":
        raise SystemExit(line)
    for i in range(0, len(data), 256):
        s.write(data[i : i + 256])
        s.flush()
        print("\r%3d %%" % (100 * min(i + 256, len(data)) // len(data)), end="", file=sys.stderr)
    print(file=sys.stderr)
    line = reply(s, "OTA OK", 60)
    print(line)
    sys.exit(0 if line == "OTA OK" else 1)
