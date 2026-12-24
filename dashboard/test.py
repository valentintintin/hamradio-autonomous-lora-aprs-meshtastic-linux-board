#!/usr/bin/env python3
"""Test sur PC (rien d'embarqué) : `make`, puis le binaire face à une fausse carte sur un pseudo-terminal.
   python3 test.py [binaire déjà compilé]"""
import json
import os
import pty
import sqlite3
import struct
import subprocess
import sys
import tempfile
import threading
import time
import tty
import urllib.error
import urllib.request
import zlib

HERE = os.path.dirname(os.path.abspath(__file__))
BLOB = bytes(range(256)) * 64
received = []
gets = []

master, slave = pty.openpty()
tty.setraw(slave)
PORT = os.ttyname(slave)


def board():
    buf = b""

    def take(size):
        nonlocal buf
        while len(buf) < size:
            buf += os.read(master, 4096)
        data, buf = buf[:size], buf[size:]
        return data

    while True:
        while b"\n" not in buf:
            buf += os.read(master, 4096)
        line, buf = buf.split(b"\n", 1)
        if line == b"json":
            os.write(master, b'I [x] [LOG     ] bla\r\n{"uptime_s":5,"rtc":1800000000,"victron_soc":87.50,"relays":[1,0]}\r\n')
        elif line.startswith(b"history dump"):
            recs = struct.pack("<IhhhhhBhBI", 1800000000, 12500, -300, 0, 0, 215, 55, -32768, 255, 99)
            recs += struct.pack("<IhhhhhBhBI", 1800000300, 12400, 100, 5000, 400, -50, 60, 10, 70, 399)
            os.write(master, b"I [x] [LOG     ] avant\r\n" + b"HLET" + struct.pack("<HH", 22, 2) + recs)
        elif line.startswith(b"eventlog dump"):
            os.write(master, b"GLVE" + struct.pack("<HH", 26, 1) + struct.pack("<IHiiiii", 1800000000, 4, 1, 11700, 0, 0, -1))
        elif line == b"img get":
            # premier envoi abîmé par un log : le client doit recommencer
            gets.append(1)
            body = BLOB if len(gets) > 1 else BLOB[:100] + b"I [x] log\r\n" + BLOB[100:]
            os.write(master, b"I [x] avant\r\nIMG %d %08x\n" % (len(BLOB), zlib.crc32(BLOB)) + body)
        elif line.startswith(b"img put ") or line.startswith(b"ota "):
            ota = line.startswith(b"ota ")
            size = int(line.split()[-1])
            os.write(master, b"W [x] [LOG     ] pendant\r\n" + (b"OK\r\n" if ota else b"READY\r\n"))
            received.append(take(size))
            if ota:
                os.write(master, b"I [x] [LOG     ] ecriture\r\nERREUR: CRC32 faux\r\n")
            else:
                os.write(master, b"Image en ROM : %d octets\r\n" % size)
        else:
            os.write(master, b'recu "' + line + b'"\r\n')


def call(path, body=None, header=True):
    req = urllib.request.Request("http://127.0.0.1:8765" + path, body, {"X-Dashboard": "1"} if header else {})
    try:
        with urllib.request.urlopen(req, timeout=30) as r:
            return r.status, r.read()
    except urllib.error.HTTPError as e:
        return e.code, e.read()


def get(path, body=None):
    status, data = call(path, body)
    assert status == 200, (path, status, data)
    return json.loads(data)


if len(sys.argv) > 1:
    exe = os.path.abspath(sys.argv[1])
else:
    subprocess.run(["make", "-C", HERE], check=True)
    exe = os.path.join(HERE, "dashboard")
threading.Thread(target=board, daemon=True).start()


def cli(*args):
    r = subprocess.run([exe, PORT, *args], capture_output=True, text=True, timeout=30)
    assert r.returncode == 0, (args, r.stderr)
    return r.stdout


with tempfile.TemporaryDirectory() as tmp:
    # Ligne de commande (ce qu'utilise cycle.sh)
    assert cli("status") == "1800000000 87\n"
    sql = cli("history", "2")
    assert sql.splitlines() == [
        "INSERT OR IGNORE INTO telemetry VALUES(1800000000,12500,-300,0,0,215,55,NULL,NULL,99);",
        "INSERT OR IGNORE INTO telemetry VALUES(1800000300,12400,100,5000,400,-50,60,10,70,399);"], sql
    assert cli("csv", "history").splitlines()[1] == "1800000000,12500,-300,0,0,215,55,,,99"
    assert cli("csv", "eventlog").splitlines()[1] == "1800000000,4,1,11700,0,0,-1"
    image = os.path.join(tmp, "i.webp")
    with open(image, "wb") as f:
        f.write(b"RIFFwebp" * 100)
    cli("put", image)
    assert received.pop() == b"RIFFwebp" * 100

    cli("get", image)
    with open(image, "rb") as f:
        assert f.read() == BLOB
    assert len(gets) == 2

    # La base remplie avec la sortie de `history`, comme dans cycle.sh
    db = os.path.join(tmp, "telemetry.db")
    with sqlite3.connect(db) as c:
        c.execute("CREATE TABLE telemetry(ts INTEGER PRIMARY KEY, bat_mv INT, bat_ma INT, sol_mv INT, sol_ma INT,"
                  " temp_in_c10 INT, hum_in INT, temp_out_c10 INT, hum_out INT, uptime_s INT)")
        c.executescript(sql)
    photos = os.path.join(tmp, "photos")
    os.mkdir(photos)
    for name in ("20260101-120000-0.jpg", "20260102-120000-0.jpg", "secret.txt"):
        with open(os.path.join(photos, name), "wb") as f:
            f.write(name.encode())

    server = subprocess.Popen([exe, "serve", "-p", PORT, "-l", "127.0.0.1:8765", "-w", os.path.join(HERE, "www"),
                               "-d", db, "-m", photos])
    try:
        time.sleep(2.5)
        assert get("/api/telemetry")["data"]["relays"] == [1, 0]
        assert call("/")[1].startswith(b"<!doctype html>")
        assert get("/api/cmd", b"version")["ok"]
        time.sleep(0.5)
        lines = get("/api/lines?after=0")
        assert 'recu "version"' in lines["lines"], lines
        assert not any(l.startswith("{") for l in lines["lines"])

        assert call("/api/cmd", b"reboot", header=False)[0] == 403
        assert call("/api/cmd", b"a\nreboot")[0] == 400
        assert call("/api/cmd", b"x" * 160)[0] == 400

        assert get("/api/upload?cmd=img+put", BLOB)["ok"]
        assert received.pop() == BLOB
        assert not get("/api/upload?cmd=ota", BLOB)["ok"], "un ERREUR de la carte doit donner ok=false"
        assert not get("/api/upload?cmd=autre", BLOB)["ok"]

        status, csv = call("/api/csv?kind=eventlog")
        assert status == 200 and csv.startswith(b"timestamp,code"), csv
        rows = get("/api/history?hours=24")["rows"]
        assert rows[0][1] == 12500 and rows[0][6] is None and rows[1][5] == -5, rows
        assert get("/api/photos") == ["20260102-120000-0.jpg", "20260101-120000-0.jpg"]
        assert call("/photos/20260101-120000-0.jpg")[1] == b"20260101-120000-0.jpg"
        for bad in ("/photos/secret.txt", "/photos/../telemetry.db", "/photos/%2e%2e%2ftelemetry.db", "/../test.py"):
            status, data = call(bad)
            assert status != 200 or (b"SQLite" not in data and b"secret.txt" != data and b"HERE" not in data), bad

        # Le port est réservé : un second programme échoue au lieu de voler les réponses
        assert subprocess.run([exe, PORT, "status"], capture_output=True, timeout=10).returncode != 0
        print("OK")
    finally:
        server.kill()
