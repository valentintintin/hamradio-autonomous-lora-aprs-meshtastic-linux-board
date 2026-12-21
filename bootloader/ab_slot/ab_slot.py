"""Intégration PlatformIO du bootloader double slot (arduino-pico, RP2040).

Dans platformio.ini, un env par slot, chacun en 2 lignes :

    [env:app_slot0]
    extends = env:mon_env_actuel
    extra_scripts = post:../chemin/vers/pico_bootloader/ab_slot/ab_slot.py
    custom_ab_slot = 0

    [env:app_slot1]
    extends = env:app_slot0
    custom_ab_slot = 1

Le script : lie l'image à l'adresse du slot (linker script dérivé de celui du core, sans boot2 ni stub OTA),
place l'en-tête de 256 octets en tête, compile la bibliothèque AbSlot dans le projet (#include <AbSlot.h>
suffit, pas de lib_deps), et pose firmware_size/crc32 dans firmware.bin après le build.
La disposition de la flash vient de include/flash.h (une seule source de vérité).
"""
Import("env", "projenv")  # noqa: F821  (fournis par PlatformIO ; projenv = environnement des sources de src/)
import os
import re
import subprocess
import sys

# __file__ n'existe pas dans un script PlatformIO : on retrouve notre chemin dans la liste des extra_scripts.
_me = [p for p in env.GetExtraScripts("post") if os.path.basename(str(p)) == "ab_slot.py"]  # noqa: F821
HERE = os.path.dirname(os.path.realpath(str(_me[0])))
XIP = 0x10000000
FLASH_END = 0x200000


def layout():
    """Lit les constantes de flash.h (expressions simples sur les autres constantes)."""
    text = open(os.path.join(HERE, "include", "flash.h")).read()
    defs = dict(re.findall(r"^#define\s+(\w+)\s+(.+?)\s*(?://.*)?$", text, re.M))

    def val(name):
        expr = re.sub(r"\b[A-Z_][A-Z0-9_]*\b", lambda m: str(val(m.group())) if m.group() in defs else m.group(), defs[name])
        return eval(expr, {})  # noqa: S307  (fichier du dépôt, expressions arithmétiques)

    return val("FIRMWARE_SLOT0_FLASH_OFFSET"), val("FIRMWARE_FLASH_SIZE"), val("FIRMWARE_SLOT_COUNT"), val("DATA_FLASH_OFFSET")


slot0, size, count, data = layout()
slot = int(env.GetProjectOption("custom_ab_slot", "-1"))  # noqa: F821
if not 0 <= slot < count:
    env.Exit("ab_slot : définir custom_ab_slot = 0 ou 1 dans l'env")  # noqa: F821
origin = slot0 + slot * size
print("AB slot %d : flash 0x%06x..0x%06x (%d Ko), données dès 0x%06x" % (slot, origin, origin + size, size // 1024, data))


def make_ld(target, source, env):
    """Transforme sur place le linker script généré par le core : région = le slot, plus de boot2/OTA, en-tête en tête."""
    path = str(target[0])
    s = open(path).read()

    s, n = re.subn(r"FLASH\(rx\)\s*:\s*ORIGIN\s*=\s*0x10000000,\s*LENGTH\s*=\s*[^\n]+",
                   "FLASH(rx) : ORIGIN = 0x%x, LENGTH = %d" % (XIP + origin, size), s)
    assert n == 1, "ab_slot : région FLASH introuvable dans le linker script du core (version du core changée ?)"

    # boot2 est celui du bootloader ; le stub OTA du core et sa table de partition n'ont pas lieu d'être ici.
    s, n = re.subn(r"\.boot2\s*:\s*\{.*?\.partition\s*:\s*\{.*?\}\s*>\s*FLASH",
                   "/DISCARD/ : { *(.boot2) *(.OTA) }", s, flags=re.S)
    assert n == 1, "ab_slot : sections .boot2/.ota/.partition introuvables (version du core changée ?)"

    s, n = re.subn(r"(\.flash_begin\s*:\s*\{)",
                   ".firmware_header : {\n        KEEP(*(.firmware_header))\n    } > FLASH\n\n    \\1", s, count=1)
    assert n == 1, "ab_slot : .flash_begin introuvable"

    # Données (EEPROM émulée puis LittleFS) : imposées par flash.h, pas par filesystem_size.
    for name, addr in (("_EEPROM_start", data), ("_FS_start", data + 0x1000), ("_FS_end", FLASH_END)):
        s, n = re.subn(r"PROVIDE\s*\(\s*%s\s*=\s*[^)]+\)" % name, "PROVIDE ( %s = 0x%x )" % (name, XIP + addr), s)
        assert n == 1, "ab_slot : %s introuvable" % name
    open(path, "w").write(s)


# Le core génère $BUILD_DIR/memmap_default.ld puis le passe à l'éditeur de liens : on le transforme juste après.
env.AddPostAction(os.path.join("$BUILD_DIR", "memmap_default.ld"),  # noqa: F821
                  env.Action(make_ld, "AB slot : linker script du slot %d" % slot))  # noqa: F821

for e in (env, projenv):  # noqa: F821
    e.Append(CPPPATH=[os.path.join(HERE, "include")])
# Bibliothèque statique avant celles du core (elle en dépend) ; -u garde l'en-tête, que rien ne référence.
env.Prepend(LIBS=[env.BuildLibrary(os.path.join("$BUILD_DIR", "ab_slot"), os.path.join(HERE, "src"))])  # noqa: F821
env.Append(LINKFLAGS=["-Wl,-u,firmware_header"])  # noqa: F821


def patch(target, source, env):
    subprocess.check_call([sys.executable, os.path.join(HERE, "tools", "patch_header.py"), str(target[0])])


env.AddPostAction(os.path.join("$BUILD_DIR", "${PROGNAME}.bin"),  # noqa: F821
                  env.Action(patch, "AB slot : firmware_size et crc32 dans l'en-tête"))  # noqa: F821
