# Bootloader double slot avec essai et retour automatique (RP2040)

> Pour un appareil **inaccessible** (répéteur en montagne) : une mise à jour à distance qui plante, se fige ou
> reboote en boucle est abandonnée **toute seule** au profit de l'ancienne version.

Fork de [c0de111/pico_bootloader](https://github.com/c0de111/pico_bootloader) @ `89ffab7` (Apache-2.0).
Le bootloader fait **≈ 7 Ko** (`pico_bootloader.bin` : 7 368 octets) pour ~100 lignes de C.

> **Dans ce dépôt** (`bootloader/`) : `pico_bootloader.bin` est la version compilée et figée (le bootloader ne se met
> pas à jour à distance), prête pour `full_image.py` : pas besoin du pico-sdk pour travailler sur le firmware.
> Le projet `rp2040-lora-aprs` l'utilise via `extra_scripts = post:../bootloader/ab_slot/ab_slot.py`
> (envs `rp2040_lora_dual` = slot 0 et `rp2040_lora_dual_slot1`). Le recompiler : cmake + pico-sdk, voir plus bas.

## Sommaire

1. [Principe en 30 secondes](#principe-en-30-secondes)
2. [Carte de la flash](#carte-de-la-flash)
3. [États d'un slot](#états-dun-slot)
4. [Ce que fait le bootloader au démarrage](#ce-que-fait-le-bootloader-au-démarrage)
5. [Cycle de vie d'une mise à jour](#cycle-de-vie-dune-mise-à-jour)
6. [Que se passe-t-il si… (pannes)](#que-se-passe-t-il-si--pannes)
7. [Procédures](#procédures)
8. [Intégration PlatformIO, API et contrat avec l'application](#intégration-platformio)
9. [Tests et statut de validation](#tests-et-statut-de-validation)
10. [Limitations connues](#limitations-connues)
11. [Fichiers](#fichiers)
12. [Ce qui change par rapport à l'original](#ce-qui-change-par-rapport-à-loriginal)

---

## Principe en 30 secondes

- La flash contient **deux emplacements** (slots) de firmware, A et B (slot 0 et slot 1).
- Une mise à jour s'écrit dans le slot **inactif**, pendant que l'ancien firmware continue de tourner.
- L'en-tête du slot (256 octets) est écrit **en dernier** : tant qu'il n'est pas posé, le slot est invalide.
- Le nouveau firmware démarre **à l'essai** : le bootloader arme un watchdog et compte les démarrages.
- Si l'application juge qu'elle fonctionne, elle **se confirme** (`slot_confirm()`). Sinon, au bout de 3 démarrages
  sans confirmation, le slot est invalidé et l'ancien reprend.
- Aucun effacement de flash pour changer d'état : les états ne font que **perdre des bits** (1 → 0).

## Carte de la flash

2 Mo (`0x200000`) :

```
0x000000 ┌──────────────────────────────┐
         │ boot2 (256 o) + bootloader   │  64 Ko réservés (≈ 7 Ko utilisés)
0x010000 ├──────────────────────────────┤
         │ Slot 0                       │  768 Ko   en-tête (256 o) · vecteurs · code
0x0D0000 ├──────────────────────────────┤
         │ Slot 1                       │  768 Ko
0x190000 ├──────────────────────────────┤
         │ Données applicatives         │  448 Ko   LittleFS… (jamais touché par le bootloader)
0x200000 └──────────────────────────────┘
```

| Région | Offset | Adresse XIP | Taille |
|---|---|---|---|
| Bootloader | `0x000000` | `0x10000000` | 64 Ko |
| Slot 0 | `0x010000` | `0x10010000` | 768 Ko (`0xC0000`) |
| Slot 1 | `0x0D0000` | `0x100D0000` | 768 Ko (`0xC0000`) |
| Données | `0x190000` | `0x10190000` | 448 Ko |

**Un slot est un multiple de 4 Ko** (taille d'un secteur d'effacement) : effacer le premier secteur d'un slot
n'entame jamais le précédent. Le découpage d'origine (`0xEB800`) ne respectait pas cette règle.

Ces valeurs existent à **quatre endroits qui doivent concorder** : `flash.h`, `application1_memmap.ld`,
`application2_memmap.ld` et `flash.sh`. `flash.h` vérifie l'alignement à la compilation (`_Static_assert`).

## États d'un slot

L'en-tête (`firmware_header_t`, exactement 256 octets, au début du slot) :

| Champ | Taille | Rôle |
|---|---|---|
| `magic` | 13 | `"inki_firmware"` : sans lui, le slot est ignoré (flash effacée = `0xFF…`) |
| `state` | 1 | état du slot (tableau ci-dessous) |
| `tries` | 1 | compteur d'essais : `0xFF` au départ, décalé d'un bit à chaque démarrage en essai |
| `firmware_size` | 4 | nombre d'octets de données qui **suivent** l'en-tête (de `+0x100` à `+0x100+size`) |
| `crc32` | 4 | CRC-32 IEEE (celui de zlib) de ces données, **en-tête exclu** |
| `reserved` | 233 | libre (l'en-tête garde 256 o pour aligner la table des vecteurs à `+0x100`) |

| État | Valeur | Sens |
|---|---|---|
| `TRIAL` | `0x03` | nouveau firmware, **à l'essai** |
| `OK` | `0x01` | confirmé par l'application |
| `INVALID` | `0x00` | abandonné |
| *(effacé)* | `0xFF` | pas un état valide : slot vide |

```mermaid
stateDiagram-v2
    [*] --> TRIAL : l'écrivain pose l'en-tête (état 0x03, tries 0xFF)
    TRIAL --> OK : slot_confirm()  (application saine)
    TRIAL --> INVALID : 3 démarrages sans confirmation
    OK --> INVALID : un autre slot vient d'être confirmé
```

Compteur d'essais (un bit effacé par démarrage, donc sans effacement de secteur) :

| Démarrages en essai | `tries` | Essais utilisés |
|---|---|---|
| 0 | `0xFF` | 0 |
| 1 | `0xFE` | 1 |
| 2 | `0xFC` | 2 |
| 3 | `0xF8` | 3 → **épuisé** au démarrage suivant |

## Ce que fait le bootloader au démarrage

```mermaid
flowchart TD
    A[Reset] --> B[Couper le watchdog]
    B --> B2[Slots TRIAL : vérifier le CRC32<br/>corrompu → INVALID]
    B2 --> C{Un slot TRIAL<br/>avec des essais restants ?}
    C -- oui --> D[Avancer son compteur<br/>Armer le watchdog 8 s]
    D --> J[Sauter dans ce slot]
    C -- non --> E{Un slot OK ?}
    E -- oui --> J
    E -- non --> G{Un slot en essai<br/>épuisé ?}
    G -- oui --> H[Dernier recours :<br/>armer le watchdog, le lancer quand même]
    H --> J
    G -- non --> F[Watchdog 1 s :<br/>se relancer en boucle]
```

Détails :
- Le watchdog est **coupé d'emblée** : après un blocage de l'application, il est encore armé et se redéclencherait
  pendant les écritures en flash.
- **CRC32 des slots en essai uniquement** : une image `TRIAL` corrompue (ou dont `firmware_size` est nul ou hors du
  slot) est invalidée **tout de suite**, sans gâcher 3 essais, et n'est **jamais lancée**, même en dernier recours.
  Un slot `OK` n'est pas revérifié : mieux vaut un firmware confirmé qui tourne que rien. Le calcul se fait une fois
  par démarrage en essai (durée estimée ~100 ms pour 650 Ko, non mesurée).
- Les slots TRIAL dont les essais sont épuisés sont **passés à `INVALID`** avant de choisir, sauf s'il n'y a rien
  d'autre à lancer : ce **dernier recours** reste en `TRIAL`, démarre sous watchdog et peut encore se confirmer.
- Si deux slots `OK` coexistent (flash initiale par sonde), le **slot 0** gagne.
- Le slot est choisi par son **état**, jamais par un numéro de version.
- Le watchdog de l'essai dure **8 s**, comme celui de l'application : il couvre un blocage *avant* que l'application
  n'arme le sien.

## Cycle de vie d'une mise à jour

```
  Slot 0 = OK (en service)        Slot 1 = vide
  ───────────────────────────────────────────────────────────────────────────────
  1. L'application reçoit le nouveau firmware (série, radio…)
  2. Elle EFFACE le slot 1 puis écrit toutes les pages SAUF la première
  3. Elle relit le corps en flash et vérifie taille et CRC32 contre l'en-tête reçu, gardé en RAM
     (`slot_body_matches()`)
  4. Elle écrit la 1re page en DERNIER : en-tête state = TRIAL, tries = 0xFF   ← point de non-retour
  5. Reboot
  ───────────────────────────────────────────────────────────────────────────────
  6. Bootloader : slot 1 en essai → CRC32 vérifié, compteur +1, watchdog 8 s, saut
  7a. L'application du slot 1 se juge saine → slot_confirm() :
         · slot 0 → INVALID   (d'abord)
         · slot 1 → OK        (ensuite)
  7b. Sinon (plantage, blocage, reboots) : au 4e démarrage, slot 1 → INVALID, le slot 0 reprend
```

À l'étape 7a, l'ordre est voulu : si le courant saute entre les deux écritures, l'ancien slot est déjà invalide
et le nouveau reste en essai (il redémarre) : on ne se retrouve jamais avec deux slots confirmés.

## Que se passe-t-il si… (pannes)

| Scénario | Résultat |
|---|---|
| Transfert corrompu ou interrompu (étapes 1–3) | L'en-tête n'a pas été écrit : le slot reste invalide, l'ancien firmware continue. |
| Coupure de courant pendant l'écriture du slot | Idem : pas d'en-tête, pas de slot. |
| Coupure pendant l'écriture de l'en-tête (étape 4) | Page partiellement programmée : magic ou état incohérent → slot ignoré (à valider sur carte). |
| Image corrompue malgré tout (bug de l'écrivain, flash défaillante) | Le CRC32 échoue au 1er démarrage : slot invalidé aussitôt, l'ancien firmware reprend, sans consommer les 3 essais. |
| Le nouveau firmware plante et reboote | Chaque démarrage consomme un essai ; au 4e, retour sur l'ancien. |
| Le nouveau firmware se fige | Le watchdog (8 s) le relance, même chemin que ci-dessus. |
| Le nouveau firmware démarre mais ne se confirme jamais | Même chose : retour sur l'ancien après 3 essais. |
| Coupures de courant pendant la phase d'essai | Le compteur est en flash : **chaque démarrage compte**, même un brownout. Trois coupures avant confirmation = retour sur l'ancien (sans gravité : on retente la mise à jour). |
| Coupure entre les deux écritures de `slot_confirm()` | Ancien slot invalide, nouveau toujours en essai : il redémarre et se reconfirme (au pire, dernier recours). |
| Un seul slot, en essai, qui ne se confirme jamais (flash manuelle en `TRIAL`, ancien slot déjà invalidé) | Il continue de démarrer sous watchdog (dernier recours) : on ne se retrouve pas sans firmware. |
| Aucun slot valide (flash vide ou tout `INVALID`) | Le bootloader se relance chaque seconde (une lecture flash ratée peut être passagère). |
| **Bootloader corrompu** | **Non récupérable à distance** (la ROM du RP2040 n'a pas de copie de secours) : déplacement sur site. |

## Procédures

### Construire les exemples du dépôt

```sh
export PICO_SDK_PATH=~/.platformio/packages/framework-picosdk     # ou votre pico-sdk
export PATH=~/.platformio/packages/toolchain-rp2040-earlephilhower/bin:$PATH
./build.sh        # bootloader + 2 applications d'exemple → build/*.bin (en-têtes patchés)
```

`build.sh` appelle `ab_slot/tools/patch_header.py`, qui pose `firmware_size` et `crc32` dans l'en-tête de chaque
image. Pour votre application PlatformIO, c'est le script `ab_slot.py` qui le fait (voir plus bas).

### Test de la logique de décision (sur PC, sans SDK)

```sh
./test.sh         # → "test_boot_logic OK" puis "test_slot_writer OK"
```

### Test sur table : le retour automatique

`application1` (slot 0) est confirmée ; `application2` (slot 1) est en essai et **se fige volontairement**.

```sh
./flash.sh        # SWD : openocd + sonde CMSIS-DAP
```

Sans sonde (BOOTSEL : maintenir le bouton en branchant l'USB) :

```sh
PT=~/.platformio/packages/tool-picotool-rp2040-earlephilhower/picotool
$PT load -v -o 0x10000000 build/pico_bootloader.bin
$PT load -v -o 0x10010000 build/application1.bin
$PT load -v -o 0x100D0000 build/application2.bin
$PT reboot
```

**Attendu** : l'application 2 démarre trois fois (~8 s chacune), puis l'application 1 reste en place, y compris
après une coupure d'alimentation. L'application 1 affiche `Application 1 (slot 0, confirmée)` sur le port série USB.
Variante à essayer aussi : couper l'alimentation pendant les essais, puis vérifier que le compte continue.

> **Notes d'usage constatées sur la carte** : une application Arduino-pico s'énumère en USB `2e8a:f00a` (les exemples
> du SDK en `2e8a:000a`) et son port change de numéro (`ttyACM0`, `ttyACM1`…) à chaque redémarrage ; `ota_send.py`
> doit donc être lancé avec le port courant. Pour passer en BOOTSEL sans bouton : ouvrir le port série à 1200 bauds
> (apps Arduino-pico) ou `picotool … -f` (apps qui exposent l'interface de reset).

### Flasher sans OTA : bootloader + slot 0, slot 1 vide

Le slot 1 doit être **réellement vide**. Plutôt que de charger deux fichiers sur une flash qui contient peut-être
autre chose, `full_image.py` produit une image unique qui couvre aussi le début du slot 1 :

```sh
python3 ab_slot/tools/full_image.py build/pico_bootloader.bin /chemin/.pio/build/app_slot0/firmware.bin -o full.bin
picotool load -v -o 0x10000000 full.bin         # en BOOTSEL
picotool reboot
```

L'image d'une application construite avec `ab_slot.py` a un en-tête en état **`OK`** : elle démarre sans essai ni
watchdog, donc le flash manuel direct fonctionne. (L'écrivain, lui, pose toujours `TRIAL` sur une mise à jour.)

### Mettre à jour ensuite

Depuis le PC, en série (la carte dit elle-même dans quel slot elle tourne et l'outil envoie l'image de l'autre) :

```sh
python3 ab_slot/tools/ota_send.py --port /dev/ttyACM0 \
    --slot0 .pio/build/app_slot0/firmware.bin --slot1 .pio/build/app_slot1/firmware.bin
```

Le bootloader lui-même ne se met à jour qu'à la main, sur site.

## Intégration PlatformIO

Le dossier `ab_slot/` est à la fois une **bibliothèque** et un **script PlatformIO** : le projet n'a ni linker
script, ni boot2, ni en-tête, ni code d'écriture flash à écrire. Il ajoute deux environnements :

```ini
[env:app_slot0]
extends = env:mon_env_actuel
extra_scripts = post:../chemin/vers/pico_bootloader/ab_slot/ab_slot.py
custom_ab_slot = 0

[env:app_slot1]
extends = env:app_slot0
custom_ab_slot = 1
```

```sh
pio run -e app_slot0 -e app_slot1      # produit les deux images
```

Ce que fait `ab_slot.py` :
- **lie l'image à l'adresse du slot** : il transforme le linker script que le core génère (région de flash = le
  slot, plus de boot2 ni de stub OTA du core, en-tête de 256 octets en tête). Si une mise à jour du core change ce
  fichier, le build **échoue avec un message explicite** au lieu de produire une image fausse ;
- **compile la bibliothèque `AbSlot`** dans le projet : `#include <AbSlot.h>` suffit, pas de `lib_deps` ;
- **pose `firmware_size` et `crc32`** dans `firmware.bin` après le build ;
- **impose la zone de données** : EEPROM émulée (4 Ko) puis LittleFS (444 Ko) à partir de `0x190000`,
  indépendamment de `board_build.filesystem_size`. Toute la disposition vient de `ab_slot/include/flash.h`.

À savoir : l'indicateur `Flash: x %` de PlatformIO est calculé sur toute la flash ; la limite réelle est celle du
slot (768 Ko), l'éditeur de liens échoue avec `region FLASH overflowed` si on la dépasse.
`uploadfs` n'est pas pris en charge dans ce layout.

### API applicative : `#include <AbSlot.h>`

| Fonction | Rôle |
|---|---|
| `AbSlot::current()` | Slot qui tourne (`0`/`1`), `-1` hors d'un slot. Déduit de l'adresse du code. |
| `AbSlot::stateName(slot)` | `"OK"`, `"TRIAL"`, `"INVALID"`, `"VIDE"` |
| `AbSlot::printStatus(Print&)` | `slot 0 OK ; autre slot : VIDE` (avec « essai n/3 » en essai), pour la commande de statut |
| `AbSlot::confirm()` | À appeler quand l'application se juge saine : invalide l'ancien slot puis confirme celui-ci. Sans effet si déjà confirmé. |
| `AbSlot::otaCommand(args, io, tick)` | Commande série complète : `info` ou `<taille>` suivi des octets. Retourne `true` si une image est installée (il faut alors redémarrer). |
| `AbSlot::Updater` | `begin(taille)` · `write(données, n)` · `end()` · `abort()` · `error()` : la même installation, par morceaux, pour une source autre que le port série (radio). |

**Comment l'application connaît son slot** : elle le déduit de sa propre adresse (`slot_current()` convertit
`__flash_binary_start`, un symbole du linker script de l'image qui tourne). Aucune constante à saisir, donc rien qui
puisse diverger du linker script. L'utilisateur n'a rien à savoir : la commande de statut affiche le slot, et
`ota info` répond `slot=0 state=OK send=1` (« envoyer l'image du slot 1 ») que l'outil d'envoi exploite.

Brancher la CLI série tient en quelques lignes :

```cpp
} else if (strncmp(cmd, "ota ", 4) == 0) {
  if (AbSlot::otaCommand(cmd + 4, Serial, [] { heartbeat(HB_CLI); })) requestReboot(false, REBOOT_DELAY_LOCAL_MS);
}
// … dans la commande de statut :  AbSlot::printStatus(out);
// … quand l'application se juge saine :  AbSlot::confirm();
```

Garde-fous de l'écrivain (testés sur PC, `test_slot_writer.c`) :
- il **refuse de démarrer si le slot courant n'est pas confirmé** (on effacerait le seul repli) ;
- un fichier qui n'est pas une image de slot, ou dont la taille annoncée ne colle pas à l'en-tête, est refusé
  **avant tout effacement** ;
- le secteur est effacé au fil de l'eau (≈ 45 ms, sous le seuil du watchdog) ; l'en-tête n'est écrit qu'à la fin,
  après relecture du corps en flash et vérification du CRC32 ;
- timeout de 10 s sans donnée : l'installation est abandonnée, le slot reste invalide, l'ancien firmware continue ;
- après une erreur en cours de flux, les octets que l'émetteur continue d'envoyer sont **jetés** (500 ms de silence),
  sinon la CLI les lirait comme des commandes.

### Contrat avec l'application (ce qui reste au projet)

1. Les deux environnements ci-dessus, et le branchement de la CLI.
2. **Appeler `AbSlot::confirm()`** au bon moment (radios initialisées, N minutes stables…). Pas avant : une
   confirmation trop précoce valide un firmware à moitié cassé.
3. **Nourrir un watchdog tant que le slot est en essai.** Le bootloader arme un watchdog de 8 s avant de lancer un
   slot `TRIAL` : une application qui ne l'arme pas elle-même ni ne le nourrit (`rp2040.wdt_reset()`) est relancée
   toutes les 8 s, même saine, puis rejetée au 4e démarrage (constaté sur la carte). Un projet qui arme déjà son
   propre watchdog de 8 s (comme ce répéteur) n'a rien à changer. Ne pas le désarmer en essai : c'est lui qui
   transforme un blocage en reboot comptabilisé (`AbSlot::stateName(AbSlot::current())` = `"TRIAL"`).
4. **Pas d'autre écriture flash pendant une mise à jour** (sauvegarde de réglages, image SSTV, LittleFS) : les
   accès flash de l'écrivain arrêtent l'autre cœur mais ne se coordonnent pas avec ceux d'une autre tâche.
5. Image **un build par slot** (code non relogeable) : l'outil d'envoi choisit lui-même le bon fichier.

## Tests et statut de validation

| Élément | Statut |
|---|---|
| Logique de décision (10 cas : slot vide, essai, dernier essai, essais épuisés, dernier recours, égalité, magic faux…), compteur sans transition 0→1, `slot_of_offset` aux limites | ✅ testé sur PC (`./test.sh`) |
| CRC-32 : vecteur de référence (`123456789` → `0xCBF43926`), accord Python/C sur les offsets et le CRC, détection d'un octet modifié (corps ou en-tête, y compris corps séparé de l'en-tête comme chez l'écrivain), tailles nulle ou hors slot | ✅ testé sur PC |
| Compilation du bootloader et des 2 applications avec le pico-sdk | ✅ |
| Durée réelle du CRC32 au démarrage (estimée ~100 ms) | ⬜ non mesurée |
| Adresses et en-têtes des images produites (offsets, état, vecteurs) | ✅ vérifiés sur les binaires |
| **Retour automatique sur la carte** (exemples du SDK : appli 1 confirmée, appli 2 en essai et figée) | ✅ appli 1 de retour **24 s** après le reboot (3 essais de 8 s) ; slot 1 relu en flash : `state=0x00`, `tries=0xF8` ; reboot suivant : application revenue en ~0,6 s (l'invalidation persiste) |
| Reprogrammation d'une page déjà écrite (bits 1→0 sans effacement) sur la flash de la carte de test | ✅ états et compteur relus corrects après 3 reprogrammations de la page d'en-tête (autre modèle de flash : à refaire) |
| Coupure d'alimentation pendant les essais / pendant `slot_confirm()` | ⬜ **à tester** |
| Commandes `picotool load -o` | ✅ (`flash.sh` : non exécuté, pas de sonde SWD). `picotool info` plante (segfault, v2.3.0) : utiliser `save`/`load`/`reboot`. |
| **Écrivain de slot** sur flash simulée (règles d'une vraie flash : écriture sur du effacé seulement, bits 1→0) : 10 tailles × 5 tailles de morceaux × 2 slots (octet par octet, secteurs pleins, image maximale), autre slot intact, état imposé à `TRIAL`, relecture du CRC, fichier invalide refusé sans effacement, annonce incohérente, flux interrompu, corps corrompu, et accord avec la décision de boot | ✅ testé sur PC (`test_slot_writer.c`) |
| **Intégration PlatformIO** : projet minimal Arduino-pico, deux slots | ✅ builds OK ; ELF vérifié (en-tête à l'origine du slot, vecteurs à `+0x100`, plus de boot2 ni de stub OTA), `firmware.bin` patché, CRC relu par le code C |
| **Projet réel** (copie, un env par slot, CLI branchée sur `AbSlot::otaCommand`) | ✅ slot 0 compile : 630 492 octets pour un slot de 786 432 (20 % de marge), FS à `0x191000`..`0x200000`. Slot 1 non rebâti sur le projet réel (vérifié sur le projet minimal) |
| **`AbSlot` sur la carte** (projet Arduino-pico minimal avec `__FREERTOS=1`, 2 slots) : bootloader → application PlatformIO ; `printStatus`, `ota info` | ✅ `slot 0 OK ; autre slot : VIDE`, `send=1` |
| **OTA série de bout en bout** (`ota_send.py`, ~350 Ko) | ✅ bonne image → `TRIAL (essai 1/3)` → `confirm` → `slot 1 OK ; autre slot : INVALID`, sans reset ni avant ni après ; **sens inverse** (retour dans le slot 0) ✅ ; **image figée envoyée en OTA** → retour automatique sur l'ancienne en **27 s** ✅ ; **bonne image sans watchdog nourri** → rejetée au 4e démarrage (voir contrat) ✅ ; OTA refusée tant que le slot courant n'est pas confirmé ✅ ; fichier invalide refusé, CLI intacte ✅ |
| Coupure d'alimentation (débranchement) pendant les essais, pendant `slot_confirm()`, pendant l'écriture d'un slot | ⬜ **à tester** |
| Projet réel du répéteur sur la carte (FreeRTOS, tâches, watchdog applicatif), flash par radio | ⬜ non fait |
| `full_image.py` : image initiale (bootloader + slot 0, slot 1 vide) chargée avec `picotool load` | ✅ |

## Limitations connues

- **Échec d'écriture du compteur d'essais** : ignoré (le slot démarrera sans limite). Marqué `shortcut:` dans
  `bootloader.c`, à traiter si le cas se présente.
- **Un slot confirmé n'est pas revérifié** : une corruption de la flash des mois après la confirmation n'est pas
  détectée. Choix volontaire : le bootloader ne peut pas être corrigé à distance, donc il reste court, et refuser de
  lancer le seul firmware confirmé ne laisserait rien à la place.
- **Pas de signature ni d'authentification** de l'image (choix du projet : radioamateur).
- **Le bootloader ne se met pas à jour à distance** (voir le tableau des pannes).

## Fichiers

| Fichier | Rôle |
|---|---|
| `bootloader.c` | Point d'entrée : coupe le watchdog, applique le plan, saute dans le slot |
| `crc32.h` | CRC-32 IEEE par quartets (identique à `zlib.crc32`) |
| `ab_slot/ab_slot.py` | **Script PlatformIO** : linker script du slot, bibliothèque, patch de l'en-tête |
| `ab_slot/include/AbSlot.h`, `ab_slot/src/AbSlot.cpp` | **API applicative** (`confirm`, `printStatus`, `Updater`, `otaCommand`) |
| `ab_slot/src/ab_header.c` | En-tête de 256 octets de l'image applicative |
| `ab_slot/include/flash.h` | Carte de la flash, états, `firmware_header_t` (source unique, lue aussi par `ab_slot.py`) |
| `ab_slot/include/boot_logic.h` | **Décision de boot pure** (sans SDK) : `boot_plan()`, compteur d'essais, CRC d'image |
| `ab_slot/include/slot_writer.h` | **Écrivain de slot pur** (sans SDK), testé sur flash simulée |
| `ab_slot/include/slot_ctl.h` | Écriture des en-têtes : `slot_header_patch()`, `slot_confirm()`, `slot_current()` |
| `ab_slot/include/crc32.h` | CRC-32 IEEE par quartets (identique à `zlib.crc32`) |
| `ab_slot/tools/patch_header.py` | Pose `firmware_size` et `crc32` dans l'en-tête des `.bin` |
| `ab_slot/tools/full_image.py` | Image de flash initiale : bootloader + slot 0, slot 1 vide |
| `ab_slot/tools/ota_send.py` | Envoi d'une mise à jour par le port série (choisit le bon slot) |
| `application{1,2}.c` | Applications d'exemple (1 : confirmée ; 2 : en essai, figée, pour le test) |
| `*_memmap.ld` | Linker scripts (origine et taille de chaque région) |
| `test_boot_logic.c`, `test_slot_writer.c`, `test.sh` | Tests hôte : décision de boot, CRC, écrivain de slot |
| `build.sh`, `flash.sh`, `reset.sh` | Construction et flash par sonde SWD |

## Ce qui change par rapport à l'original

- Choix du slot par **état** et non par version : une build de version ≤ à celle en place n'est plus ignorée en silence.
- **Essai / confirmation / retour automatique**, compteur d'essais en flash, watchdog armé avant le saut.
- **Bibliothèque `AbSlot` et script PlatformIO** : un projet Arduino-pico s'intègre avec deux environnements et quelques appels, sans linker script ni code flash propres.
- **CRC32 vérifié pour les slots en essai** (l'original ne lisait jamais `crc32` ni `firmware_size`).
- **Slots alignés sur un secteur** (l'original entamait la fin du slot 0 en effaçant le slot 1).
- En-tête allégé (`build_date`, `git_version`, `slot` retirés : plus lus par personne).
- Retrait du code propre à l'autre projet : `GATE_PIN 22` (broche de MOSFET d'un afficheur ePaper ; c'est le BUSY
  du SX1262 433 sur la carte du répéteur), parsing de version, traces USB.

## Licence

Apache-2.0 (voir `LICENSE`). Les linker scripts dérivent du Pico SDK (BSD-3-Clause).
Bootloader d'origine : [c0de111/pico_bootloader](https://github.com/c0de111/pico_bootloader).
