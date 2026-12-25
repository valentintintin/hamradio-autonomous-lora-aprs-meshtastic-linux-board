# Répéteur autonome APRS / MeshCore

Répéteur radio amateur solaire installé **en montagne, inaccessible des mois**. Une carte figée, un reboot en boucle,
une radio sourde, une tension mal lue ou un relais dans le mauvais état imposent un déplacement sur site.
Toute modification se juge à cette aune : robustesse d'abord, et le moins de code possible.

## Dépôt

| Dossier | Contenu |
|---|---|
| `rp2040-lora-aprs/` | Firmware (PlatformIO, C++). L'essentiel du travail. |
| `web/` | Pages PHP d'affichage de la télémétrie. Géré par l'utilisateur : ne pas auditer ni modifier sans demande. |
| `dashboard/` | Tableau de bord (BeagleBone et serveur maison) : C (civetweb, cJSON, SQLite) + une page ; aussi la ligne de commande de `cycle.sh`. `README.md`, `test.py`. |
| `bootloader/` | Bootloader double slot (RP2040) avec essai et retour automatique : OTA série, README détaillé. Figé : jamais mis à jour à distance. |
| `scripts/` | Outils PC : dump EEPROM en CSV, port série, caméras, `lora_tester/` (firmware du RP2040-LoRa Waveshare : écoute/émission LoRa 433, image des 4 relais), `radio_probe/` (sonde sans émission des radios 433 et 868 de la carte : détection + plancher de bruit), `cpu_probe/` (durée d'une annonce MeshCore et courant à 133, 96 et 48 MHz, sur le Waveshare). |
| `bbb-linux/` | Image Buildroot (BR2_EXTERNAL) de la BeagleBone Black : cycle horaire télémétrie/images/WebP, `dashboard` (CLI USB de la carte et page web). Voir son README. |
| `docs/` | Schémas (`SCH_*.pdf`), spec APRS (`APRS101.PDF`), format de télémétrie, manuel MPPT. |

Bibliothèque sœur : `/home/valentin/Documents/Projets/SimpleLibAprs` (décodage/encodage APRS, ses propres tests :
`pio test -e native` dans ce dépôt).

## Matériel

RP2040 (Pico W, arduino-pico) avec FreeRTOS SMP sur 2 cœurs.
- Radio 433 MHz : SX1268 (E22-400M33S, ~2 W). APRS LoRa, réception FSK de la station météo WH65B.
- Radio 868 MHz : SX1262 (E22-900M30S, ~1 W). Répéteur MeshCore.
- Bus I2C `Wire` (`i2c_bus`, broches 4/5, 3,3 V) : EEPROM M24M01 (128 Ko), RTC RX8025T, INA3221 (0x42, shunts 33 mΩ),
  carte MPPT MakerPower, BME280.
- Bus I2C `Wire1` (`i2c_bus1`, broches 26/27, 5 V via BSS138) : TCA9555 0x20 (relais bistables : bit pair = set,
  bit impair = reset), TCA9546A 0x70 (non utilisé).
- Ethernet W5500 sur le SPI de la radio 433 (GP8 CS, GP3 INT, GP2 RST ; `docs/CARTES.md` §8), pile TCP/IP dans la puce.
- UART `Serial1` : Victron VE.Direct (parseur maison `include/hal/chargers/VeDirectParser.h`).
- Brochages et synoptique des cartes : `docs/CARTES.md`.

## Firmware : `rp2040-lora-aprs/`

| Dossier | Rôle |
|---|---|
| `src/main.cpp` | `setup()` : étapes `boot*` (watchdog nourri entre chaque, `BOOT_STEP`) |
| `src/core/` | Boot, reboot propre, auto-réparation (`SelfHeal`, `RadioHealth`) |
| `src/tasks/` | Une tâche FreeRTOS par fichier (`task_*.cpp`) |
| `src/radio/`, `include/radio/` | Travaux de la radio 433 (image, météo FSK, OTA radio) et enveloppe RadioLib des deux radios |
| `src/radio/aprs/`, `include/radio/aprs/` | Moteur APRS, dispatcher, balises, dédoublonnage |
| `src/mesh/`, `include/mesh/` | Intégration MeshCore (`MeshcoreRepeater`) |
| `src/cli/` | `CommandHandler` : CLI série, aussi appelée par APRS et MeshCore ; ses commandes par thème dans `Command*.cpp` |
| `src/net/`, `include/net/` | Ethernet : telnet (23), HTTP (80), page web ; tout tourne dans la tâche cli |
| `src/config/`, `include/config/` | `Settings` (struct), `SettingsRegistry` (clés `set`/`get`, bornes) |
| `include/hal/`, `src/hal/` | Pilotes : EEPROM et historiques circulaires, relais, GPIO, chargeurs, capteurs, I2C |
| `variant/` | Câblage de la carte réelle (instances, radios, RTC) |
| `lib/` | `MeshCore` (sous-module git), `FineOffsetWH65B`, `mpptChg`, `Rx8025tRtc` |
| `native_sim/`, `variant_native/` | Simulateur PC (stubs matériels, faux monde `SimWorld`). Doit compiler, n'est pas la cible. |
| `test/` | Tests unitaires Unity (un dossier `test_<zone>_<sujet>` par binaire) |

### Tâches et règles de concurrence
Tâches : `mesh`, `aprs`, `sensors` (mesures, puis relais et énergie), `cli`, `wdt`. Une tâche par radio, et personne
d'autre n'y touche ; ne pas ajouter de tâche pour un travail périodique : une fonction `xxxUpdate()` appelée à chaque tour.
- **Radio 433** : tâche `aprs` seulement (APRS, balises, météo FSK, image, OTA radio : `include/radio/Radio433Jobs.h`).
  Les autres tâches déposent une demande : `AprsDispatcher::send()`, `requestReconfig()`, `imageRequestSend()`.
  Une fin de paquet FSK s'attend avec `waitRadio433Irq()`, jamais avec une notification seule (`send()` notifie aussi).
- **SPI0** (radio 433 et W5500) : chaque transaction passe par `spi433Lock()` (`variant/Spi433Bus.h`), seul verrou à
  tenir hors de la tâche `aprs` (W5500).
- **Radio 868 / MeshCore** : la boucle MeshCore n'est **pas** thread-safe. Toute action dessus s'exécute dans la tâche
  mesh (`meshRunCommand()`, `requestChannelReload()`), jamais depuis une autre tâche.
- **I2C** : tout accès passe par `I2CBus::lock()`, y compris dans les pilotes de lib (RTC encapsulée).
- **Watchdog logiciel** : chaque tâche appelle `heartbeat(HB_x)` ; seuils dans `task_watchdog.cpp`. Une attente longue
  utilise `sleepWithHeartbeat()`. Toute nouvelle attente ou commande lente doit rester sous son seuil.
- **Watchdog matériel** : 8 s, armé en tête de `setup()`, nourri seulement si toutes les tâches sont vivantes.
  Plus de 5 reboots watchdog consécutifs : une tâche bloquée ne redémarre la carte qu'une heure après le boot,
  jusqu'à 5 min saines ; un blocage dans `setup()` réessaie sans fin.
- **Registres scratch** (`include/core/ScratchRegisters.h`) : survivent à un reset à chaud, pas à une coupure.
  Utilisés pour le compteur de reboots, l'état des relais et le compteur d'auto-réparation. pico-sdk réserve 4 à 7.

### Règles C++ embarqué
Le code doit rester lisible par un développeur qui n'est expert ni en C++ ni en embarqué : suivre ce que fait déjà
le reste du firmware, sans tournure savante.
- **Aucune allocation après le boot** : pas de `new`, `malloc`, `std::unique_ptr`/`shared_ptr` en fonctionnement
  (la fragmentation du tas plante la carte au bout de semaines). Seule exception : un `new` unique au boot pour créer
  un objet de pilote (`target.cpp`, `M24M01Hal::begin`). Les tampons sont membres de classe ou `static`.
- **Pile** : piles de tâche de 2048 mots (`tasks.h`). Pas de tableau local de plus de ~256 octets : membre ou `static`.
- **Tampon `static` partagé** : dire en commentaire qui le protège (mutex, ou « appelé seulement sous le verrou de
  X »). `volatile` n'est pas un verrou : `__atomic_*` ou mutex FreeRTOS (`LockGuard`).
- **Pas de STL ni de `String` Arduino** (`std::string`, `vector`, `map`, `function`) : `char buf[N]` + `snprintf`.
  Pas d'exceptions, pas de RTTI. Pour écrire dans un tampon via `Print`, utiliser `StringPrint`.
- **Toujours borner** : `snprintf`/`strncpy`/`strtok_r`, jamais `sprintf`/`strcpy`/`strcat`/`strtok`. Tailles fixes
  en `#define`/`constexpr`, `static_assert` dès qu'une taille dépend d'une autre.
- **Classe ou fonction** : une classe quand il y a un état ou du matériel (pilotes `hal/`, managers, moteurs) ;
  fonctions libres pour un calcul pur, testable sans matériel (`ImageFsk`, `SettingsCodec`). Une interface `virtual`
  seulement pour substituer une implémentation (matériel réel / simulateur / test).
- **Aucune lambda** : une fonction `static` nommée, avec ses paramètres explicites (aussi pour un callback :
  `void (*beat)()` reçoit `beatCli`, pas `[] { ... }`).
- **Templates permis** quand ils évitent de recopier la même logique pour plusieurs types (ex. `EepromRing<Record>`) :
  un ou deux paramètres simples, pas de métaprogrammation (`enable_if`, `constexpr if` en cascade, traits).
  Pas de surcharge d'opérateur.
- **Erreurs** : chaque retour (`bool`, nombre d'octets écrits/lus) est vérifié ; une erreur se journalise
  (`LOG_W`/`LOG_E`) et laisse l'état précédent intact (écrire à côté puis renommer, CRC sur l'EEPROM).
- **Aucun `#ifdef` carte/simulateur** (la macro `NATIVE_BUILD` n'existe plus) : tout le code de `src/` et `include/`
  est le même sur la carte et dans les tests. Ce qui diffère vit dans un fichier remplacé par `platformio.ini` :
  `variant/` ↔ `variant_native/` (constantes et fonctions de la cible : `target.h`, `targetCommand`),
  pilote réel ↔ `native_sim/sim/*Sim.cpp`, en-tête de lib ↔ `native_sim/compat/`.

### Radios activables
`aprs.enabled` (radio 433 : tâche aprs) et `mesh.enabled` (radio 868 : tâche mesh), défaut
`true`, effet au reboot. Énergie, relais (coupure sous-tension), capteurs, historiques et watchdog tournent toujours.
`eth.enabled` (W5500, IP fixe `eth.ip/mask/gw`), défaut `false`, effet au reboot ; `eth on/off` met le PHY en veille.
Les commandes qui ont besoin d'une radio désactivée répondent qu'elle est désactivée. (Anciennement `system.mode`.)

### Mémoire EEPROM (M24M01, 128 Ko)
`[0, 3072)` réglages (même texte que `/settings.txt`, en-tête + CRC32) · `[3072, 5632)` copie de secours MeshCore (identité, prefs, régions :
`include/hal/eeprom/MeshcoreBackup.h`) · `[5632, 114688)` historique de télémétrie (4956 records) · `[114688, 131072)`
journal d'événements. Les codes d'événements (`EventCode`) ne se renumérotent jamais (ajouter à la fin). Toute nouvelle
zone : `static_assert` contre les chevauchements, et indiquer combien d'historique elle coûte. Un changement d'adresse
ou de capacité d'un anneau le remet à zéro proprement (en-tête invalide).
La copie MeshCore est mise à jour par `MeshcoreRepeater` (surcharge de `savePrefs`, `saveRegions`, `saveIdentity`,
`formatFileSystem`), toujours dans la tâche mesh, et restaurée au boot avant le chargement par MeshCore si le
fichier manque dans LittleFS.

## Commandes (depuis `rp2040-lora-aprs/`)

```sh
./verifier.sh                        # avant un commit : tous les tests, firmware slot 0, simulateur, en parallèle
./verifier.sh test_cli_commands      # un seul test, pendant le travail
pio run -e rp2040_lora_dual          # firmware
pio run -e native                    # simulateur PC
pio run -e rp2040_lora_dual_slot1    # même code lié pour le slot 1 : seulement pour une `ota` depuis le slot 0
pio test -e native_test              # tous les tests unitaires
pio test -e native_test -f 'test_aprs_*'   # un sous-ensemble
```
Flash : jamais `pio run -t upload` (les slots n'ont pas de boot2). Premier flash : `bootloader/ab_slot/tools/full_image.py`
puis `picotool load -o 0x10000000`. Ensuite `ota` série (`bootloader/ab_slot/tools/ota_send.py`) avec le `.bin` du slot inactif ;
le slot est confirmé après 5 min saines (`task_watchdog.cpp`), sinon retour auto sur l'ancien.
Plusieurs builds en parallèle : préfixer par `PLATFORMIO_BUILD_DIR=<dossier propre>` pour éviter les collisions.

## Règles de travail

- **L'utilisateur garde le contrôle du code** :
  - Avant de coder un sujet nouveau, expliquer en quelques lignes le problème, les fichiers touchés et le risque, puis attendre son accord.
  - Un seul sujet à la fois. Montrer le diff et attendre son accord avant de commiter, sauf s'il demande d'enchaîner.
    S'il ne comprend pas un diff, simplifier le code.
  - Un défaut trouvé en route se corrige toujours, sans attendre d'accord : commit à part, et le dire dans la réponse.
  - Un déplacement de code se commite seul, sans changement de comportement.
  - Il fait lui-même les essais au banc : lui préparer la liste (`TESTS_CARTE.md`) avec le résultat attendu.
- **Avant chaque commit** : `./verifier.sh` passe. Pendant le travail, seulement les tests concernés.
- **Commits** : un commit par correction, message en français `Zone : résumé court`, puis 2 à 5 lignes (problème,
  scénario concret, correctif). Toujours `git commit -m "..." -- <fichiers>` : l'utilisateur garde parfois des
  fichiers indexés qui ne doivent pas partir dans un commit. Ne pas pousser sans demande.
- **Tests** : toute correction ou fonction testable sans matériel reçoit un test. Un bug trouvé mais pas encore corrigé
  s'écrit avec le comportement correct, désactivé par `TEST_IGNORE_MESSAGE("BUG: ...")`.
- **Documentation à tenir à jour** :
  - `rp2040-lora-aprs/TESTS_UNITAIRES.md` : chaque test unitaire, son but et le résultat attendu. Ajouter, modifier
    ou retirer la ligne dans le même commit que le test.
  - `rp2040-lora-aprs/TESTS_CARTE.md` : reste à faire et plan de tests physiques sur la carte. Ajouter les tests
    sur carte de toute fonction nouvelle ou modifiée.
- Réglages : texte `clé valeur` (clés du registre, valeurs différentes du défaut) dans LittleFS et en EEPROM, lisible
  par l'ancien comme le nouveau firmware. Ne jamais réutiliser une clé avec un autre sens ou une autre unité : en créer une.
- Commentaires courts, en français, sur le pourquoi.

## Choix de l'utilisateur (ne pas remettre en cause)

- Pas de sécurité sur les commandes distantes : toutes les commandes passent par APRS et MeshCore sans mot de passe,
  telnet et HTTP aussi, sauf `dfu` (refusée hors USB : à distance, la carte resterait dans le bootloader jusqu'à une
  coupure). Le mot de passe
  admin MeshCore reste par défaut.
- Le watchdog de la carte MPPT n'est pas utilisé (réservé à autre chose). Les méthodes restent dans `MpptChargerHal`.
- Relais : la sous-tension coupe, l'hystérésis ne rallume que ce que la sous-tension a coupé. Un relais éteint
  volontairement ne se rallume jamais seul. État au démarrage à froid : `relay.N.boot_on`.
- Auto-réparation par paliers : réparer la partie en panne (déblocage I2C à chaud, réinitialisation radio) avant
  de rebooter. Le reboot est le dernier recours, limité à 3 consécutifs. Pas de reboot quotidien « préventif ».
- Ne pas auditer `native_sim/`, `variant_native/`, ni le PHP.
