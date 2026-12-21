# Répéteur autonome APRS / MeshCore

Répéteur radio amateur solaire installé **en montagne, inaccessible des mois**. Une carte figée, un reboot en boucle,
une radio sourde, une tension mal lue ou un relais dans le mauvais état imposent un déplacement sur site.
Toute modification se juge à cette aune : robustesse d'abord, et le moins de code possible.

## Dépôt

| Dossier | Contenu |
|---|---|
| `rp2040-lora-aprs/` | Firmware (PlatformIO, C++). L'essentiel du travail. |
| `web/` | Pages PHP d'affichage de la télémétrie. Géré par l'utilisateur : ne pas auditer ni modifier sans demande. |
| `bootloader/` | Bootloader double slot (RP2040) avec essai et retour automatique : OTA série, README détaillé. Figé : jamais mis à jour à distance. |
| `scripts/` | Outils PC : dump EEPROM en CSV, port série, caméras, `lora_tester/` (firmware du RP2040-LoRa Waveshare : écoute/émission LoRa 433, image des 4 relais). |
| `docs/` | Schémas (`SCH_*.pdf`), spec APRS (`APRS101.PDF`), format de télémétrie, manuel MPPT. |

Bibliothèque sœur : `/home/valentin/Documents/Projets/SimpleLibAprs` (décodage/encodage APRS, ses propres tests :
`pio test -e native` dans ce dépôt).

## Matériel

RP2040 (Pico W, arduino-pico) avec FreeRTOS SMP sur 2 cœurs.
- Radio 433 MHz : SX1262 (E22-400M33S, ~2 W). APRS LoRa, réception FSK de la station météo WH65B, CW.
- Radio 868 MHz : SX1262 (E22-900M30S, ~1 W). Répéteur MeshCore.
- Bus I2C `Wire` (`i2c_bus`, broches 4/5, 3,3 V) : EEPROM M24M01 (128 Ko), RTC RX8025T, INA3221 (0x42, shunts 33 mΩ),
  carte MPPT MakerPower, BME280.
- Bus I2C `Wire1` (`i2c_bus1`, broches 26/27, 5 V via BSS138) : TCA9555 0x20 (relais bistables : bit pair = set,
  bit impair = reset), TCA9546A 0x70 (non utilisé).
- UART `Serial1` : Victron VE.Direct (parseur maison `include/hal/chargers/VeDirectParser.h`).
- Brochages et synoptique des cartes : `docs/CARTES.md`.

## Firmware : `rp2040-lora-aprs/`

| Dossier | Rôle |
|---|---|
| `src/main.cpp` | `setup()` : étapes `boot*` (watchdog nourri entre chaque, `BOOT_STEP`) |
| `src/core/` | Boot, reboot propre, auto-réparation (`SelfHeal`, `RadioHealth`) |
| `src/tasks/` | Une tâche FreeRTOS par fichier (`task_*.cpp`) |
| `src/aprs/`, `include/aprs/` | Moteur APRS, dispatcher radio 433 (verrou, pause), dédoublonnage |
| `src/mesh/`, `include/mesh/` | Intégration MeshCore (`MeshcoreRepeater`) |
| `src/cli/` | `CommandHandler` : CLI série, aussi appelée par APRS et MeshCore |
| `src/config/`, `include/config/` | `Settings` (struct), `SettingsRegistry` (clés `set`/`get`, bornes) |
| `include/hal/`, `src/hal/` | Pilotes : EEPROM et historiques circulaires, relais, GPIO, chargeurs, capteurs, I2C |
| `variant/` | Câblage de la carte réelle (instances, radios, RTC) |
| `lib/` | `MeshCore` (sous-module git), `FineOffsetWH65B`, `mpptChg`, `Rx8025tRtc` |
| `native_sim/`, `variant_native/` | Simulateur PC (stubs matériels, faux monde `SimWorld`). Doit compiler, n'est pas la cible. |
| `test/` | Tests unitaires Unity (un dossier `test_<zone>_<sujet>` par binaire) |

### Tâches et règles de concurrence
Tâches : `mesh`, `aprs`, `beacon`, `weather`, `sensors`, `energy`, `cli`, `wdt`. Plus `fm` (cœur 1, priorité 30, interruptions masquées pendant l'émission, créée à la première émission FM, bloquée au repos).
- **Radio 433** : partagée par APRS, météo (FSK) et la CLI. Tout accès passe par `AprsDispatcher`
  (`_radio_mutex` récursif ; `pause()`/`resume()` pour un usage long ; `loop()` en try-lock).
- **Moteur FM** (`variant/FmEngine.*`, `include/fm/`) : CW (et AFSK) modulent la porteuse du 433 en réécrivant `SetRfFrequency` à 16 kHz.
  Le producteur appelle `pause()`, la radio en `transmitDirect()`, puis `fm_engine.begin()`/`put()`/`finish()` ; entre `begin()` et `finish()` la
  SPI0 appartient au cœur 1 : aucun appel RadioLib. Le moteur coupe lui-même la porteuse (`SetStandby`) à sa sortie.
- **Cœurs et IRQ** : l'activation d'une IRQ (NVIC, GPIO) est propre au cœur qui la demande. Les IRQ GPIO radio (DIO1) sont
  posées par `attachInterrupt()` de RadioLib, dans la tâche qui appelle `begin()`/`pause()`/`resume()`/`switchToLora()` :
  toute tâche qui touche une radio est épinglée sur le cœur 0 (`createRadioTask()` dans `Boot.cpp` : mesh, aprs, weather,
  cli). Le cœur 1 est réservé au moteur FM, qui y masque toutes les interruptions pendant l'émission ; le journal de fin
  d'émission avertit si une IRQ y est pourtant active.
- **Garde flash/FM** (`include/fm/FmFlashGuard.h`, `variant/FmFlashWrap.cpp`) : pendant une émission FM le cœur 1 tourne
  interruptions masquées et ne peut plus être « idlé » ; une écriture flash (LittleFS, AbSlot) qui l'attendrait bloquerait.
  Toute écriture passe par `rp2040.idleOtherCore()`, redirigée (`-Wl,--wrap`) vers la garde : elle attend la fin de
  l'émission (plafond `FM_MAX_EMISSION_MS` = 6 s, sous les 8 s du chien matériel et les 20 s de la tâche CLI), et aucune
  émission ne démarre pendant une écriture. Une tâche qui ne doit jamais attendre (watchdog) ou qui garde le flash
  longtemps (`ota`) prend `fm_flash_guard.tryEnterFlash()` elle-même et renonce/diffère si elle échoue. Une nouvelle
  écriture flash passe par LittleFS/AbSlot (donc par la garde), jamais par `flash_range_*` directement.
- **Radio 868 / MeshCore** : la boucle MeshCore n'est **pas** thread-safe. Toute action dessus s'exécute dans la tâche
  mesh (`meshRunCommand()`, `requestChannelReload()`), jamais depuis une autre tâche.
- **I2C** : tout accès passe par `I2CBus::lock()`, y compris dans les pilotes de lib (RTC encapsulée).
- **Watchdog logiciel** : chaque tâche appelle `heartbeat(HB_x)` ; seuils dans `task_watchdog.cpp`. Une attente longue
  utilise `sleepWithHeartbeat()`. Toute nouvelle attente ou commande lente doit rester sous son seuil.
- **Watchdog matériel** : 8 s, armé en tête de `setup()`, nourri seulement si toutes les tâches sont vivantes.
  Plus de 5 reboots watchdog consécutifs : désarmé, puis réarmé après 5 min saines.
- **Registres scratch** (`include/core/ScratchRegisters.h`) : survivent à un reset à chaud, pas à une coupure.
  Utilisés pour le compteur de reboots, l'état des relais et le compteur d'auto-réparation. pico-sdk réserve 4 à 7.

### Radios activables
`aprs.enabled` (radio 433 : tâches aprs, beacon, weather) et `mesh.enabled` (radio 868 : tâche mesh), défaut
`true`, effet au reboot. Énergie, relais (coupure sous-tension), capteurs, historiques et watchdog tournent toujours.
Les commandes qui ont besoin d'une radio désactivée répondent qu'elle est désactivée. (Anciennement `system.mode`.)

### Mémoire EEPROM (M24M01, 128 Ko)
`[0, 1024)` réglages (copie de LittleFS) · `[1024, 3584)` copie de secours MeshCore (identité, prefs, régions :
`include/hal/eeprom/MeshcoreBackup.h`) · `[3584, 114688)` historique de télémétrie (5049 records) · `[114688, 131072)`
journal d'événements. Les codes d'événements (`EventCode`) ne se renumérotent jamais (ajouter à la fin). Toute nouvelle
zone : `static_assert` contre les chevauchements, et indiquer combien d'historique elle coûte. Un changement d'adresse
ou de capacité d'un anneau le remet à zéro proprement (en-tête invalide).
La copie MeshCore est mise à jour par `MeshcoreRepeater` (surcharge de `savePrefs`, `saveRegions`, `saveIdentity`,
`formatFileSystem`), toujours dans la tâche mesh, et restaurée au boot avant le chargement par MeshCore si le
fichier manque dans LittleFS.

## Commandes (depuis `rp2040-lora-aprs/`)

```sh
pio run -e rp2040_lora_dual          # firmware
pio run -e native                    # simulateur PC
pio run -e rp2040_lora_dual_slot1    # même firmware pour le slot 1 (cible des `ota` depuis le slot 0)
pio test -e native_test              # tous les tests unitaires
pio test -e native_test -f 'test_aprs_*'   # un sous-ensemble
```
Flash : jamais `pio run -t upload` (les slots n'ont pas de boot2). Premier flash : `bootloader/ab_slot/tools/full_image.py`
puis `picotool load -o 0x10000000`. Ensuite `ota` série (`bootloader/ab_slot/tools/ota_send.py`) avec le `.bin` du slot inactif ;
le slot est confirmé après 5 min saines (`task_watchdog.cpp`), sinon retour auto sur l'ancien.
Plusieurs builds en parallèle : préfixer par `PLATFORMIO_BUILD_DIR=<dossier propre>` pour éviter les collisions.

## Règles de travail

- **Avant chaque commit** : les deux builds et `pio test -e native_test` passent.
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
- `SETTINGS_VERSION` : pas besoin de l'incrémenter tant que le projet n'est pas en production.
- Commentaires courts, en français, sur le pourquoi.

## Choix de l'utilisateur (ne pas remettre en cause)

- Pas de sécurité sur les commandes distantes : toutes les commandes passent par APRS et MeshCore sans mot de passe,
  sauf `dfu` (refusée hors USB : à distance, la carte resterait dans le bootloader jusqu'à une coupure). Le mot de passe
  admin MeshCore reste par défaut.
- Le watchdog de la carte MPPT n'est pas utilisé (réservé à autre chose). Les méthodes restent dans `MpptChargerHal`.
- Relais : la sous-tension coupe, l'hystérésis ne rallume que ce que la sous-tension a coupé. Un relais éteint
  volontairement ne se rallume jamais seul. État au démarrage à froid : `relay.N.boot_on`.
- Auto-réparation par paliers : réparer la partie en panne (déblocage I2C à chaud, réinitialisation radio) avant
  de rebooter. Le reboot est le dernier recours, limité à 3 consécutifs. Pas de reboot quotidien « préventif ».
- Ne pas auditer `native_sim/`, `variant_native/`, ni le PHP.
