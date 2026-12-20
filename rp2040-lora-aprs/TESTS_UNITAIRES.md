# Tests unitaires (`pio test -e native_test`)

Un test par ligne : but et résultat attendu. À tenir à jour dans le même commit que le test.
Ce fichier a été créé pendant le lot « radios activables / sauvegarde MeshCore » : il ne recense pour
l'instant que les tests de ce lot ; les autres tests (un dossier `test/test_<zone>_<sujet>`) restent à y ajouter.

## test_cfg_registry
| Test | But | Résultat attendu |
|---|---|---|
| `test_radio_enable_flags` | clés `aprs.enabled` / `mesh.enabled` | `set` bascule les booléens, valeur invalide refusée, `system.mode` n'existe plus |

## test_cli_commands
| Test | But | Résultat attendu |
|---|---|---|
| `test_set_radio_enable_requires_reboot_message` | prise d'effet au reboot | `set aprs.enabled false` affiche « Reboot requis » ; valeur invalide : pas de message, réglage inchangé |
| `test_image_requires_aprs_enabled` | `image` avec 433 désactivée | « Radio 433 désactivée (aprs.enabled=false) » ; réactivée : usage / « Upload annulé » |
| `test_aprs_commands_refused_when_disabled` | `beacon`, `wx`, `send aprs` avec 433 désactivée | réponse « Radio 433 désactivée » pour chacune |
| `test_dfu_refused_from_radio` | `dfu` reçue par radio | « dfu refusée hors USB », commande traitée, pas de reboot |

## test_misc_sstv
| Test | But | Résultat attendu |
|---|---|---|
| `test_cli_cancel_says_transmission_in_progress` | `image cancel` pendant une émission SSTV | « Émission SSTV en cours » (et non « Upload annulé »), image conservée |

## test_eeprom_ring
| Test | But | Résultat attendu |
|---|---|---|
| `test_telemetry_outside_invalid_records_sentinel` | station extérieure muette (`is_valid` faux) | enregistrement avec température `INT16_MIN` et humidité `0xFF` ; intérieur conservé ; dump CSV avec champs vides |

## test_misc_mesh
| Test | But | Résultat attendu |
|---|---|---|
| `test_time_command_writes_external_rtc` | commande MeshCore `time <epoch>` | « OK - clock set », horloge interne ET RX8025T (simulée) à l'heure reçue |
| `test_time_command_refused_leaves_external_rtc` | `time` dans le passé | pas de « OK - clock set », puce RTC non écrite |
