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

## test_mesh_backup (copie EEPROM de l'identité, des prefs et des régions MeshCore)
| Test | But | Résultat attendu |
|---|---|---|
| `test_prefs_max_size_fits_block` | taille maximale de prefs.json (champs au maximum, chaînes échappées, bloc custom plein) | tient dans `MC_BACKUP_PREFS_MAX` (~1083 octets mesurés) |
| `test_regions_max_entries_fit_block` | /regions2 avec 32 entrées | sauvegardé sans le remplissage, restauré octet pour octet |
| `test_roundtrip_after_littlefs_wipe` | LittleFS vidé après une sauvegarde | identité, prefs et régions recréées à l'identique (3 fichiers) |
| `test_littlefs_file_wins_over_eeprom` | fichier présent dans LittleFS | jamais écrasé par la copie ; seuls les absents sont restaurés |
| `test_invalid_crc_is_ignored` | un octet de la copie prefs altéré | ce bloc est ignoré (fichier non recréé), les autres sont restaurés |
| `test_blank_or_invalidated_eeprom_restores_nothing` | EEPROM vierge, puis copie invalidée | 0 fichier restauré |
| `test_no_rewrite_when_unchanged` | sync répétée | 3 blocs écrits la 1re fois, 0 si rien n'a changé, 1 si un seul fichier change |
| `test_missing_or_bad_file_keeps_existing_copy` | fichier absent ou au format invalide | la copie existante est conservée et restaurable |
| `test_layout_has_no_overlap_and_zones_are_independent` | réglages / copie / historique / journal | adresses ordonnées sans chevauchement ; écrire dans une zone n'altère pas les autres (blocs au maximum) |
| `test_old_telemetry_layout_resets_cleanly` | ancien en-tête d'historique à 1024 (5166 records) | l'historique repart proprement à zéro avec la nouvelle capacité, sans erreur |
| `test_meshcore_save_hooks_update_eeprom` | `savePrefs()`, `saveIdentity()`, `saveRegions()` de MeshCore | la copie EEPROM est à jour juste après, sans autre action |
| `test_erase_invalidates_backup` | effacement volontaire (`formatFileSystem`) | la copie est effacée, rien n'est restauré ensuite |

## test_misc_cli
| Test | But | Résultat attendu |
|---|---|---|
| `test_mesh_command_without_mesh_task` | `mesh ver` sans tâche mesh (mesh.enabled=false) | « Radio 868 désactivée (mesh.enabled=false) » |
| `test_image_refused_when_aprs_disabled` | `image <n>` avec aprs.enabled=false | « Radio 433 désactivée », les lignes suivantes restent des commandes (pas lues comme image) |
