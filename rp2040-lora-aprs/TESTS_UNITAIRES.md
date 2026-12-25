# Tests unitaires

Un tableau par dossier `test/test_<zone>_<sujet>` (un binaire Unity chacun), une ligne par fonction de test :
but (ce qu'on vérifie et pourquoi) et résultat attendu.

## Lancer

```sh
pio test -e native_test                      # toute la suite
pio test -e native_test -f test_misc_mesh    # un dossier
pio test -e native_test -f 'test_aprs_*'     # un sous-ensemble
PLATFORMIO_BUILD_DIR=/tmp/build_x pio test -e native_test   # builds en parallèle : dossier de build propre
```

## Mise à jour

Ajouter, modifier ou retirer la ligne d'un test dans le même commit que le test.

## test_aprs_beacon
Balises (`beaconUpdate`), appelées par la tâche aprs.
| Test | But | Résultat attendu |
|---|---|---|
| `test_beacon_does_not_wait_for_engine_lock` | un `history` tient le verrou AprsEngine : la radio ne l'attend pas | retour en moins de 50 ms, rien d'émis ; verrou rendu : la position part une fois |
| `test_boot_params_follow_five_seconds_later` | série du démarrage espacée | rien de plus 4 s après la position, la suite part après 5 s |

## test_aprs_dedup
Anti-doublon du digipeater (`AprsDedup`) : hash d'identité d'une trame et fenêtre de rejet des doublons.

| Test | But | Résultat attendu |
|---|---|---|
| `test_hash_ignores_path` | une copie digipeatée (path réécrit) doit être reconnue comme la même trame | hash identique avec ou sans `F4DIG*`, `WIDE1-1`, `WIDE2-n` |
| `test_hash_source_ssid_matters` | deux stations de SSID différents ne doivent pas se masquer | hash différents pour `F4XYZ`, `F4XYZ-1`, `F4XYZ-2` |
| `test_hash_destination_ssid_ignored` | le SSID de destination ne fait pas partie de l'identité | `APRS-3` et `APRS` donnent le même hash |
| `test_hash_destination_and_content_matter` | destination (hors SSID) et contenu distinguent deux trames | hash différents si `APRS`/`APLRT1` ou `>hi`/`>ho` |
| `test_hash_field_boundaries` | éviter la collision par concaténation sans séparateur (« AB »+« CD » vs « A »+« BCD ») | hash différents |
| `test_fresh_slots_are_not_duplicates` | un `AprsDedup` neuf (slots à zéro) ne doit pas rejeter le hash 0 | `isDuplicate` faux pour 0 et 12345 |
| `test_remember_then_duplicate_within_window` | fenêtre anti-doublon bornée | doublon à t et jusqu'à `APRS_DEDUP_WINDOW_MS - 1`, plus doublon à la fin de la fenêtre ; autre hash jamais doublon |
| `test_hash_zero_after_remember` | le hash 0 mémorisé doit être reconnu (pas de valeur sentinelle) | `isDuplicate(0)` vrai après `remember(0)` |
| `test_eviction_replaces_oldest_when_full` | table pleine : on évince le plus ancien, pas un récent | après un 17e hash, le plus ancien n'est plus doublon, les autres et le nouveau le sont |
| `test_eviction_when_oldest_is_not_first_slot` | la victime est le plus ancien même si le slot 0 est le plus récent | le hash du slot 0 est conservé, le plus ancien (autre slot) est évincé |
| `test_millis_rollover` | la fenêtre survit au rebouclage de `millis()` (32 bits) | doublon 512 ms après le rebouclage, plus doublon après la fenêtre |
| `test_eviction_across_rollover` | le choix du plus ancien reste correct quand les dates franchissent 2^32 | le plus ancien est évincé, le suivant conservé |

## test_aprs_dispatcher
`AprsDispatcher` (radio 433 MHz) avec radio et horloge factices : file TX (priorités, délais, pleine), CAD, timeout TX, réception, pause/resume et calcul des échéances.

| Test | But | Résultat attendu |
|---|---|---|
| `test_send_rejects_empty_and_oversized` | validation de la longueur à l'entrée de la file | longueur 0 refusée ; 255 octets acceptée |
| `test_nominal_tx_counts_and_airtime` | un TX nominal est compté seulement une fois terminé, avec son temps d'antenne | 1 paquet émis, 0 compté avant la fin, puis compteur 1, airtime 40 ms, `onSendFinished` appelé une fois |
| `test_priority_order_regardless_of_insertion` | l'ordre d'émission suit la priorité, pas l'ordre d'insertion | ack, digi, beacon, low |
| `test_same_priority_all_sent` | à priorité égale, aucun paquet n'est perdu | 3 paquets émis |
| `test_delay_holds_packet_back` | un paquet retardé ne part pas avant son délai | rien à 100 et 200 ms, parti après 300 ms |
| `test_delayed_high_priority_does_not_block_ready_low` | un paquet prioritaire mais retardé ne bloque pas un paquet prêt | `beacon-now` part en premier |
| `test_queue_full_then_frees_slot` | file pleine refuse, puis libère une place après un envoi | `APRS_TX_QUEUE_SIZE` acceptés, suivant refusé ; après `loop` un nouveau est accepté, le suivant refusé |
| `test_one_tx_at_a_time` | pas de second TX tant que le premier n'est pas fini | 1 seul paquet démarré tant que `isSendComplete` est faux, 2 ensuite |
| `test_start_send_failure_drops_packet_and_recovers` | échec de `startSend` : le paquet est abandonné sans boucler | rien d'émis ni compté, pas de retry, un paquet suivant part normalement |
| `test_tx_timeout_abandons_without_counting` | TX bloqué : abandon à 1,5 x l'airtime, sans le compter | 0 compté, airtime 0, `onSendFinished` une fois, radio réutilisable ensuite |
| `test_channel_busy_defers_tx` | canal occupé : le TX est différé et retenté après 200 ms | rien d'émis tant que la radio reçoit, émis ensuite, aucun flag d'erreur |
| `test_channel_busy_too_long_forces_tx_and_flags` | canal occupé trop longtemps : émission forcée et signalée | paquet émis après plus de 4 s, `ERR_EVENT_CAD_TIMEOUT` levé puis effaçable par `resetErrFlags` |
| `test_rx_callback_receives_packet_and_counts` | la réception remonte contenu, RSSI, SNR et compteurs | callback appelé une fois avec « incoming », RSSI -77, 1 reçu, airtime RX 108 ms |
| `test_rx_without_callback_is_dropped_safely` | sans callback, pas de plantage | 0 paquet compté |
| `test_radio_stuck_out_of_rx_sets_flag` | radio qui ne revient pas en réception : alerte | pas de flag à 7 s, `ERR_EVENT_STARTRX_TIMEOUT` après 8 s |
| `test_agc_reset_periodic_when_enabled` | reset AGC périodique selon `aprs_agc_reset_interval_s` | pas de reset à 5 s, un reset de plus à 11 s |
| `test_is_sending_until_tx_done` | `isSending` protège l'émission en cours des autres usages de la radio (météo, image, réglages) | faux au repos, vrai pendant le TX, faux une fois fini |
| `test_is_sending_ends_on_stuck_tx` | un TX bloqué ne prive pas la radio de ses autres travaux | faux après 1,5 x l'airtime, paquet non compté |
| `test_restart_radio_reinits_and_delays_health_check` | après un long usage (météo, image, OTA), le contrôle de santé ne juge pas une radio pas encore remise en réception | `begin()` rappelé une fois, prochaine échéance ≥ 1 s |
| `test_reconfig_request_taken_once` | `set radio.aprs.*` : demande consommée une seule fois | faux, puis vrai après deux demandes, puis faux |
| `test_next_action_idle_is_health_check_only` | échéance au repos | entre 5 s et 120 s (contrôle de santé seul) |
| `test_next_action_with_pending_packet` | paquet prêt : réveil immédiat | échéance 0 |
| `test_next_action_delayed_packet` | paquet retardé : réveil à son échéance | environ 400 ms (+/- 5) |
| `test_next_action_picks_earliest_of_several` | plusieurs paquets retardés : le plus proche gagne | environ 250 ms (+/- 5) |
| `test_next_action_while_tx_in_progress_is_expiry` | pendant un TX : échéance = expiration du TX | entre 1 et 160 ms ; après abandon, plus de 5 s |
| `test_next_action_waits_for_busy_channel_retry` | canal occupé : prochain essai du CAD | environ 200 ms (+/- 5) |
| `test_next_action_interference_threshold_forces_fast_polling` | seuil d'interférence actif : sondage rapide | environ 50 ms |
| `test_next_action_agc_deadline` | l'échéance tient compte du prochain reset AGC | au plus 10 s |

## test_aprs_engine
Moteur APRS (`AprsEngine`) : digipeater, trames malformées, messages et ACK, third-party, requêtes, émissions (position, statut, météo, télémétrie) et statut sur changement. Chaque test utilise un moteur neuf ; l'émission réelle passe par le dispatcher et la radio simulée.

| Test | But | Résultat attendu |
|---|---|---|
| `test_digipeat_wide2_2` | digipeat d'un WIDE2-2 | 1 trame émise : path avec `F4ABC-1*` inséré, `WIDE2-1` restant, corps inchangé |
| `test_digipeat_wide1_1_consumed` | WIDE1-1 est consommé | 1 trame avec `F4ABC-1*`, sans `WIDE1-1` |
| `test_digipeat_disabled` | digipeater désactivé dans les réglages | aucune émission |
| `test_digipeat_hops_exhausted` | `WIDE2-0` : plus de saut | aucune émission |
| `test_digipeat_empty_path` | trame sans path | aucune émission |
| `test_digipeat_all_hops_used` | tous les éléments déjà marqués utilisés | aucune émission |
| `test_digipeat_not_our_alias` | trame routée nommément via un autre digi | aucune émission |
| `test_digipeat_explicit_our_callsign` | trame adressée à notre indicatif dans le path | 1 trame avec `F4ABC-1*` |
| `test_digipeat_duplicate_dropped` | même trame reçue deux fois | une seule retransmission |
| `test_digipeat_duplicate_ignores_path` | la même trame arrivée par un autre chemin reste un doublon | une seule retransmission |
| `test_digipeat_different_content_not_duplicate` | deux contenus différents ne sont pas des doublons | 2 retransmissions |
| `test_digipeat_own_source_ignored` | nos propres trames (casse comprise) revenant par un autre digi | aucune émission, callback de trame non appelé |
| `test_digipeat_other_ssid_is_other_station` | autre SSID du même indicatif = autre station | 1 retransmission |
| `test_frame_callback_called_for_foreign_frames` | le callback de trame reçoit les trames d'autrui | appelé une fois avec la source `F4XYZ` |
| `test_digipeat_priority_below_ack` | l'ACK passe avant un digipeat en attente | 2 trames, l'ACK en premier |
| `test_malformed_frames_ignored` | en-têtes LoRa-APRS invalides, trames vides ou sans séparateur | aucune émission, aucun message remonté, pas de plantage |
| `test_oversized_frame_does_not_overflow` | trame de 255 octets | pas de débordement ; toute trame émise reste dans `APRS_MAX_PACKET_SIZE` |
| `test_rx_buffer_not_nul_terminated` | buffer radio sans NUL final | lecture limitée à la longueur reçue : 1 trame remontée |
| `test_message_for_us_acked_and_dispatched` | message pour nous avec numéro | message remonté (source, texte) et `ack123` émis vers l'expéditeur |
| `test_message_duplicate_acked_and_dispatched_once` | même message reçu en direct puis par un digipeater | 1 message remonté et 1 ACK ; un nouveau numéro ou un autre SSID est traité normalement |
| `test_message_ack_5_chars` | numéro de message de 5 caractères | `ack12345` émis |
| `test_message_without_id_no_ack` | message sans numéro | remonté, aucun ACK |
| `test_message_destination_case_insensitive` | destinataire en minuscules | remonté et acquitté |
| `test_message_other_ssid_not_for_us` | même indicatif, autre SSID | non remonté, jamais acquitté |
| `test_message_for_other_not_acked_but_digipeated` | message pour un tiers | non remonté, non acquitté, digipeaté intact |
| `test_message_for_us_not_digipeated` | un message pour nous est consommé | remonté, aucune retransmission malgré WIDE restant |
| `test_ack_and_rej_received_not_dispatched` | réception d'`ack`/`rej` | rien remonté, pas d'ACK d'un ACK |
| `test_message_empty_body_not_dispatched` | message au corps vide | non remonté |
| `test_message_no_callback_still_acks` | sans callback enregistré | l'ACK part quand même |
| `test_message_from_ssid_source_ack_addressed_with_ssid` | expéditeur avec SSID | ACK adressé à `F4XYZ-7` |
| `test_third_party_digipeats_outer_envelope` | trame third-party `}` | digipeatée avec l'enveloppe externe conservée et la trame interne intacte |
| `test_third_party_inner_path_ignored` | le path intérieur ne déclenche pas de digipeat | aucune émission si l'extérieur est épuisé |
| `test_third_party_message_for_us_acked` | message pour nous encapsulé | remonté avec la source intérieure et ACK émis |
| `test_third_party_own_inner_source_ignored` | notre trame réinjectée par une passerelle | aucune émission |
| `test_query_directed_ping_replies_trace_and_consumed` | `?PING?` adressé, reçu via `WIDE2-2` | 1 message `F4ABC-1>APRS,WIDE2-2` au demandeur, pas de digipeat |
| `test_query_directed_aprst_replies_trace` | `?APRST` adressé, chemin `F4AAA*,WIDE2-1` | message avec ce chemin |
| `test_query_directed_to_other_digipeated_no_reply` | `?PING?` pour un autre | digipeaté, sans `PONG` |
| `test_query_general_ping_no_reply` | `?PING?` général | aucun `PONG` |
| `test_query_general_never_answered` | `?APRS?`, `?WX?`, `?IGATE?` généraux | aucune émission, météo non appelée |
| `test_query_directed_aprs_not_rate_limited` | `?APRS?` adressée : pas d'anti-flood | 2 réponses pour 2 requêtes |
| `test_query_directed_wx_sends_weather` | `?WX?` adressée | callback météo appelé, 1 trame contenant `t068` |
| `test_query_aprsd_lists_direct_stations_only` | `?APRSD` adressée après une trame directe et une trame via digipeater (`*`) | 1 message `Directs=F4AAA`, sans F4BBB |
| `test_query_aprsd_nobody_heard_silent` | `?APRSD` sans station entendue | aucune réponse |
| `test_query_aprsh_counts_per_hour` | `?APRSH F4AAA` après 3 trames de F4AAA | `F4AAA HEARD: 3 . . . . . . .` |
| `test_query_aprsh_sends_position_object_when_known` | `?APRSH F4AAA` après une position de F4AAA | message `HEARD` puis objet `;F4AAA    *` |
| `test_query_aprsh_unknown_station_silent` | `?APRSH` d'une station jamais entendue | aucune réponse |
| `test_query_aprss_sends_status` | `?APRSS` adressée, statut `ON` | 1 trame statut `>ON` |
| `test_query_unsupported_directed_consumed_silently` | requête inconnue adressée à nous | aucune émission, pas de digipeat |
| `test_send_position_content` | contenu de la position émise | trame décodable : source, destination, lat/lon, symbole, altitude et commentaire corrects |
| `test_send_position_null_comment` | commentaire nul | émission réussie |
| `test_send_status` | envoi de statut | 1 trame `>OK` |
| `test_send_raw_rejects_empty` | `sendRaw` refuse nul et vide | faux, faux, puis vrai pour `>raw` : 1 trame |
| `test_send_message_with_ack_request` | message avec et sans numéro | `{42` présent pour le premier, aucun `{` pour le second |
| `test_send_message_long_is_truncated_not_dropped` | message de 300 caractères | 1 trame tronquée sous `APRS_MAX_PACKET_SIZE` |
| `test_send_ack` | envoi d'ACK | `::F4XYZ-3  :ack99` |
| `test_send_weather_uses_callback_no_position` | rapport météo via le callback | 1 trame sans position, avec `t068` et `h55` |
| `test_send_weather_pressure_only` | rapport avec la seule pression (station muette) | 1 trame, `t...` et `b10060` |
| `test_send_weather_without_callback` | météo sans aucune mesure | échec, rien émis |
| `test_telemetry_sequence_increments` | numéro de séquence de télémétrie | `T#001` puis `T#002` |
| `test_telemetry_uses_telemetry_path` | path dédié à la télémétrie | trame avec `,WIDE2-2:T#` |
| `test_telemetry_params_four_frames_in_order` | paramètres de télémétrie | 4 trames : PARM, UNIT, EQNS, BITS dans cet ordre |
| `test_send_fails_when_queue_full` | file TX pleine | exactement `APRS_TX_QUEUE_SIZE` envois acceptés, le suivant refusé |
| `test_status_no_callback` | statut sans callback | faux |
| `test_status_empty_text_not_sent` | texte de statut vide | faux, rien émis |
| `test_status_first_then_unchanged_then_changed` | statut envoyé seulement s'il change | vrai, faux, vrai (`LOW`), faux ; 2 trames `OK` puis `LOW` |
| `test_status_resent_after_max_interval` | renvoi de sécurité après l'intervalle maximal | vrai, faux, puis vrai après 90 ms avec un intervalle de 60 ms |
| `test_status_interval_shortened_hot` | intervalle raccourci à chaud | faux avec 1 h, vrai dès qu'on passe à 60 ms |
| `test_status_not_lost_when_queue_full` | file pleine au moment du statut | faux ; une fois la file vidée, le statut est retenté (vrai) |

## test_aprs_events
`AprsEventHandler` : routage des messages APRS vers `CommandHandler`, remplissage de la télémétrie, de la météo et du texte de statut batterie.

| Test | But | Résultat attendu |
|---|---|---|
| `test_command_reply_sent_back_to_sender` | une commande reçue répond à l'expéditeur | 1 trame `::F4XYZ-7  :Uptime:` |
| `test_leading_spaces_are_ignored` | espaces avant la commande | commande reconnue, réponse `Uptime` |
| `test_unknown_command_gets_no_reply` | commande inconnue, réponse « Unknown » d'une autre carte, message vide ou d'espaces : pas de boucle entre stations automatiques | rien émis |
| `test_huge_message_does_not_overflow` | message plus long que le buffer interne (128) | pas de débordement, 1 réponse |
| `test_recognized_command_with_empty_reply_sends_nothing` | `help` n'a pas de réponse distante | rien émis |
| `test_reply_length_bounded` | longueur de la réponse à `get` | 1 trame de moins de 200 octets |
| `test_reply_has_no_newline_in_aprs_frame` | pas de saut de ligne dans un message APRS | ni `\n` ni `\r` dans la trame |
| `test_version_reply_whole_and_on_one_line` | `version` par APRS | réponse entière (sous la limite radio), sur une seule ligne |
| `test_telemetry_channels` | contenu des canaux de télémétrie | BattV, tension et courants solaire/batterie, HumP, booléens WiFi/Cam/Pi et nom du projet conformes aux mesures |
| `test_telemetry_encodes_through_engine` | la télémétrie remplie s'encode | encodage `Ok`, trame de moins de 120 octets |
| `test_weather_inside_gives_pressure_only` | station muette : le BME280 (dans le boîtier) ne donne que la pression | pression arrondie (1014), ni température ni humidité, pas de vent ni pluie |
| `test_weather_without_any_sensor` | ni BME280 ni station | aucun champ température, humidité, pression |
| `test_weather_station_without_bme` | station météo seule | température et humidité de la station, pas de pression |
| `test_weather_negative_temperature` | conversion et arrondi d'une température négative | -10 °C donne 14 °F ; -20,5 °C donne -5 °F (arrondi, pas tronqué) |
| `test_weather_outside_overrides_and_converts_units` | la station extérieure prime et ses unités sont converties | 23 °F, 80 %, pression intérieure 1000, vent 270 deg, 22 mph, rafale 44 mph, pluie environ 100 centièmes de pouce |
| `test_status_unknown_without_charger_or_soc` | pas de chargeur ou SOC illisible | `UNK` |
| `test_status_levels_with_hysteresis` | niveaux OK/LOW/CRIT avec hystérésis | seuils 30 et 15, retour à OK à 35, passage direct OK-CRIT et CRIT-OK |
| `test_status_unk_does_not_reset_level` | un `UNK` ne remet pas le niveau à zéro | l'hystérésis CRIT est conservée après un passage par `UNK` |
| `test_status_small_buffer_is_safe` | buffer de sortie minuscule | texte tronqué proprement, NUL final toujours présent |

## test_aprs_image_fsk
Image FSK (`ImageFsk`) : table des débits, découpage en paquets de 255 octets, durée estimée. L'émission elle-même (radio, tâche) ne se teste que sur la carte.

| Test | But | Résultat attendu |
|---|---|---|
| `test_profiles_known_rates` | chaque débit proposé (12, 30, 50, 100, 150, 200, 300 kbit/s) a un profil | profil non nul, `kbps` identique, 0 < déviation < débit |
| `test_profile_unknown_rate_is_null` | un débit hors table est refusé | `nullptr` pour 0, 13 et 301 |
| `test_packet_count` | nombre de paquets de 251 octets de données | 0 (vide ou > 131072 o), 1 pour 1 et 251 o, 2 pour 252 o, 237 pour 59290 o |
| `test_build_packet_header_and_padding` | en-tête `seq`/`total` big-endian, données, complément | octets 0 à 3 = `01 02 03 04`, données recopiées, reste du paquet à 0 |
| `test_build_packet_full_and_oversize` | un bloc de plus de 251 octets est tronqué | 251 octets recopiés, aucun octet écrit au-delà des 255 |
| `test_roundtrip` | réassemblage comme le récepteur SDR | les données par `seq` redonnent l'image d'origine, `seq` et `total` corrects |
| `test_tally_counts_unique_and_rssi` | comptage des trames OTA reçues (`fskRxTallyAdd`) | `total` = 3 ; doublon du paquet 0 compté une fois ; `rssiMin` = pire RSSI (−95) |
| `test_tally_rejects_bad_frames` | trames OTA rejetées | CRC faux (longueur 0), 254 o, `seq` ≥ `total`, `total` > un slot firmware, autre flux (`total` différent) : 5 mauvaises, `rssiMin` reste 0 sans trame valide ; dernier paquet d'un slot plein accepté |
| `test_duration` | durée estimée (paquet 0 doublé, 4 ms d'écart) | 0 si image vide ou débit nul ; 238 × 24 ms à 100 kbit/s pour 59290 o ; plus longue à 12 qu'à 300 kbit/s |

## test_cfg_manager
`SettingsManager` : persistance des réglages en double (LittleFS prioritaire, copie EEPROM de secours), récupération sur corruption et ménagement de l'usure EEPROM.

| Test | But | Résultat attendu |
|---|---|---|
| `test_first_boot_loads_defaults_and_persists_both` | premier démarrage sans aucun fichier | valeurs par défaut chargées, `settings.txt` créé dans LittleFS, `settings.bin` dans l'EEPROM simulée |
| `test_save_then_load_roundtrip` | sauvegarde puis relecture | les valeurs modifiées (indicatif, SF, relais, mesh) sont relues à l'identique |
| `test_littlefs_wins_and_refreshes_eeprom` | LittleFS prioritaire sur une EEPROM obsolète | le chargement renvoie la version LittleFS ; sans LittleFS, la relecture EEPROM donne aussi cette version (EEPROM rafraîchie) |
| `test_eeprom_fallback_recreates_littlefs` | LittleFS perdu (flash reformatée) | réglages restaurés depuis l'EEPROM et fichier LittleFS recréé |
| `test_corrupt_littlefs_falls_back_to_eeprom` | fichier LittleFS corrompu (aucune ligne `clé valeur` valide) | réglages restaurés depuis l'EEPROM |
| `test_eeprom_crc_mismatch_rejected` | copie EEPROM dont un octet du texte est altéré, LittleFS absent | CRC refusé : défauts (`F4HVV-15`, SF 12), pas de réglages faux |
| `test_both_corrupt_gives_defaults` | les deux copies corrompues | défauts chargés (`F4HVV-15`, SF 12) et les deux stockages sont réparés (relecture correcte) |
| `test_without_eeprom` | gestionnaire sans EEPROM | sauvegarde réussie, aucun fichier EEPROM, relecture correcte |
| `test_uninitialized_eeprom_is_ignored` | EEPROM présente mais non initialisée | sauvegarde sans échec, pas de fichier EEPROM, relecture via LittleFS |
| `test_setEeprom_late_binding` | EEPROM associée après coup | avant `setEeprom` rien dans l'EEPROM ; après, la sauvegarde y écrit |
| `test_identical_eeprom_not_rewritten` | usure EEPROM : pas de réécriture d'une copie identique | date du fichier EEPROM inchangée après load + save identiques ; modifiée après un vrai changement |
| `test_every_registry_key_survives_save_load` | tout réglage du registre survit à l'aller-retour | chaque clé relue après `save`/`load` donne la même valeur texte |

## test_cfg_registry
`SettingsRegistry` (clés `set` / `get`) : structure de la table, défauts, bornes, types, chaînes, booléens, énumérés, `listAll` et fichier texte `clé valeur` (`writeText`/`applyLine`).

| Test | But | Résultat attendu |
|---|---|---|
| `test_registry_not_truncated` | `add()` ignore silencieusement ce qui dépasse `MAX_SETTINGS` | `count()` strictement inférieur à `MAX_SETTINGS` |
| `test_keys_and_pointers_unique` | une clé ou un champ en double rendrait un réglage inaccessible | clés uniques, pointeurs uniques et inclus dans la struct `Settings` ; `entryAt` hors bornes renvoie nul |
| `test_relay_keys_map_to_right_relay` | `relay.N.*` vise `relay[N-1]` | les 6 champs de chaque relais pointent sur le bon membre ; `relay.0` et `relay.5` n'existent pas |
| `test_mesh_channel_keys_exist_for_every_slot` | clés `mesh.channel.i.name` et `.region` pour tous les emplacements | pointeurs corrects pour chaque slot, aucune clé au-delà de `MAX_GROUP_CHANNELS` |
| `test_init_repoints_and_resets_count` | `init()` rappelé (commande `defaults`) sur une autre struct | même nombre d'entrées, `set` agit sur la nouvelle struct et pas sur l'ancienne |
| `test_unknown_key` | clés inconnues | `find` nul (y compris vide ou casse différente), `get` et `set` faux |
| `test_defaults_sane` | valeurs par défaut cohérentes | indicatif, canal Public, radios activées, seuil min < restauration pour chaque relais et pour le MPPT |
| `test_radio_enable_flags` | clés `aprs.enabled` / `mesh.enabled` | `set` bascule les booléens, valeur invalide refusée, `system.mode` n'existe plus |
| `test_get_set_roundtrip_every_key` | ce que `get` affiche doit être accepté par `set` | pour chaque clé, `set(get)` réussit et la valeur est inchangée |
| `test_bounds_every_ranged_key` | bornes de toutes les clés à plage | min et max acceptés, juste en dessous et au-dessus refusés, valeur conservée |
| `test_range_error_message` | message de dépassement de plage | `set radio.aprs.sf 13` refusé avec « Hors limites », valeur restée à 12 |
| `test_known_limits` | bornes critiques du matériel (SX1262, positions, relais) contrôlées en dur | valeurs limites acceptées, valeurs juste hors limites refusées (fréquences APRS et FSK WH65B en 70 cm, SF, CR, puissance, latitude, intervalles, tensions relais) |
| `test_integer_type_limits` | limites des types entiers et absence de troncature | int8, uint16, uint32 et int16 refusent les dépassements, négatifs et nombres géants ; le champ voisin n'est pas touché |
| `test_numeric_garbage_rejected_value_kept` | texte non numérique | refusé pour entiers et flottants, valeur précédente conservée |
| `test_numeric_accepted_forms` | formes numériques tolérées | espaces de tête et de fin, signe `+`, décimaux et notation scientifique acceptés |
| `test_float_inf_rejected` | `inf` et `-inf` | refusés, valeur inchangée |
| `test_float_nan_rejected` | `nan` (accepté par `strtof`, non rejeté par une comparaison) | refusé pour latitude et fréquence, jamais de NaN stocké |
| `test_bool_strict` | booléens stricts | true/1/on et false/0/off acceptés quelle que soit la casse (espaces de fin tolérés) ; tout autre texte refusé et valeur inchangée |
| `test_bool_error_message` | message d'erreur d'un booléen invalide | le message contient la valeur fautive |
| `test_get_truncates_with_nul_terminator` | `get` dans un petit tampon | chaîne tronquée (`F4H`) et NUL final toujours écrit |
| `test_get_bool_truncation_terminated` | `get` booléen dans un tampon trop court | NUL final présent |
| `test_string_truncation` | chaînes tronquées à la taille du champ | `callsign` limité à 9 caractères sans toucher `destination` ; chaîne vide acceptée ; nom et région de canal tronqués à leur taille |
| `test_string_with_spaces_roundtrip` | chaîne avec espaces multiples | valeur relue identique |
| `test_enum_log_level` | énuméré `system.log_level` | chaque nom accepté, stocké et relu ; noms inconnus, majuscules, vides ou partiels refusés, valeur conservée |
| `test_enum_error_lists_choices` | erreur d'énuméré | le message cite la valeur fautive et la liste `none/error/warn/info/debug/trace` |
| `test_enum_unknown_stored_value_prints_question_mark` | valeur stockée hors table | `get` affiche `?` |
| `test_list_all` | `listAll` | une ligne par entrée, chaque clé présente, plage `[5..12]` et valeur `F4HVV-15` affichées |
| `test_text_worst_case_fits` | texte au pire (toutes les chaînes pleines, tous les réglages modifiés) | tient dans `SETTINGS_TEXT_MAX` (zone EEPROM des réglages) ; plus de 2000 octets (le test remplit bien tout) |
| `test_ip_setting` | réglages d'adresse IP (`eth.*`) | adresse valide acceptée (espaces de fin tolérés) ; incomplète, > 255, négative, trop longue ou texte refusée, valeur conservée |
| `test_text_defaults_write_nothing` | fichier texte des réglages aux défauts | texte vide (seuls les réglages modifiés sont écrits) |
| `test_text_roundtrip` | aller-retour texte : chaîne à espaces, chaîne vide, flottant, entier signé, uint32 maximal, énuméré, booléen | 7 lignes ; relu sur une struct neuve, valeurs identiques (flottant exact, pas arrondi à 4 décimales) ; réécrit, texte identique |
| `test_apply_line_tolerates_other_versions` | lignes écrites par une autre version du firmware | clé inconnue, valeur hors bornes, ligne sans valeur ou vide refusées sans rien modifier ; fin de ligne `\r\n` acceptée |

## test_cli_commands
`CommandHandler` appelé directement (sortie capturée) : dispatch, `get`/`set`/`list`/`save`/`defaults`, infos, `clockdate`, `history`/`eventlog`, `relay`, commandes APRS, `img` et `dfu`, en local (USB) et à distance (radio).

| Test | But | Résultat attendu |
|---|---|---|
| `test_unknown_commands_not_handled` | commandes vides, mal casées ou incomplètes ne doivent pas être prises pour des commandes | `execute` renvoie faux pour chacune, aucun réglage modifié |
| `test_leading_spaces_are_ignored` | les espaces en tête de ligne sont tolérés | `   get aprs.callsign` est traitée et répond `aprs.callsign = F4HVV-15` |
| `test_prefix_commands_do_not_match_longer_words` | un mot qui commence comme une commande n'est pas cette commande | `historyfoo` et `eventlogxyz` non traités |
| `test_input_longer_than_buffer_is_truncated_safely` | entrée de 500 caractères : pas de débordement du tampon | commande traitée, commentaire APRS tronqué à 31 caractères, destination inchangée |
| `test_char_buffer_overload_and_truncation` | surcharge à tampon `char*` : réponse tronquée sans débordement | réponse exacte si assez de place ; sinon tronquée et terminée par NUL (11 car. pour 12, `aprs.ca` pour 8), octet suivant intact |
| `test_get` | lecture de réglages de types différents et clé inconnue | `radio.aprs.sf = 12`, `aprs.enabled = true`, `system.log_level = info`, `radio.aprs.freq = 433.7750` ; `Inconnue: nope` mais commande reconnue |
| `test_set_valid_replies_and_changes` | `set` valide modifie la valeur et répond | `radio.aprs.sf=9 (non sauvé)`, sf à 9 ; `aprs.digipeat off` passe le booléen à faux |
| `test_set_spacing_and_values_with_spaces` | espaces multiples et valeurs contenant des espaces | espaces internes conservés (`Col du Test  v2`), indicatif modifié |
| `test_set_missing_value_usage` | `set` sans valeur | `Usage: set <key> <value>`, commande reconnue, valeur inchangée (12) |
| `test_set_unknown_key` | clé inconnue | `Inconnue: nope` |
| `test_set_invalid_value_reports_reason_and_keeps_value` | valeur invalide : motif affiché, valeur conservée | « Hors limites », « Entier invalide », « Booléen invalide », « choix » selon le cas ; jamais « non sauvé » ; réglages et niveau de log inchangés |
| `test_set_log_level_applies_immediately` | changement de `system.log_level` actif tout de suite | réponse `Log: debug`, `g_log_level` et réglage à DEBUG ; `none` appliqué aussi |
| `test_set_radio_enable_requires_reboot_message` | `aprs.enabled` ne prend effet qu'au reboot | `set aprs.enabled false` affiche « Reboot requis » ; valeur invalide : pas de message, réglage inchangé |
| `test_set_history_enable_flags_propagate` | les interrupteurs d'historique agissent aussitôt sur les objets | `telemetry_log.enabled` et `event_log.enabled` basculent `isEnabled()` indépendamment ; valeur invalide : état inchangé |
| `test_set_mppt_thresholds` | seuils MPPT : valeur gardée en config, poussée à la puce seulement si valide et présente | puce non initialisée : message `MPPT: non détecté/échec` mais valeur gardée ; hors limites ou 0 : pas de message MPPT ; après `begin()`, le seuil off lu sur la puce vaut 11800 |
| `test_set_radio_and_mesh_keys_with_radios_disabled` | radios désactivées : aucun rechargement radio tenté | réponses simples `... (non sauvé)`, canal MeshCore 1 nommé `Secours` |
| `test_set_radio_key_with_aprs_enabled_reconfigures` | changement de fréquence radio 433 avec APRS actif | `radio.aprs.freq=433.9000 (non sauvé)`, fréquence 433.9, pas de message « échec » ni « occupée » |
| `test_list_local_vs_remote` | `list` complet en local, réduit à distance | en-tête `--- Configuration ---` en local seulement ; clés `aprs.callsign` et `relay.4.boot_on` listées ; réponse locale plus longue |
| `test_save_persists_and_reports` | `save` écrit réellement les réglages | `Sauvegardé`, `settings.txt` créé, rechargement donne sf = 7 |
| `test_save_reports_error_when_storage_fails` | échec d'écriture signalé à l'utilisateur | dossier de données remplacé par un fichier : réponse `Erreur save` |
| `test_defaults_resets_and_repoints_registry` | `defaults` remet les valeurs d'usine sans sauvegarder | `Défauts chargés (non sauvé)`, sf 12 et indicatif d'origine ; le registre vise toujours la struct globale ; pas de `settings.txt` |
| `test_info_commands` | commandes d'information | `uptime` commence par `Uptime: ` ; `freemem` par `Heap: ` ; `version` contient ` \| `, `\nUp ` et `Heap ` |
| `test_ota_radio_commands` | commandes `ota fsk`/`lora`/`stat` sans tâche image | défauts `ota.freq` 434.0, `ota.fsk.speed` 100, `ota.lora.sf` 5 ; `ota fsk` et `ota lora` : `Radio 433 désactivée` ; `ota stat` : `Aucune trame OTA reçue` ; argument (`ota fsk 100`) → aide (réglages par `set`) ; à distance l'aide ne cite pas `ota <taille>` |
| `test_json_telemetry` | commande `json` | une ligne `{...}` ; `battery_mppt` en entiers, mesure NaN → `null` (jamais `nan`), `outside` `null` sans station météo puis objet une fois valide, tableau `relays` ; à distance : `Série uniquement` |
| `test_json_system_state` | `json` : état système | `logs.error` +1 après un `LOG_E` même avec le niveau `none` ; `events` et `history` à 1 ; `aprs` et `mesh` en objets, `null` quand leur radio est désactivée ; `wdt_reboots` présent ; `noise_floor` 433 lu en direct et 868 recopié par `publishStats` (inchangé tant que non republié) ; `mesh.neighbours` liste les répéteurs voisins (id, nom nettoyé en ASCII, SNR, âge, position ou `null`) et se met à jour sans doublon ; `aprs.heard` liste les stations entendues (âge, âge de la dernière trame directe ou `null`, trames par heure, position ou `null`) |
| `test_help_only_local` | l'aide n'est servie qu'en local (économie d'airtime) | local : contient `Commandes:` et toutes les commandes gérées ; distant : réponse vide mais commande traitée |
| `test_clockdate_sets_rtc` | `clockdate` règle l'horloge en UTC | `RTC: 20/12/2026 13:45:10 UTC`, horloge à 1797774310 (+5 s max) ; année sur 4 chiffres acceptée |
| `test_clockdate_missing_fields_usage` | formats incomplets ou mal séparés | `Usage: clockdate JJ/MM/AA HH:MM:SS` pour chacun, horloge intacte |
| `test_clockdate_rejects_out_of_range` | mois 13, heure 25, jours impossibles ne doivent pas fausser l'horloge (dates des logs et paquets) | `Usage` et horloge intacte ; 29/02/27 et 31/04/27 refusés, 29/02/28 accepté |
| `test_history_local` | `history` en local : dernier, N derniers, tout, argument invalide | sans argument : dernier seul avec en-tête CSV ; `2` : les deux derniers ; `50` : tout et compteur `3/` ; `abc` : retombe sur le dernier |
| `test_history_remote_restrictions` | restrictions de `history` à distance | dernier seul, sans en-tête ni `---` ; `history 5`/`0` : `Distant: dernier seul` ; `dump` : `Série uniquement` ; réponse dans `CLI_RADIO_REPLY_MAX_LEN` |
| `test_history_dump_binary_local` | export binaire de l'historique | en-tête (magic télémétrie, count) + 3 enregistrements ; `dump 2` : les 2 derniers (premier = 12200) ; `dump x` : tout |
| `test_history_clear` | effacement de l'historique, autorisé à distance | `Historique effacé`, compteur à 0, en local comme à distance |
| `test_history_clear_failure` | effacement avec une EEPROM qui refuse l'écriture | `history clear` et `eventlog clear` répondent `échec de l'effacement`, records toujours là |
| `test_eventlog_commands` | journal d'événements : dernier, N, distant, dump binaire, effacement | dernier seul avec en-tête en local, sans en-tête à distance ; `eventlog 2` distant refusé (`Distant: dernier seul`), `dump` distant : `Série uniquement` ; dump binaire de 2 records ; `Eventlog effacé`, compteur 0 |
| `test_relay_usage_errors` | arguments `relay` invalides | commande reconnue, message `Usage: relay`, aucun événement journalisé |
| `test_relay_usage_message_ends_with_newline` | le message d'usage se termine par un saut de ligne | `relay 9 on` répond une chaîne non vide finissant par `\n` |
| `test_relay_on_off_auto` | forçage manuel ON/OFF puis retour en auto | `Relais 2=OFF (manuel)` / `=ON (manuel)` / `=auto`, état matériel suivi, événements `RELAY_MANUAL_SET` (numéro 1..4, état) et `RELAY_MANUAL_CLEARED` journalisés, `auto` ne bascule pas le relais |
| `test_relay_auto_keeps_low_voltage_cut` | `relay N auto` sur un relais coupé par sous-tension | relais toujours éteint, marque de sous-tension gardée (rallumage au retour de la tension) ; éteint à la main puis `auto` : pas de marque |
| `test_relay_manual_timeout_zero_means_no_expiry` | délai manuel 0 = pas d'expiration, sinon expiration | forçage manuel actif dans les deux cas (`isManualOverride`) |
| `test_relay_bounds_1_and_4` | relais extrêmes 1 et 4 | seuls les relais visés s'éteignent, les autres restent allumés |
| `test_relay_expander_failure_reports_error_and_logs_nothing` | expandeur TCA9555 absent pendant une commande | réponse contenant « échec », pas de `(manuel)`, état inchangé, aucun événement journalisé |
| `test_relay_auto_with_expander_failure` | `relay N auto` avec expandeur en panne | pas de confirmation `=auto`, aucun événement journalisé |
| `test_aprs_commands_refused_when_disabled` | `beacon`, `wx`, `send aprs` avec 433 désactivée | réponse `Radio 433 désactivée` pour chacune |
| `test_dfu_refused_from_radio` | `dfu` reçue par radio ne doit jamais mettre la carte en bootloader | `dfu refusée hors USB`, commande traitée, pas de reboot |
| `test_img_defaults` | réglages image par défaut | `img.speed` 100, `img.power` 10 |
| `test_img_info_without_rom` | `img info` sans image | `Pas d'image en ROM` |
| `test_img_info_with_rom` | `img info` avec une image de 100000 o | `ROM 100000 o, 399 paquets, 100 kbit/s : ~9 s` |
| `test_img_send_refused_without_image_task` | `img send` sans tâche image (radio 433 inactive), à distance et en USB | `Radio 433 désactivée` |
| `test_img_rm_refused_from_radio` | `img rm` reçue par radio ne supprime rien | `img rm refusée hors USB`, fichier toujours présent |
| `test_img_rm_local` | `img rm` en USB | `Image supprimée` et fichier effacé ; une seconde fois : `Rien à supprimer ou émission en cours` |
| `test_img_get` | image en ROM rendue telle quelle, avec de quoi vérifier l'envoi | `IMG 9 cbf43926` puis les 9 octets ; 1000 octets entiers ; refusée par radio ; sans image : `Pas d'image en ROM` |
| `test_img_usage` | aide de `img` | `put`/`stream` affichés en USB seulement ; `img` sans argument affiche l'aide |
| `test_set_lora_bandwidth_only_supported_values` | une largeur refusée par le SX126x rendrait la radio sourde | `set radio.aprs.bw 100` et `set ota.lora.bw 100` refusés, réglage inchangé, rien demandé à la tâche aprs ; 62.5 accepté et demandé |
| `test_aprs_send_commands_reply` | réponses de `send aprs`, `beacon`, `wx` | l'une des deux réponses prévues (succès ou échec d'envoi) ; `send` et `send aprs` sans contenu non traités |
| `test_eth_commands_when_disabled` | `eth` sans Ethernet activé | `eth stat` et `eth off` : « désactivé » ; `set eth.enabled` : « Reboot requis » |
| `test_remote_refuses_usb_only_commands` | commandes reçues par telnet ou HTTP (`cliRunRemote`) | `dfu` et `img rm` refusées même avec des espaces en tête ; commande inconnue signalée ; `json` accepté |

## test_core_log
Journalisation (`core/Log.h`) : horodatage d'uptime, conversion des niveaux et filtrage.

| Test | But | Résultat attendu |
|---|---|---|
| `test_uptime_format_epoch` | format de `logUptime` à l'heure 0 | commence par `1970-01-01T00:00:00 up ` et a la longueur d'un `... up hh:mm:ss` |
| `test_uptime_uses_utc_date` | la date est en UTC, années bissextiles comprises | 1700000000 donne `2023-11-14T22:13:20 up `, 951782400 donne `2000-02-29T00:00:00 up ` |
| `test_uptime_hms_fields_are_numeric` | partie uptime lisible | ` up h:m:s` analysable en trois entiers, minutes et secondes < 60 |
| `test_uptime_small_buffer_no_overflow` | tampon trop court | pour toute taille de 1 à 39 : chaîne terminée dans le tampon, aucun octet écrit au-delà |
| `test_parse_log_level` | analyse des niveaux par nom ou chiffre | `none/0`, `error/1`, `warn/2`, `info`, `debug/4`, `trace/5` reconnus ; valeur inconnue, vide ou `6` : repli sur info |
| `test_level_names_roundtrip` | noms et préfixes de niveau | `parseLogLevel(logLevelName(l)) == l` pour chaque niveau ; niveau inconnu : `?` ; préfixes `E W I D T` |
| `test_log_level_filtering_evaluates_nothing` | un niveau au-dessus du seuil n'évalue même pas ses arguments | à WARN, `LOG_I`/`LOG_D` n'évaluent rien ; à NONE, `LOG_E` non plus ; à TRACE, `LOG_T` est évalué |

## test_eeprom_ring
Anneaux circulaires en EEPROM (`EepromRing`, `EventLogHistory`, `TelemetryHistory`) : plan mémoire, écriture/relecture, rebouclage, persistance, en-têtes corrompus, exports texte et binaire.

| Test | But | Résultat attendu |
|---|---|---|
| `test_layout_constants` | le simulateur recopie ces constantes en dur : elles ne doivent pas dériver | tailles d'en-tête (12), records (22 et 26), adresses 3072 / 5632 / 114688 / 131072 ; télémétrie et journal sans chevauchement |
| `test_event_codes_stable_and_named` | les codes d'événements déjà écrits ne se renumérotent jamais | codes 0 à 12 aux valeurs fixées ; chaque code connu a un nom distinct ; `EVENT_NONE`, code inconnu et 65535 donnent `?` |
| `test_begin_blank_eeprom_initialises` | premier démarrage sur EEPROM vierge | `begin()` vrai, anneau initialisé, 5 slots, 0 record, lecture impossible |
| `test_begin_requires_initialised_eeprom` | EEPROM non initialisée | `begin()` faux, anneau non initialisé, `add` refusé |
| `test_begin_region_too_small` | zone trop petite pour un enregistrement | `begin()` faux |
| `test_not_initialised_rejects_everything` | anneau sans `begin()` | écriture et lecture refusées, compteur 0 |
| `test_append_and_read_in_order` | ajout et relecture dans l'ordre | 3 records, index 0 = le plus ancien ; lecture hors plage refusée |
| `test_exactly_full_then_wrap` | anneau plein puis bouclage | plein : 5 records ; un de plus écrase le plus ancien (fenêtre 2..6) |
| `test_many_wraps_keep_chronological_window` | plusieurs tours complets | après chaque ajout, les N derniers records sont présents dans l'ordre |
| `test_persistence_across_reboot_mid_wrap` | reboot au milieu d'un tour | un nouvel objet relit l'en-tête, retrouve la fenêtre 4..8 et continue au bon endroit |
| `test_persistence_partial_fill` | reboot avec anneau partiellement rempli | 2 records retrouvés, ajout suivant bien placé |
| `test_clear` | effacement et persistance de l'effacement | compteur 0, lecture refusée, écriture reprend à l'index 0 ; effacement conservé après reboot |
| `test_disabled_does_not_write` | écriture désactivée | `add` refusé, compteur inchangé ; réactivée : écriture normale |
| `test_disabled_still_readable` | la lecture reste possible écriture désactivée | le record déjà écrit est relu |
| `test_write_failure_does_not_advance` | écriture EEPROM en échec (bus mort) | `add` faux, compteur inchangé ; bus revenu : écriture sur le même slot, sans trou |
| `test_header_wrong_magic_reinitialises` | en-tête avec mauvais magic | anneau réinitialisé à vide, utilisable |
| `test_header_wrong_version_reinitialises` | changement de version du format | anciens records ignorés, 0 record |
| `test_header_max_records_mismatch_reinitialises` | taille d'anneau modifiée (autre plan mémoire) | anciens index sans sens : anneau réinitialisé à vide |
| `test_header_count_too_large_is_clamped` | compteur corrompu supérieur à la capacité | compteur ramené à la capacité, tous les records lisibles, aucun hors plage |
| `test_header_write_index_out_of_range_is_wrapped` | index d'écriture corrompu hors anneau | index ramené modulo la capacité, aucune lecture hors zone, écriture suivante dans le bon slot |
| `test_header_all_ff_blank_eeprom_is_fresh` | EEPROM réelle vierge (0xFF partout) | traitée comme neuve : 0 record |
| `test_last_range` | calcul de la fenêtre « N derniers » | 0 = tout ; 1 -> début 3, 1 record ; 3 -> début 1 ; au-delà du disponible : tout |
| `test_dump_binary` | export binaire de l'anneau | en-tête (magic, taille d'enregistrement, count) puis records dans l'ordre chronologique même rebouclé ; `dumpBinary(2)` : les 2 derniers ; anneau vide : en-tête seul, count 0 |
| `test_event_log_full_size_and_fields` | journal d'événements pleine taille et champs | capacité issue de la zone réservée ; code, 5 données et horodatage RTC conservés ; persistance après reboot |
| `test_event_log_wraps_at_capacity` | bouclage du journal pleine taille | capacité + 5 ajouts : les 5 plus anciens écrasés, dernier correct, adresse finale dans les 128 Ko |
| `test_event_log_dump_text` | export CSV du journal | en-tête `--- Historique: 2/629 records ---` et `date,code,...`, noms de codes ; mode « dernier sans en-tête » : une seule ligne ; code inconnu affiché `?` |
| `test_telemetry_capacity_and_record_conversion` | capacité et conversion des mesures en enregistrement | capacité issue du plan mémoire ; tensions, courants, températures en dixièmes (négatif conservé), humidité, horodatage RTC |
| `test_telemetry_outside_invalid_records_sentinel` | station extérieure muette : pas de faux 0 °C / 0 % | température `INT16_MIN`, humidité `0xFF`, intérieur conservé ; CSV avec champs vides (`,21.5,48,,,`) |
| `test_telemetry_and_event_log_are_independent` | les deux anneaux partagent l'EEPROM sans se corrompre | 20 et 10 records relus intacts ; effacer la télémétrie laisse le journal à 10, y compris après reboot |
| `test_telemetry_dump_text_and_binary` | exports de la télémétrie | CSV avec colonnes et valeurs attendues, « dernier seul » ; binaire : en-tête (magic télémétrie, taille 22, count 2) + 2 records |
| `test_telemetry_full_ring_wraps` | rebouclage de l'historique pleine taille (~5400 slots) | capacité + 3 ajouts : le plus ancien est le 4e écrit, le dernier est correct ; identique après reboot |

## test_eth_http
`HttpRequest` : analyse d'une requête HTTP octet par octet.

| Test | But | Résultat attendu |
|---|---|---|
| `test_get` | requête simple | méthode et chemin lus, fin exactement après la ligne vide |
| `test_query_ignored` | paramètres d'adresse | `/status?t=12` donne `/status` |
| `test_post_body` | corps d'un POST, en-tête en casse quelconque | corps lu en entier |
| `test_truncated_request_not_done` | requête coupée (en-têtes ou corps) | jamais considérée comme finie |
| `test_body_limits` | taille du corps | `HTTP_BODY_MAX - 1` accepté ; au-delà ou nombre géant : 413 |
| `test_bad_requests` | requêtes malformées | 400, ou 411 sans `Content-Length` |
| `test_long_lines_cut` | en-tête ou chemin de 5000 octets | en-tête coupé sans effet ; chemin trop long : 400 |
| `test_reset_forgets_previous` | requête suivante sur le même socket | rien ne reste de la précédente (pas de commande rejouée) |

## test_eth_server
`EthServer` et `EthPrint` (telnet, HTTP) au-dessus d'une puce factice.

| Test | But | Résultat attendu |
|---|---|---|
| `test_listens_on_all_sockets` | ouverture des ports | socket 0 sur 23, les autres sur 80 |
| `test_http_routes` | adresses et méthodes | `/status` → `json`, `/config` → `list`, `/` → page, POST → commande ; sinon 404, 405, 411 ; connexion fermée puis remise en écoute |
| `test_http_split_request` | requête reçue en trois morceaux | une seule commande, une fois complète |
| `test_http_post_runs_first_line_only` | corps de plusieurs lignes | seule la première est exécutée |
| `test_http_parallel_connections_do_not_mix` | deux requêtes entrelacées | chacune reçoit sa réponse |
| `test_http_silent_client_closed` | client HTTP muet | fermé après `HTTP_IDLE_MS`, pas avant |
| `test_telnet_lines` | lignes découpées, CRLF | accueil, une commande par ligne, connexion gardée |
| `test_telnet_negotiation_ignored` | octets de négociation telnet | absents de la commande |
| `test_telnet_long_line_cut` | ligne de 1000 caractères | coupée à `TELNET_LINE_MAX - 1`, commande suivante intacte |
| `test_telnet_new_client_starts_clean` | client parti au milieu d'une ligne | le suivant ne la complète pas |
| `test_telnet_idle_closed` | session telnet oubliée | fermée après `TELNET_IDLE_MS` |
| `test_peer_closed_still_answered` | client qui ferme juste après sa commande (`nc`) | commande exécutée, réponse envoyée |
| `test_slow_client_bounded` | client qui ne lit plus | attente totale ≈ `ETH_WRITE_WAIT_MS`, puis fermeture |
| `test_lost_client_does_not_wait` | connexion perdue pendant la réponse | aucun délai |
| `test_close_forced_when_peer_vanished` | fermeture propre sans réponse | fermeture forcée après `ETH_CLOSE_WAIT_MS`, socket réutilisé |
| `test_large_answer_complete` | réponse de 10 000 octets | reçue en entier |
| `test_http_image` | `GET /img.webp` | sans image : 404 ; sinon `image/webp`, `Content-Length` et les 5000 octets intacts (0xFF compris) |

## test_eth_w5500
Pilote `W5500` contre une fausse puce (registres et en-tête SPI de la documentation). Ne remplace pas l'essai sur carte.

| Test | But | Résultat attendu |
|---|---|---|
| `test_begin_configures_chip` | adresses, tampons, interruptions | registres corrects, 16 Ko de tampons au total par sens |
| `test_absent_or_reset_chip_detected` | puce absente, ou réinitialisée par une chute de tension | `isAlive` faux ; `begin` faux si absente |
| `test_phy_modes` | 10 Mbit/s et veille | `PHYCFGR` = 0xC0 puis 0xF0, état du lien lu |
| `test_listen_and_states` | ouverture et états d'un socket | port, mode TCP et états traduits |
| `test_stuck_command_does_not_block` | commande jamais acquittée | `listen` faux, pas de boucle infinie |
| `test_read_in_pieces_and_clears_events` | lecture en plusieurs fois | données dans l'ordre ; événements effacés sauf `SENDOK` |
| `test_write_groups_until_flush` | regroupement des écritures | un seul envoi à `flush` ; rien d'écrit pendant un envoi |
| `test_write_full_buffer_then_resumes` | 10 000 octets dans un tampon de 4 Ko | tout est envoyé une fois, dans l'ordre |
| `test_write_lost_connection` | connexion fermée | `write` et `flush` rendent -1 |
| `test_new_connection_forgets_pending` | reste d'une réponse abandonnée | jamais envoyé au client suivant |

## test_mesh_backup
Copie de secours MeshCore en EEPROM (`MeshcoreBackup`) : identité, prefs et régions sauvegardées et restaurées si LittleFS est perdu, plan mémoire et points de sauvegarde dans `MeshcoreRepeater`.

| Test | But | Résultat attendu |
|---|---|---|
| `test_prefs_max_size_fits_block` | `prefs.json` au pire cas (tous champs au maximum, chaînes échappées) tient dans le bloc réservé | taille sérialisée <= `MC_BACKUP_PREFS_MAX` |
| `test_regions_max_entries_fit_block` | le nombre maximal de régions tient dans son bloc | seul le bloc régions est écrit (1), puis restauré octet pour octet |
| `test_roundtrip_after_littlefs_wipe` | aller-retour après perte de LittleFS | 3 blocs sauvés, 3 restaurés, mêmes octets d'identité, prefs et régions |
| `test_littlefs_file_wins_over_eeprom` | le fichier présent fait foi | un fichier modifié n'est pas écrasé ; seul le fichier manquant est restauré (1) |
| `test_crc_same_as_older_firmwares` | `crc32_ieee` comparé au calcul des anciens firmwares, longueurs 0 à 300 | CRC identiques, et `0xCBF43926` pour « 123456789 » : l'EEPROM déjà écrite reste lisible |
| `test_invalid_crc_is_ignored` | bloc EEPROM abîmé | CRC invalide : bloc ignoré (prefs absentes), les 2 autres restaurés |
| `test_blank_or_invalidated_eeprom_restores_nothing` | EEPROM vierge ou copie invalidée | 0 restauré, fichier toujours absent |
| `test_no_rewrite_when_unchanged` | limiter l'usure de l'EEPROM | copie identique : 0 écriture ; un seul fichier modifié : un seul bloc réécrit |
| `test_missing_or_bad_file_keeps_existing_copy` | fichier absent ou de taille incompatible | copie existante conservée (0 écriture) et restaurable ensuite |
| `test_layout_has_no_overlap_and_zones_are_independent` | plan mémoire : réglages < copie < historique < journal | pas de chevauchement ; télémétrie (5 records) et journal (1) relus intacts après une copie au maximum ; copie intacte après l'historique |
| `test_old_telemetry_layout_resets_cleanly` | zone d'historique rétrécie, ancien en-tête à l'adresse 1024 | historique repart à zéro avec la bonne capacité, écriture possible |
| `test_meshcore_save_hooks_update_eeprom` | la copie suit `savePrefs()`, `saveIdentity()`, `saveRegions()` | fichier restauré depuis l'EEPROM identique à celui écrit ; `saveRegions` sans région ne plante pas |
| `test_erase_invalidates_backup` | `erase` volontaire efface aussi la copie | après `formatFileSystem()`, aucune restauration possible (0) |

## test_misc_cli
Tâche CLI série (`taskCli`) avec stdin remplacé par un tube et stdout par un fichier de capture : découpage des lignes, commandes inconnues.

| Test | But | Résultat attendu |
|---|---|---|
| `test_crlf_and_plain_lf` | fins de ligne `\r\n` et `\n` | `uptime` exécutée deux fois (2 `Uptime:`) |
| `test_command_split_across_writes_and_leading_spaces` | commande reçue en plusieurs écritures, espaces en tête | rien exécuté avant le `\n`, puis `Uptime:` affiché |
| `test_empty_lines_ignored_and_multiple_commands_in_one_write` | lignes vides et commandes groupées | 2 `Uptime:`, aucun « inconnue » |
| `test_unknown_command_logged` | commande inconnue signalée | `Commande inconnue: frobnicate now` |
| `test_long_line_truncated_and_tail_dropped` | ligne trop longue | 159 caractères gardés, la fin (même `uptime`) ignorée ; ligne de 2000 caractères sans contaminer la commande suivante, exécutée une fois |
| `test_mesh_command_without_mesh_task` | `mesh ...` sans tâche mesh | `Radio 868 désactivée` |

## test_misc_i2c_bus
Bus I2C bloqué : un esclave simulé tient SDA bas (`simHoldSdaLow`, relâché après N fronts montants de SCL ou jamais), comme après un reboot au milieu d'un octet lu.

| Test | But | Résultat attendu |
|---|---|---|
| `test_free_bus_untouched` | bus libre au démarrage | aucun coup d'horloge, aucun log « Bus bloqué » |
| `test_stuck_sda_freed_at_begin` | SDA tenu bas, libéré après 3 coups d'horloge | `begin()` débloque : SDA haut, exactement 3 fronts, `déblocage réussi` |
| `test_stuck_forever_gives_up_after_9_clocks` | esclave définitivement coincé | 9 fronts au plus (un octet + ACK), `déblocage ÉCHOUÉ`, pas de boucle infinie |
| `test_recover_frees_stuck_bus` | blocage survenu en marche | `recover()` rend true et débloque à chaud (SDA haut) |
| `test_scan_refused_on_stuck_bus` | relevé des composants avec SDA bas | aucun composant relevé, log `SDA bas avant relevé` |

## test_misc_image_task
Travaux image de la tâche aprs (`imageUpdate`) : réception USB (`imagePut`) et réception OTA dans le monde simulé : la radio simulée journalise les paquets émis (`fsk_log`).

| Test | But | Résultat attendu |
|---|---|---|
| `test_refusals` | demandes refusées avec la tâche en marche | `Pas d'image en ROM` sans fichier ; `Débit inconnu` pour 7 kbit/s ; aucun paquet émis |
| `test_start_is_delayed_and_second_request_refused` | l'ack d'une commande radio doit partir avant la prise de la radio : démarrage après le délai demandé | aucun paquet pendant le délai ; une 2e demande répond `Émission en cours` ; les 4 paquets partent ensuite |
| `test_packet_sequence_and_content` | séquence et contenu des paquets d'une image de 600 o | 4 paquets de 255 o, `seq` 0, 0, 1, 2 (paquet 0 doublé), `total` 3, données = octets du fichier, dernier bloc complété par des 0 |
| `test_next_request_accepted_after_end` | une demande = une émission, puis une nouvelle demande est acceptée | 4 paquets de plus, pas davantage |
| `test_put_bad_size_refused` | `img put 0` | `Taille invalide`, rien d'écrit |
| `test_put_writes_rom` | `img put 300` avec les 300 octets | `READY` puis `Image en ROM : 300 octets, 2 paquets` ; `/img.webp` identique aux octets envoyés |
| `test_put_interrupted_keeps_old_image` | `img put 600` coupé après 100 octets | `Échec après 100 octets` ; l'image précédente (300 o) intacte, pas de `/img.tmp` laissé |
| `test_ota_fsk_receive_counts_frames` | réception OTA FSK (`otaRequestReceive`) avec trames injectées : 0, 0 (doublon), CRC faux, 2, 1 | 2e demande pendant la session : `Opération image en cours` ; `otaPrintStat` : `OTA FSK : 3/3 trames, 1 mauvaises, RSSI min -90 dBm`, session close sans attendre le silence |
| `test_ota_lora_and_bad_fsk_speed` | même protocole en LoRa ; `ota.fsk.speed` hors table | `OTA LoRa : 1/1 trames, 0 mauvaises, RSSI min -100 dBm` ; débit 7 refusé (`ota.fsk.speed inconnu`) avant de prendre la radio |
| `test_ota_bad_frames_do_not_extend_session` | une trame OTA valide puis des trames au CRC faux en continu (silence raccourci à 500 ms) | la session se termine quand même en moins de 4 s : les trames mauvaises sont comptées mais ne prolongent pas l'écoute |

## test_misc_mesh
Répéteur MeshCore : canaux par hash, commandes `my`/`time`/`ver` passées à MeshCore, préférences radio et pont `meshRunCommand` vers la tâche mesh.
| Test | But | Résultat attendu |
|---|---|---|
| `test_channel_hash_lookup` | recherche d'un canal par hash[0] (comparé à un oracle sha256 indépendant) | chaque canal configuré est trouvé une fois avec le bon hash ; un hash non configuré ne donne rien |
| `test_public_channel_hash` | le canal « Public » doit avoir le hash MeshCore connu 0x11, quelle que soit la casse | 1 résultat pour 0x11 avec « Public » comme avec « pUbLiC » |
| `test_empty_slot_never_matches_hash_zero` | un slot vide ne doit jamais répondre au hash 0 | 0 résultat pour le hash 0 (1 seulement si « alpha » a réellement ce hash) |
| `test_hash_collision_and_max_matches` | deux canaux de même hash[0] et plafond `max_matches` | 2 résultats ; 1 avec max=1 ; 0 avec max=0 |
| `test_reload_is_deferred_and_clears_removed` | le rechargement des canaux est différé jusqu'à `requestChannelReloadApply` (tâche mesh) | rien ne change avant l'Apply ; après, l'ancien canal disparaît et le nouveau existe ; un Apply sans nouvelle demande ne recharge pas |
| `test_removed_slot_cleared_on_load` | un slot dont le nom est vidé est retiré au rechargement | 0 résultat pour l'ancien hash |
| `test_channel_name_max_length_accepted` | nom de 31 caractères (maximum du tampon de 32) | canal trouvé par son hash |
| `test_rx_group_text_does_not_crash` | réception d'un texte de groupe valide puis trop court | aucun plantage (`TEST_PASS`) |
| `test_command_my_passthrough` | la commande `my ...` est transmise à la CLI du firmware | réponse commençant par « Uptime: » |
| `test_command_my_with_prefix_and_spaces` | préfixe de corrélation `7f\|` et espaces de tête | réponse « 7f\|Uptime: ... » |
| `test_command_my_reply_is_bounded` | réponse longue (`my list`) bornée à `CLI_RADIO_REPLY_MAX_LEN` | préfixe « ab\| » conservé, longueur <= `CLI_RADIO_REPLY_MAX_LEN` |
| `test_command_not_my_goes_to_meshcore` | une commande sans `my` reste traitée par MeshCore | `ver` répond avec « MC » |
| `test_apply_radio_prefs` | `applyRadioPrefs` reporte les préférences MeshCore sur la puce | fréquence, bande passante, SF, CR et puissance du pilote égaux aux préférences |
| `test_time_command_writes_external_rtc` | `time` MeshCore met à jour l'horloge interne ET la RTC RX8025T | « OK - clock set », horloge >= cible, puce écrite avec l'heure cible |
| `test_time_command_refused_leaves_external_rtc` | `time` refusée (l'horloge reculerait) ne touche pas la puce | pas de « OK - clock set », `last_written` reste 0 |
| `test_run_command_inactive` | `meshRunCommand` sans tâche mesh | `MESH_CMD_INACTIVE`, réponse non modifiée |
| `test_run_command_busy_then_recovers` | tâche qui ne répond pas : délai de 5 s puis refus immédiat, puis reprise avec la vraie tâche | `MESH_CMD_BUSY` après 4,9 à 6 s, réponse intacte ; second appel BUSY en < 200 ms ; avec la vraie tâche : OK et « Uptime: » |
| `test_run_command_ok_fast_and_truncates_reply` | commande traitée par réveil immédiat, réponse tronquée proprement, pas de fuite entre commandes | OK en < 500 ms, réponse de 5 caractères pour un tampon de 6 ; `my bogus` ne contient pas « Uptime » |
| `test_run_command_back_to_back` | 50 commandes enchaînées sans attente (course corrigée entre la fin d'une commande et l'appel suivant, et « terminé » périmé d'une commande abandonnée) | OK à chaque appel, chaque réponse correspond à sa commande (`my uptime` contient « Uptime », `my bogus` non) |
| `test_mesh_loop_heartbeat_period` | la boucle mesh bat régulièrement (plafond d'attente 20 ms) | le heartbeat change, et date toujours de moins de 100 ms |

## test_misc_reboot
Demande de reboot différée (`requestReboot`) : une seule demande en attente, délais radio/local.
| Test | But | Résultat attendu |
|---|---|---|
| `test_delays_ordering` | depuis la radio, la réponse doit avoir le temps de partir avant le reboot | `REBOOT_DELAY_RADIO_MS` >= 5000 et > `REBOOT_DELAY_LOCAL_MS` |
| `test_single_pending_then_fires_and_rearms` | une seule demande à la fois, exécution après le délai, réarmement ensuite (y compris DFU) | `Scheduled` puis `AlreadyPending` (même en DFU) ; rien sur stderr avant le délai ; « rp2040.reboot() » après ; nouvelle demande DFU acceptée et « rebootToBootloader() » émis |
| `test_radio_delay_keeps_pending` | un reboot demandé avec le délai radio reste en attente | après 600 ms une nouvelle demande renvoie `AlreadyPending` |

## test_misc_sensors
BME280 (`Bme280Hal`) et tâche capteurs, sur le monde simulé.
| Test | But | Résultat attendu |
|---|---|---|
| `test_bme_query_requires_init` | `query` refusée tant que le capteur n'est pas initialisé | `query` faux, la structure n'est pas modifiée |
| `test_bme_query_units` | conversion d'unités (Pa vers hPa) | température -12,5, humidité 63, pression 1021,7 hPa |
| `test_bme_unplugged_is_reported_and_recovers` | un BME280 débranché à chaud est signalé, puis relu après rebranchement | `query` faux et pression à 0 tant qu'il manque, mesures revenues ensuite |
| `test_sensor_task_updates_telemetry` | la tâche capteurs recopie la mesure dans la télémétrie et suit ses changements | température/pression intérieures = valeurs simulées, `last_update_ms` non nul puis croissant après changement de température, `uptime_s` cohérent |

## test_misc_weather_task
Cycle météo de la tâche aprs (`weatherUpdate`) : réception FSK des trames WH65B dans le monde simulé, remplissage de la télémétrie, rejet des trames invalides et relais.
| Test | But | Résultat attendu |
|---|---|---|
| `test_valid_frame_fills_telemetry` | une trame valide alimente la météo extérieure | `is_valid` vrai ; direction 90, vent moyen/rafale/pluie/lux/UV convertis (264*0,125*0,51 ; 10*0,51 ; 100*0,254 ; 100 lux ; UV 1) |
| `test_valid_frame_stores_temperature_and_humidity` | `base.temperature_c` et `base.humidity` sont renseignés (lus par l'APRS, sinon « 32 F / 0 % ») | 20,0 C et 55 % pour la trame précédente |
| `test_bad_crc_and_out_of_range_rejected` | rejet des trames à CRC faux, température hors limites ou absente ; acceptation de -35 C | station non valide après CRC faux, 75 C, température absente et 70,0 C pile ; trame à -35 C acceptée avec -35,0 C |
| `test_relay_only_valid_frames_when_enabled` | relais FSK des seules trames valides, et seulement si `resend_enabled` | trame à CRC faux : aucune émission ; trame valide : une émission avec les mêmes 17 octets ; option désactivée : plus d'émission |
| `test_aprs_packet_waits_end_of_listen` | une seule tâche tient la radio : un paquet APRS demandé pendant l'écoute FSK part après | rien d'émis pendant l'écoute, émis une fois la radio rendue |

## test_misc_wh65b
Décodeur de trames de la station météo Fine Offset WH65B (`FineOffsetWH65B::decode`).
| Test | But | Résultat attendu |
|---|---|---|
| `test_valid_all_missing` | trame valide dont toutes les valeurs sont « absentes » | `crc_ok`, id 0x5A, direction/humidité/UV = -1, température/vent/lux = NaN, UVI 0 |
| `test_bad_family` | code famille incorrect avec CRC et somme cohérents | `crc_ok` faux |
| `test_bad_crc_and_checksum` | détection d'un bit de donnée faux, d'un CRC faux avec somme cohérente, d'une somme fausse | `crc_ok` faux dans les trois cas |
| `test_temperature_and_battery` | conversion de la température (raw/10 - 40) et bit de batterie faible | 20,0 C batterie faible ; -10,0 C batterie OK ; raw 0 : -40,0 C |
| `test_humidity_and_wind_dir` | humidité et direction du vent, y compris le bit 8 et le nord | humidité 87 ; direction 45, 301 avec le bit 8, 0 (valide, pas « absent ») |
| `test_wind_speed` | vitesse moyenne (bit 8 pris dans l'octet 3) et rafale | 80*0,125*0,51 et 20*0,51 ; raw 256 correct ; calme plat 0 et non « absent » |
| `test_rain` | compteur de pluie 16 bits | 256*0,254 mm ; 65535*0,254 mm (compteur plein = valeur) |
| `test_uv_index_boundaries` | bornes de conversion UV brut vers indice UVI | 0 et 432 : 0 ; 433 et 851 : 1 ; 852 : 2 ; 5029 : 12 ; 5030 et 0xFFFE : 13 ; `uv` brut conservé |
| `test_light` | luminosité en lux | 100000 -> 10000,0 lux ; 0 reste 0 lux valide |
| `test_real_station_frame` | trame captée au SDR sur la station réelle | CRC et somme bons, id 0x9A, 19,4 °C, 56 %, vent 222° |

## test_nrg_core
Briques bas niveau : `ThresholdDebounce` (seuils temporisés), `I2CBus` (verrou, récupération, sonde) et impulsions de `Tca9555Hal::pulsePin`.
| Test | But | Résultat attendu |
|---|---|---|
| `test_min_confirmed_only_after_delay` | le seuil bas n'est confirmé qu'après le délai | `MinArmed` immédiatement, `Min` après 60 ms (délai 40 ms) |
| `test_exact_thresholds_count_as_beyond` | une valeur égale au seuil compte comme franchie | 100 -> `Min`, 150 -> `Normal`, 200 -> `Max` |
| `test_glitch_restarts_delay` | une remontée annule l'armement et le délai repart de zéro | `Normal` après la remontée ; nouvelle baisse : `MinArmed` après 30 ms (délai 50 ms) |
| `test_jump_from_max_to_min_goes_through_armed` | pas de passage direct de `Max` à `Min` sans confirmation | `Max` confirmé, puis valeur basse : `MinArmed` |
| `test_changing_threshold_drops_confirmed_state` | changer un seuil invalide l'état confirmé | `Min` devient `Normal` avec `setMinValue(40)` ; même valeur : sans effet |
| `test_i2c_lock_contention_and_recover` | verrou I2C tenu : un autre thread ne l'obtient pas et `recover` ne redémarre pas un bus tenu | `lock(30 ms)` faux, `recover` faux (après 500 ms) ; après `unlock`, `recover` vrai |
| `test_i2c_native_wire_nacks_everything` | `Wire` natif ne répond à aucune adresse (BME280 simulé retiré) | `scan` ne détecte rien, `probe` faux |
| `test_i2c_probe_reports_busy_when_lock_taken` | `probe` distingue « bus occupé » d'une panne | verrou pris : `probe` faux et `busy` vrai ; verrou libre : `busy` faux |
| `test_pulse_returns_to_inverse_level` | l'impulsion revient au niveau inverse de celui demandé | niveau haut : sortie 0 ; niveau bas : sortie bit 5 à 1 (repos haut), même si déjà haute |
| `test_pulse_high_during_delay` | la broche reste au niveau actif pendant la durée d'impulsion | bit 2 à 1 en milieu d'impulsion (80 ms) |
| `test_pulse_fails_when_chip_gone_before_or_during` | échec signalé si le TCA9555 disparaît avant ou pendant l'impulsion | `pulsePin` faux dans les deux cas (retour au repos raté inclus) |
| `test_relay_expander_uses_wire1` | le TCA9555 des relais est sur le bus Wire1 de la carte interface | impulsion réussie verrou de Wire tenu ; échec verrou de Wire1 tenu |

## test_nrg_energy
Choix de la tension batterie dans `energyUpdate`, observé par la coupure sous-tension d'un relais ; enchaînement mesure puis coupure dans la vraie tâche `sensors`.
| Test | But | Résultat attendu |
|---|---|---|
| `test_min_of_both_sources` | la tension retenue est le minimum des sources INA3221 et MPPT | coupure si l'une des deux est à 10 V ; pas de coupure à 13 V / 13 V |
| `test_uninitialised_source_ignored_not_zero` | une source à 0 (lecture échouée) n'est ni prise pour un minimum ni ne masque l'autre | pas de coupure avec (0, 13 V) ou (13 V, 0) ; coupure avec (0, 10 V) ou (10 V, 0) |
| `test_no_source_no_action` | sans aucune tension valide, aucune action | relais toujours allumé avec (0, 0) |
| `test_sensors_task_measures_then_cuts` | la tâche `sensors` seule mesure puis coupe | tension simulée 12,8 V : relais allumé ; 10 V : relais coupé |
| `test_ina3221_board_address` | l'INA3221 est ouvert à l'adresse câblée sur la carte interface (A0 sur SDA) | `begin()` appelé avec 0x42 |

## test_nrg_mppt
`MpptChargerHal` (lecture échouée -> 0 et faux) et `MpptShutdownMonitor` (alerte I2C journalisée une fois par épisode).
| Test | But | Résultat attendu |
|---|---|---|
| `test_query_before_begin_fails` | un pilote non initialisé refuse de lire | `query` faux, `isAlertEnabled` faux |
| `test_query_reads_battery` | lecture de la tension batterie MPPT | `query` vrai, 12800 mV |
| `test_failed_read_zeroes_stale_voltage` | une lecture échouée ne laisse pas une ancienne tension | carte muette : `query` faux, tension remise à 0, `getSoc` faux |
| `test_soc_from_voltage` | calcul du SOC depuis la tension | `getSoc` vrai avec un SOC entre 50 et 100 % pour 12,8 V |
| `test_monitor_alerts_once_per_episode` | une seule entrée de journal par épisode d'alerte, réarmement à la fin | pas d'événement sans alerte ; +1 à l'apparition, aucun doublon ; +1 de nouveau après fin puis nouvelle alerte |

## test_nrg_relay_hal
`RelayHal` (impulsions TCA9555, échec, restauration après reset à chaud depuis le scratch, `boot_on` à froid, coupure/rallumage par tension) et logique `Relay` (override manuel, cycles périodiques).
| Test | But | Résultat attendu |
|---|---|---|
| `test_pulse_uses_set_line_for_on_and_reset_line_for_off` | allumer pulse la ligne paire (set), éteindre la ligne impaire (reset), pour chaque relais | seule la bonne broche (`1 << (2*i + (on ? 0 : 1))`) est vue haute, sortie revenue à 0, `getState` correspond |
| `test_coil_released_when_return_write_glitches` | deux retours au repos ratés après une impulsion | `setState` vrai, sortie revenue à 0 au 3e essai (bobine non alimentée) |
| `test_out_of_range_index_does_nothing` | index de relais hors plage | `setState` faux, aucune impulsion, `getState` faux |
| `test_failed_pulse_leaves_state_and_scratch_unchanged` | impulsion en échec (TCA absent) | `setState` faux ; état, drapeau de coupure et scratch inchangés |
| `test_scratch_tracks_state_and_low_voltage_flag` | le scratch reflète l'état des relais et le drapeau de sous-tension | allumés 0 et 2 : 0x05 ; coupure sous-tension du relais 2 : 0x01 \| bit 10 ; rallumage : 0x05 |
| `test_cold_boot_applies_boot_on_ignoring_scratch` | à froid, `boot_on` s'applique et le scratch aléatoire est ignoré | états = `boot_on` ; chaque relais reçoit une impulsion (même éteint) ; scratch recalculé à 0x05 |
| `test_warm_reset_restores_from_scratch_without_pulsing` | après WDT ou reset logiciel, l'état vient du scratch sans impulsion | aucune impulsion ; états du scratch (relais 1 et 4 allumés) malgré `boot_on` ; relais 4 marqué coupé par sous-tension |
| `test_begin_failure_not_initialized` | échec de `begin` sans TCA, puis récupération tardive à froid | `begin` faux, `setState` faux, `update` sans effet ; TCA revenu : `begin` vrai et `boot_on` appliqué |
| `test_cold_boot_pulse_failure_is_retried` | impulsion `boot_on` ratée à froid (glitch I2C) | `begin` faux et HAL non initialisé (réessai par `energyUpdate`) ; second `begin` vrai, `boot_on` appliqué |
| `test_update_low_voltage_cut_then_restore_pulses_and_flags` | cycle complet coupure sous-tension puis rallumage par hystérésis | coupure après debounce (ligne reset du relais 1, drapeau et bit 8 du scratch) ; entre min et restore : rien ; au-dessus de restore : rallumé, drapeau effacé |
| `test_update_manual_off_never_restored_and_zero_voltage_ignored` | un relais éteint à la main ne se rallume jamais seul ; tension 0 = pas de relevé | relais éteint à la main reste éteint à 13 V ; relais allumé reste allumé avec 0 mV |
| `test_cut_relay_survives_warm_reset_and_still_restores` | un relais coupé par sous-tension garde son drapeau après reset à chaud et se rallume ensuite | après WDT : drapeau de coupure conservé ; à 12,5 V le relais se rallume |
| `test_manual_override_blocks_automation_then_expires` | l'override manuel bloque l'automatisme puis expire (événement journalisé) | pas de coupure pendant l'override ; à l'expiration +1 événement ; ensuite coupure `LowVoltageCut` après debounce |
| `test_periodic_cycle_toggles_and_commit_restarts_timer` | cycle périodique on/off | première bascule immédiate (`Periodic`, vers off) ; phase OFF de 40 ms sans changement ; puis bascule vers on |
| `test_periodic_not_committed_retries` | impulsion échouée (pas de commit) | le changement est reproposé au tour suivant |
| `test_on_only_config_turns_on_until_cutoff` | configuration « allumé jusqu'au seuil » (on_duration > 0, off_duration = 0) | un relais éteint à la main est rallumé (`wanted` vrai) |
| `test_thresholds_zero_clears_low_voltage_flag` | seuil min à 0 (coupure désactivée) | le drapeau de coupure sous-tension est effacé |

## test_nrg_selfheal
`SelfHeal` (limite de 3 reboots) et `RadioHealth` (3 échecs de réinitialisation -> reboot, événements limités). Démarrage « à froid » : l'état statique est chargé au premier appel, l'ordre des tests compte.
| Test | But | Résultat attendu |
|---|---|---|
| `test_cold_boot_ignores_stale_counter` | après coupure d'alimentation, un compteur résiduel du scratch est ignoré | compteur de 3 ignoré : `selfHealReboot` vrai, compteur à 1 |
| `test_reboot_limit_is_three` | au plus 3 reboots d'auto-réparation consécutifs | 3 reboots acceptés (compteur 1, 2, 3), puis refus stables, compteur figé à 3 |
| `test_reboot_already_pending_rolls_back_counter` | un reboot refusé (déjà en cours) ne consomme pas le quota | second appel faux, compteur reste à 1 |
| `test_pending_refusal_keeps_winner_increment` | un refus concurrent n'annule pas l'incrément du reboot gagnant | de 1 à 2, le second appel faux laisse 2 |
| `test_tick_does_not_reset_before_ten_minutes` | pas de remise à zéro du compteur avant 10 minutes de fonctionnement | compteur reste à 2 après `selfHealTick` |
| `test_three_failed_reinits_trigger_one_reboot` | 3 échecs consécutifs de réinitialisation radio déclenchent un reboot | pas de reboot après 2 échecs ; compteur à 1 après le 3e ; +2 événements (REINIT limité à 1/h, DEAD_REBOOT journalisé) |
| `test_success_resets_failure_streak` | une réinitialisation réussie remet la série d'échecs à zéro | 2 échecs, 1 succès, 2 échecs : aucun reboot |
| `test_ok_resets_failure_streak_and_radios_are_independent` | `radioHealthOk` remet la série à zéro et chaque radio a son compteur | aucun reboot (compteur 0) malgré 3 échecs répartis entre APRS et mesh |
| `test_rearmed_event_rate_limited` | l'événement « radio réarmée » est limité par radio | 3 appels mesh : +1 événement ; un appel APRS : +1 de plus |
| `test_dead_radio_at_reboot_limit_stays_up` | radio morte avec quota de reboots épuisé : pas de reboot | compteur reste à 3 après 4 échecs, aucun `RADIO_DEAD_REBOOT` au journal |

## test_nrg_selfheal_warm
`SelfHeal` après un reset à chaud.
| Test | But | Résultat attendu |
|---|---|---|
| `test_warm_reset_keeps_counter_and_enforces_limit` | après un reset watchdog le compteur du scratch est conservé (sinon la limite de 3 ne tiendrait jamais) | compteur à 3 : `selfHealReboot` refusé, compteur reste à 3 |

## test_nrg_watchdog
Comptage des reboots watchdog (`watchdogEarlyInit`) heartbeat par tranches (`sleepWithHeartbeat`) et attente radio (`waitRadio433Irq`).
| Test | But | Résultat attendu |
|---|---|---|
| `test_wdt_reset_increments_counter` | chaque reset watchdog incrémente le compteur du scratch | 1 puis 2 ; chien non désarmé |
| `test_other_reset_clears_counter` | tout autre reset (mise sous tension, logiciel, broche RUN) remet le compteur à zéro | compteur et scratch à 0, non désarmé |
| `test_too_many_only_after_five_consecutive` | les essais ne sont espacés qu'à partir du 6e reboot watchdog consécutif | 5e : mode normal ; 6e : essais espacés |
| `test_watchdog_stays_armed_after_too_many_reboots` | le chien reste armé même après trop de reboots : un blocage dans `setup()` réessaie sans fin | armement à 8000 ms |
| `test_blocked_task_retries_once_per_hour_after_too_many` | après trop de reboots, une tâche bloquée redémarre la carte une heure après le boot, pas avant ; sinon tout de suite | 59 min : chien nourri ; 60 min : non ; tâches saines : toujours ; compteur normal : non nourri |
| `test_voluntary_reboot_is_not_a_crash` | un reboot volontaire sous le watchdog du bootloader (slot à l'essai après un ota) n'est pas un plantage | compteur à 0 ; un vrai reset watchdog ensuite compte 1 |
| `test_radio_wait_ignores_other_notifications` | `waitRadio433Irq` : `send()` notifie la même tâche, ce n'est pas la fin du paquet FSK | 5 notifications : attend toujours ; drapeau levé : vrai |
| `test_radio_wait_times_out_despite_notifications` | les notifications ne prolongent ni ne coupent le délai | faux après 300 ms (295 à 450) |
| `test_radio_long_wait_beats` | une écoute longue bat pour le watchdog (seuil 90 s) | heartbeat rafraîchi à 5,15 s d'une attente de 5,3 s |
| `test_sleep_zero_returns_without_heartbeat` | une attente nulle ne bat pas | heartbeat inchangé à 0 |
| `test_short_sleep_beats_at_end` | une attente courte bat à la fin | durée >= 55 ms (pour 60 ms) et heartbeat daté de la fin |
| `test_long_sleep_beats_every_five_seconds` | un long intervalle rafraîchit le heartbeat toutes les 5 s (sinon le seuil de 30 s ferait redémarrer la carte) | à 5,15 s d'une attente de 5,3 s : heartbeat non nul et vieux de moins de 400 ms |

## test_radio_health
Décodage de l'état de la puce radio SX126x (`radioChipState`).
| Test | But | Résultat attendu |
|---|---|---|
| `test_chip_state` | classer l'octet de statut de la puce | 0x52 : `Rx` ; 0x2A (STDBY_RC) et 0x6C (TX) : `NotRx` ; 0x00 et 0xFF : `Dead` |

## test_relay
Logique `Relay` : coupure sous-tension avec debounce, hystérésis, override manuel, cycles et impulsion I2C en échec (temps réel de `millis()`).
| Test | But | Résultat attendu |
|---|---|---|
| `test_cutoff_after_debounce` | coupure confirmée après le debounce | pas de coupure à l'armement ; après 80 ms coupure demandée (`wanted` faux) |
| `test_no_cutoff_before_debounce` | pas de coupure avant la fin du debounce | deux relevés immédiats : aucune coupure |
| `test_no_restore_without_periodic` | un relais éteint ne se rallume pas à tension revenue sans cycle périodique | aucun changement, `wanted` faux à 13 V |
| `test_no_cutoff_if_voltage_recovers` | tension remontée avant la fin du debounce : annulation | pas de coupure ; le debounce repart de zéro ; relais toujours allumé |
| `test_restore_after_cutoff` | rallumage après une coupure, au-dessus de la tension de restauration | à 12,5 V : armé puis, après 80 ms, `wanted` vrai ; drapeau de sous-tension effacé |
| `test_no_restore_between_min_and_restore` | pas de rallumage dans la zone d'hystérésis | à 11,5 V aucun changement, drapeau de coupure conservé |
| `test_manual_off_not_restored` | un relais éteint à la main n'est jamais rallumé par la tension | aucun changement à 13 V, `wanted` faux |
| `test_manual_override_forever_never_expires` | `RELAY_OVERRIDE_FOREVER` n'expire jamais, un override fini oui | override infini toujours actif, override de 10 ms expiré après 40 ms |
| `test_periodic_does_not_restore_low_voltage_cut` | le cycle périodique ne rallume pas un relais coupé par sous-tension | aucun changement à 11,5 V, `wanted` faux |
| `test_failed_pulse_keeps_state_and_logs_nothing` | impulsion I2C en échec : état et drapeau inchangés, aucun événement, coupure rejouée au retour du bus | pendant la panne : relais allumé, pas de drapeau, nombre d'événements constant ; bus revenu : relais éteint et drapeau posé |

## test_settings_registry
Registre des réglages (`SettingsRegistry`) : cohérence des bornes et analyse des booléens.
| Test | But | Résultat attendu |
|---|---|---|
| `test_ranges_are_coherent` | détecter min > max ou défaut hors plage pour chaque clé bornée | pour chaque clé : min <= max et valeur par défaut dans [min, max] |
| `test_bool_parsing` | une valeur booléenne non reconnue est refusée et la précédente conservée | « TRUE » donne true, « off » donne false, « yes » refusé et la valeur reste true |

## test_vedirect
Analyseur de trames texte VE.Direct du Victron (`VeDirectParser`).
| Test | But | Résultat attendu |
|---|---|---|
| `test_valid_block_applied` | un bloc valide renseigne les valeurs | V 12800 mV, I -180 mA, VPV 18000 mV, PPV 6 W, CS 3, SOC 850 pour mille |
| `test_bad_checksum_ignored` | un bloc à checksum faux ou tronqué est rejeté et le suivant repart proprement | valeur 12800 conservée après le bloc corrompu ; bloc amputé d'un octet rejeté ; bloc suivant accepté (12700) |
| `test_unknown_label_no_effect` | une étiquette inconnue (FW, SER#, ERR) n'écrit dans aucun champ | seule V est renseignée ; `has_i`, `has_vpv`, `has_cs`, `has_soc` faux |
