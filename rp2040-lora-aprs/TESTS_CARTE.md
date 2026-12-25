# Répéteur APRS/MeshCore : reste à faire et tests sur carte

## Reste à faire

### Dans le code

- [x] Review du code touchant à FreeRtos (communication entre tâches, bloquages etc)
- [x] Fréquence CPU réduite pour consommer moins : abandonné, on reste à 133 MHz. Mesuré le 2026-12-25 avec `scripts/cpu_probe` **sur le Waveshare RP2040-LoRa alimenté en USB (5 V), radio en reset, sans FreeRTOS** : pas la carte finale, seuls les écarts de courant sont à retenir (phase de lecture, repos ou calcul, non notée)

  | CPU | Annonce MeshCore (Ed25519) | Empreinte (SHA256) | Courant USB |
  |---|---|---|---|
  | 133 MHz | 380 ms | 0,28 ms | 35 mA |
  | 96 MHz | 527 ms | 0,39 ms | 29 mA |
  | 48 MHz | 1060 ms | 0,79 ms | 19 mA |

  À 48 MHz, la tâche mesh serait bloquée plus d'une seconde par annonce nouvelle (un paquet reçu entre-temps peut être écrasé), pour environ 0,1 à 0,16 Ah/jour gagnés côté 12 V (estimation). À revoir seulement si le bilan solaire d'hiver l'exige : 96 MHz serait le compromis

- [x] OTA radio FSK : avec un émetteur décalé de 8,5 kHz (testeur), rien n'est reçu à 50 kbit/s et moins. Cause probable, non vérifiée : déviation (`ImageFsk.cpp`) trop petite devant l'écart, le SX126x n'ayant pas de correction de fréquence en FSK (élargir le filtre seul ne suffirait pas). Avec un E22 à TCXO, seul 12 kbit/s resterait juste. Accepté tel quel : 100 kbit/s (défaut) suffit
- [ ] APRS : « Radio hors RX depuis plus de 8000 ms » à chaque première rafale de balises (faux positif, `err_flags` reste levé dans `json`)

### Alimentation du BeagleBone : watchdog côté carte (à réfléchir)

La carte coupe l'alimentation de la BBB si elle ne reçoit plus rien d'elle par USB pendant 5 min. Un seul mécanisme
couvre la fin de cycle (`poweroff`, puis silence), la BBB figée et le câble USB débranché. Toute commande reçue en
USB vaut signe de vie : le tableau de bord envoie déjà `json` toutes les 30 s tant que la BBB reste allumée.

Décidé : la BBB est alimentée par le relais 3 (RLY3, +5 V commuté sur K9) ; en sous-tension, la carte la prévient
60 s avant de couper.

- [ ] Câbler la BBB sur K9 ; la voie 3 de l'INA (5 V) permet de mesurer sa consommation
- [ ] Firmware : minuteur armé à l'allumage de la BBB, relancé à chaque commande USB ; à échéance, couper. Il repart

  de zéro après un reboot du RP2040 si le relais est resté fermé. Rallumage à l'heure du cycle suivant
- [ ] Le délai (5 min) doit dépasser le plus long silence d'un cycle (attente du lien et `rsync`, au plus `MAX_S`

  = 240 s) ; sinon `cycle.sh` doit interroger la carte entre deux étapes
- [ ] Firmware, sous-tension : pour le relais 3 seulement, ajouter `bbb_off_s` (secondes restantes, `null` sinon) à la

  fin du `json`, puis couper 60 s plus tard, que la BBB réponde ou non. Les autres relais coupent comme aujourd'hui
- [ ] BBB : à la lecture de `bbb_off_s`, le tableau de bord lance `poweroff` (il lit toutes les 30 s). Pendant un

  cycle il est arrêté : `cycle.sh` doit aussi le lire, sinon la coupure est franche
- [ ] Firmware : l'allumage horaire ne rallume jamais un relais coupé par la sous-tension ou éteint à la main

  (`relay 3 off`) ; au rétablissement par hystérésis, le minuteur est réarmé
- [ ] `cycle.sh` : `MAX_S` (240 s) ne doit plus couper une maintenance (aujourd'hui `MAINT_MIN` n'est jamais atteint,

  sauf batterie pleine)
- [ ] Mesurer la consommation de la BBB éteinte mais alimentée (jusqu'à 5 min par cycle)
- [ ] Cas à tester : BBB figée, USB débranché, reboot du RP2040 pendant un cycle, BBB maintenue allumée des heures

### Pour un déploiement sans encombres

- [ ] Préparer un scénario de test avec le vrai matériel (voir ci-dessous)
- [ ] Mettre des tests unitaires afin de pouvoir tester sans matériel (en place : `pio test -e native_test`, à étendre)

## Tests sur carte avant de monter

Conventions : `>` = commande tapée sur le CLI série (USB, 115200). Les mesures de tension/courant ne s'affichent qu'en
`set system.log_level trace` (lignes `[SENSORS] INA Bat:…` et `MPPT Bat:…`) ou via `history`. Pour accélérer les tests
d'énergie : `set energy.poll_interval 2000` et `set relay.N.debounce_ms 5000` (remettre ensuite). Un test marqué
**(échec attendu)** vise un défaut repéré à la lecture du code : le confirmer sur carte, puis corriger.

### Matériel nécessaire

- Alimentation de labo réglable 0-15 V / 3 A avec limitation de courant (simule la batterie plomb 12 V) ; une seconde voie pour l'entrée panneau du MPPT/Victron
- Multimètre + ampèremètre (calibres mA et A) ; idéalement un enregistreur de courant (wattmètre USB, ou shunt + oscilloscope) pour la consommation au repos et en émission
- Oscilloscope ou analyseur logique (impulsions relais 150 ms, bus I2C)
- 2 charges fictives 50 Ω ≥ 5 W (433 et 868) + atténuateurs 30-40 dB pour brancher un SDR derrière, ou antennes réelles dehors
- SDR (RTL-SDR) avec `rtl_433` (trames WH65B), mesure de fréquence/puissance relative
- Second poste LoRa APRS 433 (tracker/iGate LoRa ou APRSdroid + TNC LoRa) pour émettre trames, messages, requêtes ; accès aprs.fi si un iGate voisin entend
- Nœud MeshCore 868 + application compagnon (connexion admin) ; si possible un second répéteur MeshCore
- Station météo WH65B alimentée
- Toutes les cartes I2C (EEPROM, RTC, INA3221, MPPT, BME280, TCA9555) sur connecteurs démontables ; fils dupont, résistance 1 kΩ, pince crocodile
- Câble VE.Direct ↔ UART (Serial1) si Victron ; carte MPPT MakePower si utilisée
- Congélateur (−18 °C) ou bombe de froid, thermomètre
- PC : terminal qui journalise avec horodatage (`picocom --logfile`), `scripts/dump_eeprom_csv.sh`

**Sécurité RF : ne jamais émettre sans antenne ou charge 50 Ω sur CHACUNE des deux radios** (433 : E22-400M33S ≈ 2 W à
`radio.aprs.power 22` ; 868 : E22-900M30S ≈ 1 W). Le firmware émet tout seul (balises 90 s après le boot, advert MeshCore,
relais) : brancher les charges AVANT la première mise sous tension. Aucun test « antenne absente » n'est prévu : un PA
qui émet à vide peut griller.

### 1. Flash, premier démarrage, chargement de la config

- [x] Le boot atteint la CLI avec la RTC montée : « Prêt. Tapez 'help'. » en moins de 10 s, aucun reboot en boucle (non testable en natif : l'ordre d'initialisation des globales entre `variant/target.cpp` et `main.cpp` n'existe que sur la cible ; ancien défaut : RTC construite avant `i2c_bus`, `Wire` nul, carte figée après « EEPROM M24M01 OK »)
- [x] Décimaux : `get radio.aprs.freq` = `433.7750` (pas vide), `set radio.aprs.freq 434.0`, `save`, reboot → toujours `434.0000` et aucun « Ligne ignorée » au boot ; `json` et `get aprs.latitude` affichent des nombres (non testable en natif : sans `-Wl,-u,_printf_float`, `%f` renvoie une chaîne vide sur la carte, les réglages décimaux sauvés étaient perdus au reboot)
- [ ] Flash effacé (`pio run -t erase` puis flash de `full_image.py`, pas `pio run -t upload` : le slot n'a pas de boot2) et EEPROM vierge : « Aucune config trouvée, défauts chargés », « Génération nouvelle identité », boot complet sans reboot
- [ ] Flash effacé mais EEPROM avec une config : « Chargée depuis EEPROM (copie vers LittleFS) », `get aprs.callsign` = valeur d'avant
- [x] Boot normal : « Chargée depuis LittleFS », « CONFIG 93 paramètres, log=info, aprs=on, mesh=on »
- [x] Radio 433 = SX1268 (E22-400M33S) : « Init radio 433 OK » (avant : `Init radio 433 FAIL`, code -2 CHIP_NOT_FOUND car RadioLib attendait un SX1262) ; `scripts/radio_probe` voit les deux radios ; plancher de bruit 433 ≈ -110 à -100 dBm ; puissance émise à `radio.aprs.power` 22 mesurée au wattmètre/SDR sur charge 50 Ω (la table PA RadioLib reste celle du SX1262 : écart éventuel à noter)
- [x] Log de boot complet : « EEPROM M24M01 OK », « Horloge RP2040 synchronisée… », « Init radio 868 OK », « Init radio 433 OK », « Repeater ID », « INA3221 OK », « MPPT charger OK » (ou repli), « BME280 OK », « Historique EEPROM: N slots », « Log événements EEPROM: N slots », « Création des tasks », « Watchdog matériel armé (8000 ms) », « Prêt. Tapez 'help'. »
- [x] Durée du boot chronométrée (attendu < 10 s : 2 s d'attente USB + 3 s de détection VE.Direct) ; aucune étape seule > 8 s
- [ ] Démarrage sur l'alimentation seule, USB débranché : la carte tourne (balise reçue 90 s après), aucun blocage sur le port série
- [x] Après chaque flash d'un firmware dont `Settings` a changé : `defaults` → « Défauts chargés (non sauvé) », `save` → « Sauvegardé », `reboot`, `list` sans valeur absurde
- [x] Même « Repeater ID » MeshCore après `reboot`, après coupure d'alim, après `defaults`+`save` *(banc : identique après `reboot` et `defaults`+`save`, et coupure)*

### 2. Commandes CLI générales

- [x] `help` → les 6 lignes d'aide ; `version` → « v0.1.0 / MC … | … | F4HVV » + Up/Heap ; `uptime` → secondes croissantes
- [x] `freemem` → « Heap: N » (noter la valeur de référence au boot + 5 min) *(banc : ≈ 23 700 octets libres avec les deux radios)*
- [ ] `json` (USB) → une ligne JSON valide (`python3 -m json.tool`), tensions batterie/solaire cohérentes avec `history`, `outside` à `null` sans station météo ; par radio → « Série uniquement » ; `aprs.tx`/`rx` et `mesh.pkt_rx` augmentent avec le trafic réel, `aprs.noise_floor` et `mesh.noise_floor` : proches des valeurs de `stats-radio` MeshCore (868) et plausibles en 433 (≈ -110 à -100 dBm), 0 seulement juste après le boot ; `mesh.neighbours` : répéteurs voisins réels (nom, SNR, position) comparés à la liste de l'app MeshCore ; `aprs.heard` : indicatifs entendus en vrai avec âges et compteurs horaires cohérents avec `?APRSH` ; `logs.error`/`warn` cohérents avec les lignes vues sur le port série
- [x] `list` → 93 clés avec valeurs et plages `[min..max]`
- [x] Commande inconnue `foo` → log W « Commande inconnue: foo (tapez 'help') » ; ligne vide ignorée ; espaces en tête tolérés (``   uptime``)
- [x] Ligne > 160 caractères → tronquée, pas de plantage ; fins de ligne CRLF (terminal Windows) acceptées
- [x] Coller 20 commandes d'un coup (`uptime` ×20) → 20 réponses, pas de reboot watchdog
- [x] `get` d'une clé inconnue → « Inconnue: x » ; `set aprs.comment` sans valeur → « Usage: set <key> <value> »
- [x] `reboot` → « Redémarrage... », redémarrage en ~0,1 s ; coller `reboot` deux fois → « Redémarrage déjà prévu »
- [x] `dfu` → le lecteur RPI-RP2 apparaît sur le PC ; sortie par reflash ou coupure d'alim (sur site : carte perdue jusqu'à une coupure, cf. §18)

### 3. Réglages : saisie, validation, persistance

- [x] Chaîne : `set aprs.comment Digi test 1` → espaces conservés ; chaîne trop longue (40 car.) → tronquée à 31 sans écraser la clé suivante (`get aprs.altitude` inchangé)
- [x] `set aprs.callsign F4HVV-15ABC` → tronqué à 9 caractères (vérifier ce qui part en balise) *(banc : tronqué à `F4HVV-15A`, indicatif invalide émis tel quel : aucune validation)*
- [x] Flottant : `set aprs.latitude 45.1234` OK ; `91` → « Hors limites » ; `abc` → « Nombre invalide » ; `45,12` (virgule) → refusé
- [ ] Entier : `set aprs.symbol #` → « Entier invalide » (il faut le code ASCII : `set aprs.symbol 35`) ; vérifier le symbole sur aprs.fi *(banc : refus et code 35 vus, symbole non vérifié sur aprs.fi)*
- [x] Entier hors plage : `set aprs.interval.position 59999` et `set radio.aprs.sf 13` → « Hors limites » ; `-1` sur un uint32 → refusé
- [x] Booléen : `set aprs.digipeat off`/`on`/`0`/`1`/`TRUE` acceptés ; `oui` → « Booléen invalide 'oui' (true/false) »
- [x] Énumération : `set system.log_level debug` → « Log: debug » immédiat ; `verbose` → « Invalide 'verbose', choix: none/error/warn/info/debug/trace »
- [x] Clé inconnue `set foo 1` → « Inconnue: foo »
- [x] `set` sans `save` puis `reboot` → ancienne valeur ; avec `save` → nouvelle valeur conservée après reboot ET après coupure totale *(banc : reboot et coupure totale vérifiés)*
- [ ] `save` avec l'EEPROM débranchée → « Sauvegardé » (LittleFS seul), puis EEPROM rebranchée + `save` → copie EEPROM à jour (test §1 n° 2)
- [x] `set aprs.enabled false` ou `set mesh.enabled false` → « Reboot requis », rien ne change avant `save`+`reboot` ; valeur invalide (`maybe`) → refusée
- [ ] Réglages croisés non vérifiés : `set relay.1.min_mv 12500` + `set relay.1.restore_mv 12000` accepté → observer le comportement (oscillation ?) puis décider d'une validation *(banc : accepté, pas d'oscillation observable sans alim réglable)*
- [ ] `set energy.mppt_pwr_on_mv 12000` avec `mppt_pwr_off_mv 12500` (on < off) accepté → comportement de la carte MPPT à observer *(banc : accepté, pas de carte MPPT sur le banc)*
- [ ] Fichier `/settings.txt` (texte `clé valeur`, réglages modifiés seulement) : premier boot après la mise à jour depuis le format binaire → « Aucune config trouvée, défauts chargés » (pas de reprise : à refaire à la main), `/settings.bin` supprimé ; réglages modifiés + `save` + reboot → « Chargée depuis LittleFS », valeurs gardées ; LittleFS effacé → « Chargée depuis EEPROM (copie vers LittleFS) », valeurs gardées
- [ ] Coupure pendant `save` (plusieurs essais, alimentation coupée juste après la commande) → au boot, anciens ou nouveaux réglages complets, jamais un mélange ni les défauts
- [x] `aprs.latitude 45.123456` + `save` + reboot → même valeur au 6e chiffre (`get` n'en affiche que 4 : vérifier dans la balise)
- [x] `defaults` sans `save` puis `reboot` → config d'avant ; noter que `defaults` n'applique ni niveau de log ni radio ni seuils MPPT avant reboot

### 4. Horloge (RTC RX8025T)

- [x] `clockdate 20/12/26 14:30:00` → « RTC: 20/12/2026 14:30:00 UTC », horodatage des logs à jour
- [x] Format faux `clockdate 2026-12-20` → « Usage: clockdate JJ/MM/AA HH:MM:SS » ; date impossible `31/02/26 25:00:00` → observer (refusée : « Usage »)
- [x] `reboot` puis coupure d'alim de 5 min → heure conservée (sauvegarde RTC), « Horloge RP2040 synchronisée depuis la puce RX8025T » *(banc : heure conservée au reboot et après 6 min de coupure ; ligne de log au boot non vue)*
- [ ] Sauvegarde RTC vidée (pile/supercap retirée, alim coupée) → « heure non fiable (VLF) » ; `wx` part sans horodatage ; `clockdate` efface le VLF
- [ ] RTC débranchée au boot → « Puce RX8025T non détectée » ; rebranchée à chaud → synchronisée dans la minute (relance toutes les 60 s)
- [ ] Dérive sur 72 h comparée à un PC NTP (attendu : quelques secondes)
- [ ] `mesh clock` affiche la même heure ; `mesh time <epoch futur>` puis coupure d'alim totale de 5 min → l'heure est conservée (la RX8025T est écrite aussi : « Horloge RP2040 synchronisée depuis la puce RX8025T » au boot, heure = celle envoyée + temps écoulé) *(banc : même heure ; `mesh time` + coupure à faire)*
- [ ] Idem par l'appli MeshCore connectée en admin (`time <epoch>` ou `clock sync`) → RTC à jour après coupure ; `time` dans le passé → « clock cannot go backwards », RTC inchangée

### 5. EEPROM : historique télémétrie et journal d'événements

- [ ] `history` → en-tête « Historique: N/M records » + dernière ligne CSV ; `history 10` → 10 lignes ; valeurs bat_mV cohérentes avec le multimètre *(banc : en-tête et 10 lignes vus, pas de multimètre)*
- [x] `set system.telemetry_log_interval 10000` → un record toutes les ~10 s (avec `energy.poll_interval 2000` : le relevé n'est pas plus fin que ce réglage) (`history 3`), puis remettre 300000
- [x] `set system.telemetry_log.enabled false` → plus aucun record ; `true` → reprise
- [x] `history clear` → « Historique effacé », compteur à 0, persistant après reboot
- [x] `./dump_eeprom_csv.sh /dev/ttyACM0 history 5` → CSV de 5 lignes ; dump complet chronométré (~10 s)
- [x] `eventlog 20` → événements produits pendant les tests (codes lisibles, horodatage UTC correct) ; `eventlog clear` ; `./dump_eeprom_csv.sh … eventlog`
- [ ] `history 3`, `eventlog 3`, puis `dump` des deux : même sortie qu'avant (les deux commandes partagent maintenant leur code). SDA du bus 3,3 V à la masse puis `history clear` : « Historique : échec de l'effacement » ; bus rétabli, `history 3` montre toujours les records
- [x] `set system.event_log.enabled false` puis `relay 1 on` → aucun événement ajouté ; remettre `true`
- [x] Coupure d'alim → nombre de records identique au redémarrage (« Historique: N/M records ») *(banc : identique après reboot et coupure)*
- [ ] EEPROM absente au boot → « EEPROM non détectée », `history` → « Historique indisponible », `eventlog` → « Eventlog indisponible », reste du firmware normal
- [ ] EEPROM débranchée à chaud → « Erreur écriture record » en W au prochain enregistrement, pas de blocage ; rebranchée → écritures reprises
- [x] Station météo éteinte ou muette > 3 × `weather.wh65b.interval` → les records suivants ont `temp_out` et `hum_out` vides dans `history` (sentinelle INT16_MIN / 0xFF en binaire) ; station rallumée → valeurs revenues *(banc : `temp_out`/`hum_out` vides, écoute à 436 MHz)*
- [ ] Après flash de ce firmware sur une carte déjà en service : « Historique initialisé » (l'historique repart à zéro, la zone a bougé) ; la capacité passe de 5049 à 4956 records (zone des réglages portée à 3 Ko) ; copie MeshCore aussi déplacée : réécrite dès ce boot (log « Copie EEPROM MeshCore mise à jour »)
- [x] À distance (APRS/MeshCore) : `history` → dernier record seul ; `history 5` → « Distant: dernier seul » ; `history dump` → « Série uniquement » (idem `eventlog`)

### 6. Mesures d'énergie et capteurs

- [x] Carte interface : « INA3221 OK » au boot (adresse 0x42, A0 relié à SDA)
- [ ] Carte interface : relais 1 à 4 commandés par `relay N on|off` (TCA9555 0x20 sur Wire1, GP26/GP27) : clic et tension sur K6, K7, K9, K10 ; analyseur logique sur GP26/27 pendant l'impulsion
- [ ] INA3221 voie 1 (batterie) : tension à ±1 % du multimètre, courant à ±5 % de l'ampèremètre (shunt 33 mΩ) au repos, en TX 433, en TX 868
- [ ] INA3221 voie 2 (panneau) et voie 3 (5 V carte) cohérentes avec le multimètre
- [ ] Carte MPPT : tension/courant batterie et panneau (trace `MPPT Bat:`) cohérents avec le multimètre, panneau simulé par la seconde voie de l'alim
- [ ] Victron branché avant le boot (MPPT absent) → « VE.Direct OK », V/I batterie, V/P panneau cohérents avec l'afficheur VictronConnect ; SOC repris si shunt Victron
- [ ] Victron branché après le boot → non détecté jusqu'au prochain reboot (détection au boot seulement) : à savoir
- [ ] MPPT et Victron tous deux présents → MPPT retenu ; aucun des deux → « repli sur l'INA3221 » ; rien du tout → « Aucun chargeur solaire détecté », statut APRS « UNK »
- [ ] BME280 : température à ±1 °C du thermomètre, humidité plausible, pression ≈ pression station locale *(banc : 19,2 °C et 1005 hPa, station météo 19,6 °C ; humidité 81 % contre 55 % à la station, à vérifier)*
- [ ] BME280 absent et station muette → `wx` répond « Échec envoi météo », rien n'est émis ; BME280 absent et station reçue → trame sans champ pression ; station muette et BME280 présent → trame avec la seule pression (`t...`, ni température ni humidité du boîtier)

### 7. Relais (TCA9555, relais bistables)

- [ ] `relay 1 on` / `relay 1 off` → « Relais 1=ON (manuel) », bascule au multimètre (continuité) ; idem relais 2, 3, 4 ; événement RELAY_MANUAL_SET *(banc : réponses et événements vus sur les 4, pas de multimètre)*
- [ ] Oscilloscope sur une ligne set/reset : impulsion unique de 150 ms, ligne revenue au repos ensuite
- [x] `relay 0 on`, `relay 5 on`, `relay 1 toggle`, `relay 1` → message d'usage, aucun relais ne bouge
- [ ] `relay 1 auto` → « Relais 1=auto », événement RELAY_MANUAL_CLEARED (data1=0), impulsion de confirmation dans l'état courant *(banc : réponse et événement vus, impulsion non observée)*
- [ ] Tâche `energy` fusionnée dans `sensors` : tension abaissée sous `min_mv` → relais coupé après `debounce_ms`, au plus un `energy.poll_interval` de retard ; 30 min avec `energy.poll_interval 1000` sans « Tâche sensors bloquée »
- [x] `set energy.relay_manual_timeout_ms 60000`, `relay 1 off` → ~60 s après « override manuel expiré », RELAY_MANUAL_CLEARED data1=1, le relais rend la main à l'automatisme
- [x] `set energy.relay_manual_timeout_ms 0` (« 0 = jamais » selon Settings.h), `set relay.1.on_duration_ms 60000`, `relay 1 off` → doit rester OFF
- [ ] Sous-tension : alim 12,5 → 11,7 V → après debounce « Sous-tension (… &lt;= 11750mV …) : coupure relais N » pour les 4 relais, LOW_VOLTAGE_CUTOFF avec la tension *(banc : coupure et LOW_VOLTAGE_CUTOFF vus sur l'entrée INA flottante ≈ 1,4 V, rampe à faire)*
- [ ] Hystérésis : 11,9 V → reste coupé ; 12,1 V → « rallumage relais N », LOW_VOLTAGE_RESTORE
- [ ] Creux plus court que le debounce (11,5 V pendant 3 s avec debounce 5 s) → aucune coupure
- [ ] Relais éteint à la main puis sous-tension puis retour de la tension → reste éteint (seul ce que la sous-tension a coupé est rallumé)
- [ ] `relay 1 on` pendant une sous-tension → reste ON jusqu'à expiration de l'override (priorité au manuel : risque pour la batterie à connaître)
- [ ] Cycle périodique : `set relay.2.on_duration_ms 60000` + `set relay.2.off_duration_ms 120000` → 1 min ON / 2 min OFF, log « cycle périodique inversé » *(banc : passage ON vu, cycle complet impossible : sous-tension du banc)*
- [ ] Sous-tension pendant le cycle → coupure ; retour de la tension → le cycle repart en phase ON
- [ ] `on_duration_ms` seul (off = 0) → « allumage jusqu'a cutoff », reste ON jusqu'à une sous-tension
- [ ] `set relay.3.boot_on false`, `save`, coupure totale 10 s → au rallumage relais 3 OFF, les autres ON (multimètre)
- [ ] Reboot à chaud (`reboot`) : un relais mis OFF reste OFF, aucune impulsion vers `boot_on`
- [ ] Coupé par sous-tension, puis `reboot`, puis tension remontée → rallumé (le drapeau « coupé par sous-tension » survit au reboot à chaud)
- [ ] TCA9555 absent → `relay 1 on` → « Relais: échec de l'impulsion (TCA9555 absent ou en erreur) », aucun événement, pas de log à chaque poll
- [x] Booléens de télémétrie APRS WiFi/Cam/Pi = états des relais 1/2/3
- [ ] Relais 1 coupé par sous-tension, `relay 1 auto`, puis tension remontée au-dessus de `restore_mv` → relais 1 rallumé
- [ ] SDA de Wire1 (GP26) à la masse pendant la mise sous tension, relâché ensuite → sous ~60 s « Relais (TCA9555) récupérés après échec au boot », chaque relais dans son état `boot_on` (multimètre)
- [ ] SDA de Wire1 à la masse un bref instant pendant une impulsion (analyseur logique) → ligne set/reset revenue à 0, aucune autre ligne ne monte

### 8. APRS 433 MHz

- [x] 90 s après le boot : position, +5 s les 4 trames de paramètres télémétrie (PARM/UNIT/EQNS/BITS), +3 s la météo ; reçues par le second poste
- [ ] Position sur aprs.fi : coordonnées, altitude, symbole, commentaire, chemin WIDE1-1
- [x] `beacon` → « Position envoyée » + trame reçue ; `wx` → « Météo envoyée », pression BME280 (+ température/humidité/vent/pluie de la WH65B si valide), horodatage seulement si RTC valide *(banc : `wx` avec la station : humidité de la station, pas celle du boîtier)*
- [x] `set aprs.interval.telemetry 60000` → trame T# chaque minute, numéro de séquence incrémenté, valeurs BattV/SolV/BattI/SolI/HumP justes, chemin `aprs.pathTelemetry`
- [x] `set aprs.interval.position 60000` et `aprs.interval.weather 60000` → pris en compte à chaud (≤ 10 s), sans reboot
- [ ] Statut (lab) : 12,6 V → « OK » au premier passage ; 11,75 V → « LOW » ; 11,55 V → « CRIT » ; remontée 11,70 V → reste CRIT, 11,9 V → « OK » (hystérésis 5 %) ; une trame par transition
- [x] Statut inchangé → renvoyé au bout de `aprs.interval.status` (tester à 60000)
- [x] `send aprs >Test` → « Envoyé », trame `F4HVV-15>APRS,WIDE1-1:>Test` reçue ; ``send aprs `` vide → « Échec envoi » *(banc : « Envoyé » et « Échec envoi » vus, réception à refaire)*
- [x] Coller 20 `send aprs >n` → les 16 premiers en file, ensuite « Échec envoi » et « Queue TX pleine » ; tout part ensuite dans l'ordre
- [x] Digipeater : trame du second poste en WIDE1-1 → répétée sous 0,1-0,5 s + temps d'antenne, chemin `F4HVV-15*`, log « Digipeat … »
- [x] Trame en WIDE2-2, trame sans chemin, trame déjà consommée (WIDE1*), trame avec notre indicatif en source → comportement conforme (seules les deux premières répétées si la lib le prévoit)
- [x] Même trame deux fois en < 30 s → répétée une fois ; après 30 s → répétée de nouveau
- [x] `set aprs.digipeat false` → plus rien répété ; `true` → reprise
- [x] Trame tierce partie (`}…`) → décision sur le chemin de l'enveloppe extérieure
- [x] Requêtes générales `?APRS?`, `?WX?`, `?IGATE?` → aucune réponse, mais digipeatées
- [x] Requête dirigée `:F4HVV-15 :?APRSP` → position ; `?WX` → météo ; `?PING?` / `?APRST` → message avec le chemin de la requête ; non répétées
- [x] `?APRSS` → statut ; `?APRSD` → `Directs=…` (stations entendues sans digipeater, 30 min) ; `?APRSH INDICATIF` → `INDICATIF HEARD: n n . …` (8 dernières heures), suivi de la position de la station en objet si elle en a émis une ; rien à dire → silence
- [x] Message `:F4HVV-15 :version{12` → « ack12 » puis réponse avec la version ; sans `{id` → réponse sans ack
- [x] Message pour un autre indicatif → pas exécuté, digipeaté s'il a un chemin
- [ ] Commande distante inconnue avec `{id` → un seul ack, aucune réponse, log « Commande inconnue de … » ; `help` à distance → aucune réponse
- [ ] Même message `:F4HVV-15 :beacon{21` deux fois en < 30 s → un seul ack, une seule balise ; avec `{22` → de nouveau ack et balise
- [x] Commandes distantes : `get aprs.callsign`, `set aprs.comment X` (« … (non sauvé) »), `save`, `relay 2 off`, `uptime`, `freemem`, `beacon`, `wx`, `history`, `eventlog` → réponses reçues
- [x] `reboot` à distance → réponse reçue AVANT le redémarrage (délai 10 s)
- [x] `list` à distance (réponse > 100 car.) → tronquée proprement, pas de plantage ; réponse > 67 car. : vérifier ce que reçoit le poste
- [ ] `set radio.aprs.freq 433.800` → balise suivante sur 433,800 au SDR ; retour 433.775
- [ ] `set radio.aprs.power 10` puis `22` → ~12 dB d'écart au SDR (derrière atténuateur) ou au wattmètre
- [x] `set radio.aprs.sf 9` → plus rien reçu du second poste (SF12) ; retour à 12 → réception OK
- [x] `set radio.aprs.cad true` + second poste qui émet en continu → émission retardée puis forcée après le délai max ; remettre `false` *(banc : émission forcée, 8,4 s temps d'antenne compris)*
- [ ] `set radio.aprs.int_thresh 10` → trafic normal toujours reçu ; consommation au repos mesurée (scrutation 50 ms) ; remettre 0 *(banc : trafic reçu, consommation non mesurée)*
- [ ] `set radio.aprs.agc_reset 60` → réception inchangée sur 1 h ; remettre 0
- [ ] Fréquence porteuse au SDR à ±2 kHz de 433,775 MHz (TCXO) *(banc : à 434,000 : +1,5 kHz avec une SDR non étalonnée)*

### 9. Météo WH65B (FSK 433,92 MHz par défaut, réglage `weather.wh65b.freq`)

- [x] `set weather.wh65b.freq 434.0` → au cycle météo suivant, écoute (et retransmission si `weather.resend.enabled`) sur 434,000 MHz au SDR ; une trame du testeur (`wx …` sur 434.000) est décodée ; `433.92` rétabli ensuite ; `868` refusé *(banc : `868` refusé, station réelle reçue à 433,92)* *(banc : la station réelle à 433,92 reste reçue à 434,0 : pour la simuler absente, écouter à 436)*
- [ ] 120 s après le boot : « WH65B T:… H:… V:… D:… R:… UV:… RSSI:… » ; valeurs = console de la station *(banc : station réelle reçue à chaque cycle, console non comparée)*
- [x] Température extérieure dans `wx` et dans `history` (temp_out) = celle de la WH65B
- [x] Station éteinte → « Timeout 60000ms, aucun paquet WH65B », réception APRS reprise ensuite *(banc : simulée par une écoute à 436 MHz)*
- [ ] Pluie : moins de 24 h après un reboot, `wx` part avec `p...` ; après 24 h, `p000` par temps sec. Verser un peu d'eau dans le pluviomètre → `p` = différence de `rain_mm` dans `json` × 3,94, puis retour à `p000` environ 24 h après
- [x] Station muette > max(3 × `weather.wh65b.interval`, 15 min) → « Station météo muette, données périmées », `wx` sans vent ; seule la pression du BME280 reste, sans température ni humidité *(banc : péremption vue à 15,5 min ; trame à pression seule vue avec la station jamais reçue)*
- [x] Trame APRS envoyée par le second poste pendant l'écoute FSK → perdue (attendu) ; estimer le temps de surdité (jusqu'à 60 s toutes les 10 min)
- [x] `set weather.wh65b.enabled false` → plus de cycle ; `set weather.wh65b.interval 60000` et `weather.wh65b.timeout 5000` pris en compte
- [ ] `set weather.resend.enabled true` → `rtl_433` voit chaque trame deux fois, la seconde ~5 s après, à ~10 dBm ; balise APRS suivante revenue à la puissance normale *(banc : originale puis copie 5 s après vues à la SDR à 0 dBm ; rtl_433 et puissance de la balise suivante à faire)*
- [ ] `set weather.resend_delay_ms 0` et `weather.resend_power_dbm -9` → effets visibles au SDR *(banc : relais à -9 dBm vu au journal ; à la SDR la copie se confond avec l'originale)*
- [ ] Autres capteurs 433,92 voisins (thermomètres, télécommandes) → au pire « CRC invalide », pas de plantage

### 9 bis. Image FSK 433 MHz (`img`, réglages `img.speed`/`freq`/`power`)

Matériel : RTL-SDR (jamais relié directement à l'émetteur : −10 dBm max ; à 10 dBm, le défaut : ≥ 5 m sans antenne ou atténuateur, ou `set img.power 0` pour les essais rapprochés), PC avec `send_image.py` (encodage WebP, option `--repeater`) et `sdr_rx.py` (décodage).

- [x] `img put <taille>` en USB (via `send_image.py --repeater put`) → « Image en ROM : N octets » ; `img info` = taille, paquets et durée estimée ; coupure du câble en cours de transfert → ancienne image intacte (`img info`) *(banc : coupure simulée en arrêtant l'envoi, câble non arraché)*
- [ ] `img send` en USB → au SDR, 434,000 MHz : image décodée par `sdr_rx.py decode`, octets identiques au WebP envoyé, à chacun des débits 12, 30, 50, 100, 150, 200 et 300 kbit/s (`set img.speed N`) ; largeur occupée proche de 13 / 40 / 60 / 110 / 190 / 250 / 450 kHz *(banc : image identique à l'octet à 200, 150, 100, 50 et 12 kbit/s (150 et 12 en combinant deux captures) ; 30 : 58/59 ; largeur occupée non mesurée, SDR trop près)*
- [ ] **Débit 300 kbit/s en priorité** : compter les paquets reçus au SDR (`sdr_rx.py decode`) sur plusieurs émissions. Des paquets manquants à haut débit pointent d'abord la lecture de la ROM pendant l'émission (`imageEmit` lit LittleFS paquet par paquet, la tâche doit avoir fini avant la fin du paquet courant, 6,8 ms à 300 kbit/s) puis l'écart entre paquets (réveil par IRQ DIO1) *(banc : 31/59 au mieux avec la SDR trop près et 8 échantillons par bit : non concluant)*
- [x] Durée réelle ≈ estimation de `img info` (écart d'environ 4 ms par paquet à vérifier, le déclenchement se fait par IRQ DIO1 dans la tâche) ; `uptime`/heartbeats : pas de reboot watchdog pendant l'émission la plus longue (12 kbit/s) *(banc : surcoût réel ≈ 9 ms par paquet ; 11 s au plus long, pas de reboot)*
- [x] `set img.speed 7` refusé (borne 12 à 300) ; `set img.speed 13` puis `img send` → « Débit inconnu » ; `img send 300` refusé (plus d'argument de débit)
- [ ] `img send` par APRS (message à l'indicatif) et par MeshCore (`my img send`) avec une image en ROM → réponse « Émission image dans 10 s » reçue par le second poste **avant** le début de l'émission au SDR (≈ 10 s après la commande, comme le reboot) ; en USB : « Émission image lancée », départ après 100 ms ; sans image → « Pas d'image en ROM » ; `img rm` à distance → « img rm refusée hors USB » ; `img put` à distance : non traité *(banc : APRS vérifié (réponse avant l'émission, qui part 14 s après la commande), MeshCore à faire)*
- [x] Pendant l'émission : APRS et météo en pause (surdité attendue, mesurer la durée), puis réception LoRa APRS reprise (trame envoyée par le second poste) ; 2e `img send` pendant l'émission → « Émission en cours » *(banc : APRS sourd pendant, reçu après ; 2e `img send` → « Émission en cours »)*
- [ ] `img.repeat` supprimé : `set img.repeat 2` → « Inconnue » ; un ancien `/settings.txt` qui le contient se charge, les autres réglages intacts
- [ ] `img get` : `dashboard <port> get x.webp` après un `img put` → fichier identique (`cmp`), y compris avec `system.log_level` au plus bavard (CRC faux → nouvel essai) ; `curl -o x.webp http://IP/img.webp` identique ; image de 128 Ko par le réseau sans coupure ; `my img get` par APRS → refusée
- [x] `img.power` par défaut 10 dBm ; `set img.power 0` puis `-9` → niveau au SDR en conséquence ; `img.freq` hors 430–440 refusé ; retour à 10 dBm / 434,000 ensuite *(banc : bornes refusées ; -7,8 dBFS à 0 dBm, -25 à -9 dBm ; le défaut 10 dBm n'a pas été émis)*
- [ ] `img stream` supprimée : `img` répond sans la citer, `img stream 600` → message d'usage
- [x] Mémoire : `freemem` avant/après une émission identique (pas de fuite) ; `img rm` en USB supprime l'image

### 10. MeshCore 868 MHz

- [x] `mesh ver` → réponse ; `mesh get freq`/`bw`/`sf` → 869.618 / 62.5 / 8
- [ ] `mesh advert` → le répéteur apparaît dans l'appli compagnon avec son nom
- [ ] Relais : compagnon A → compagnon B hors de portée directe (atténuateurs ou distance) → message reçu via le répéteur ; latence mesurée
- [ ] `mesh advert` tapé pendant que le trafic passe → pas de perte, pas de « Mesh occupé »
- [ ] Connexion admin depuis l'appli (mot de passe) → `my version` → notre version ; `my history 5` → « Distant: dernier seul » ; `my reboot` → reboot 10 s plus tard
- [ ] Connexion invité → les commandes `my …` refusées
- [ ] `mesh password <nouveau>` → l'ancien mot de passe refusé, le nouveau accepté, conservé après reboot
- [ ] `mesh set name …`, `mesh set lat …`, `mesh set tx …` → conservés après reboot
- [ ] `mesh neighbors` → liste le second répéteur après son advert
- [ ] `set mesh.channel.1.name #test` → « Channel '#test' [*] configured » ; message sur ce canal depuis l'appli → relayé comme avant, sans log « Received TXT … » (décodage désactivé)
- [ ] ``set mesh.channel.1.name `` (valeur vide) → slot libéré ; `set mesh.channel.1.region …` pris en compte
- [x] `mesh.enabled false` (+ `save` + `reboot`) → `mesh ver` → « Radio 868 désactivée (mesh.enabled=false) », pas d'« Init radio 868 »

### 10 bis. Copie de secours MeshCore en EEPROM (identité, prefs, régions)

- [ ] Noter le « Repeater ID » du boot, `mesh get name`, `mesh get freq`, un `mesh set name test`, une région (`mesh region put x` + `mesh region save`) ; la copie est écrite après chaque enregistrement (log « Copie EEPROM MeshCore mise à jour »)
- [ ] LittleFS effacé (effacement complet de la flash ou `picotool erase`, puis reflash ; pas `mesh erase`, volontaire, voir plus bas) puis reboot → LittleFS reformaté, « /identity/\_main.id absent de LittleFS : restauré depuis l'EEPROM », **même Repeater ID**, même nom, mêmes réglages radio, mêmes régions ; événement MESHCORE_RESTORED dans `eventlog`
- [ ] Modifier un réglage depuis l'appli MeshCore connectée en admin (nom, tx power) puis vider LittleFS → la modification est bien restaurée (la copie suit les enregistrements distants)
- [ ] Idem après un `mesh set …` par APRS (`my`) ou par MeshCore à distance
- [ ] Première mise à jour d'une carte existante (LittleFS déjà rempli, EEPROM vierge de copie) → « Copie EEPROM MeshCore mise à jour (3 bloc(s)) » au boot
- [ ] `mesh erase` (USB) → nouvelle identité au boot suivant (la copie est effacée exprès)
- [ ] Reboots répétés sans modification → aucune écriture EEPROM de la copie (pas de log « mise à jour »)
- [ ] EEPROM débranchée pendant un `mesh set name x` → réglage pris en compte, pas de blocage de la tâche mesh ; EEPROM rebranchée + nouvelle modification → copie à jour
- [ ] Coupure d'alim pendant l'écriture d'un `mesh set` (difficile : tenter 10 fois) → au boot, soit l'ancienne soit la nouvelle valeur, jamais une carte sans identité
- [ ] Le journal d'événements et l'historique ne sont pas touchés par la copie (`history`, `eventlog` identiques avant/après une série de `mesh set`)

### 11. Mises à jour (OTA série sur bootloader double slot, DFU)

Bootloader : `../bootloader/` (README.md : pannes, procédures). Premier flash = `bootloader/ab_slot/tools/full_image.py`
(bootloader + slot 0) en BOOTSEL ; ensuite OTA avec `ota_send.py` et le `.bin` de l'env du slot inactif
(`rp2040_lora_dual` = slot 0, `rp2040_lora_dual_slot1` = slot 1). Déjà validé sur un RP de test (hors firmware réel) : voir README.

- [x] Premier flash `full_image.py` : `version` affiche « slot 0 OK ; autre slot : VIDE », `ota info` → `send=1`
- [x] `ota_send.py` du slot 1 → « OTA OK », reboot, `version` = « slot 1 TRIAL (essai 1/3) ; autre slot : OK » ; réglages et identité conservés
- [x] 5 min saines sans intervention → « slot 1 OK ; autre slot : INVALID » (confirmation automatique, aucun reset à ce moment)
- [x] `ota` tant que le slot courant est en essai → « ERREUR: slot courant non confirmé »
- [x] Image figée volontairement (boucle dans `setup()`) envoyée en OTA → retour seul sur l'ancien slot en ≤ 3 × 8 s + reboots, `version` = ancien slot OK, autre slot INVALID *(banc : retour en 62 s transfert compris, WDT_REBOOT au journal de l'ancien firmware)*
- [x] Image qui plante après le boot (hors setup) → même retour, sans intervention *(banc : tâche CLI bloquée à 30 s : retour après 3 essais)*
- [x] Fichier invalide (pas une image de slot) ou taille > 768 Ko → « ERREUR », aucun effacement, CLI toujours vivante *(banc : autre slot vide, l'absence d'effacement n'est pas observable)*
- [x] Câble arraché à mi-transfert → « ERREUR » après 10 s, ancien firmware intact, `ota` à nouveau possible *(banc : envoi arrêté côté PC, câble non arraché)*
- [ ] Coupure d'alim pendant l'écriture du slot, pendant un essai et pendant la confirmation → au rallumage ancien ou nouveau firmware, jamais une carte morte
- [x] Durée du boot avec vérification CRC du slot à l'essai mesurée (attendu < 1 s de plus) *(banc : 5,7 s contre 5,6 s)*
- [x] Opération longue (OTA ~630 Ko, ~1 min) sans reboot watchdog ni « Tâche CLI bloquée » *(banc : transfert en 16 s)*
- [ ] `version` à distance (APRS/MeshCore) affiche bien la ligne du slot (réponse non tronquée) *(banc : APRS vérifié, MeshCore à faire)*
- [x] `ota`, puis `reboot` et `mesh reboot` pendant l'essai : pas de « Reboot cause par watchdog » ni de WDT_REBOOT au journal

### 11 bis. Réception OTA par radio 433 (`ota fsk` / `ota lora`, réglages `ota.freq`, `ota.fsk.speed`, `ota.lora.sf/bw/cr`)

Étape 1 : la carte compte les trames (format image : seq/total, 255 o), rien n'est écrit en flash. Émetteur : `lora_tester`
(`ota fsk <kbit/s> <n>`, `ota lora <n>` sur sa fréquence courante, `lora <MHz> <bw> <sf> <cr>` pour la régler), à faible puissance, câble + atténuateurs.

- [ ] `set ota.fsk.speed N` puis `ota fsk` (USB) → « Écoute OTA dans 0 s, 434.000 MHz, 60 s pour la 1re trame » ; testeur `ota fsk N 3134` (un slot plein) → `ota stat` = « OTA FSK : 3134/3134 trames » à chacun des débits 12, 30, 50, 100, 150, 200, 300 ; noter les trames perdues et le RSSI min *(banc : testeur à 434,000 : 3111 à 3128/3134 de 100 à 300 kbit/s, rien à 50, 30 et 12 ; testeur recalé de -8,5 kHz : 199/200, 100/100, et 12 kbit/s 3117/3134)*
- [ ] **300 kbit/s en priorité** : trames perdues ? (relance de la réception entre deux trames, 5 ms d'écart côté testeur) ; réduire l'écart du testeur jusqu'aux pertes *(banc : 3128/3134, pertes non cherchées plus loin)*
- [ ] `set ota.lora.sf/bw/cr` (défaut 5/500/5, puis 7/500/5, 9/125/5, 12/125/8) + même réglage au testeur (`lora 434.0 500 5 5` pour le défaut) puis `ota lora` / `ota lora 50` → toutes les trames ; en SF12/BW125 (≈ 9 s par trame) : pas de trame coupée par la relance de la réception, pas de fin de session (30 s de silence) *(banc : 997/1000, 497/500, 100/100 et 10/10 pour les quatre réglages)*
- [ ] `set ota.freq 434.5` : rien reçu avec le testeur sur 434.0, tout reçu une fois le testeur sur 434.5 ; APRS (433.775) et WH65B intacts après la session
- [x] Aucune trame dans les 60 s → fin de session, `ota stat` = « Aucune trame OTA reçue », APRS reprend ; silence de 30 s en cours de flux → fin, bilan partiel *(banc : bilan partiel vu après silence, APRS repris)*
- [ ] Par APRS et MeshCore : `ota fsk` → ack « Écoute OTA dans 10 s » reçu **avant** l'écoute ; `ota stat` à distance après la session ; `ota 1000` à distance → aide, jamais l'OTA série *(banc : APRS vérifié, MeshCore à faire)*
- [x] Pendant l'écoute : `img send` → « Opération image en cours » ; 2e `ota lora` → même refus ; pas de reboot watchdog sur une session de 10 min (3134 trames à 12 kbit/s) *(banc : `img send` répond « Émission en cours » ; session de 608 s sans reboot)*
- [x] Trames d'un autre flux (testeur relancé avec un autre `n` en cours de session) comptées « mauvaises », le premier flux continue *(banc : 292/400 trames, 50 mauvaises)*
- [ ] `ota fsk`, émettre quelques trames valides puis seulement des trames d'un autre flux (total différent) toutes les 5 s → la session se termine 30 s après la dernière trame valide, `ota stat` compte les mauvaises, l'APRS est de nouveau reçu

### 12. Radios activables (`aprs.enabled`, `mesh.enabled` + `save` + `reboot`)

- [x] `aprs.enabled false` : pas d'« Init radio 433 », pas de tâche aprs ; `beacon`, `wx`, `send aprs x` → « Radio 433 désactivée (aprs.enabled=false) » ; MeshCore, capteurs, relais, historique et watchdog continuent
- [ ] `aprs.enabled false` : `history` continue de s'enrichir, `relay 1 off`/`on` agit, la coupure sous-tension fonctionne toujours (baisser l'alimentation sous `relay.N.min_mv`), l'historique garde ses valeurs batterie/solaire *(banc : historique et relais vivants, coupure sous tension à faire)*
- [ ] `mesh set repeat off`, `reboot` → après 1 min, `mesh stats-packets` : 0 émis (pas d'advert au boot) ; `repeat on` → advert zéro saut ~16 s après le boot *(banc : `repeat off` vu : 0 émis ; `repeat on` non testé, 868 en écoute seule)*
- [x] `mesh.enabled false` : pas d'« Init radio 868 », pas de tâche mesh ; APRS, balises, météo OK ; `mesh ver` → « Radio 868 désactivée (mesh.enabled=false) »
- [x] Les deux à `false` : aucune radio, mais énergie, relais, capteurs, historiques, watchdog et CLI vivants ; télémétrie en CSV via `history`
- [ ] `aprs.enabled false` : la station météo WH65B n'est plus reçue (433 coupée) et l'historique enregistre alors la sentinelle extérieure (voir §5)
- [ ] Les deux à `true` (défaut) : comportement normal ; chaque combinaison tourne 30 min sans reboot watchdog (tâches absentes non surveillées)
- [x] `system.mode` n'existe plus : `get system.mode` → « Inconnue: system.mode »

### 13. Pannes injectées et récupération

- [ ] Au boot, chaque carte I2C absente tour à tour (EEPROM, RTC, INA3221, MPPT, BME280, TCA9555) → message W correspondant, le reste fonctionne, aucun reboot
- [ ] À chaud, chaque carte débranchée 2 min puis rebranchée → logs W (« Erreur lecture INA3221 », « Erreur lecture chargeur solaire », « Erreur lecture BME280 »), pas de blocage, valeurs revenues après rebranchement
- [ ] INA3221 et MPPT débranchés ensemble à chaud → « Impossible de lire la tension », aucune coupure ni rallumage de relais sur une tension fausse
- [ ] Connecteur I2C entier débranché > 10 min → sondes ratées chaque minute, puis « Bus I2C muet depuis 600 s : reboot », I2C_DEAD_REBOOT (perdu si l'EEPROM est sur ce bus)
- [ ] Bus toujours muet → au plus 3 reboots, puis « mode dégradé, plus de reboot » ; rebranché + 10 min sans problème → « compteur de reboots d'auto-réparation remis à zéro »
- [ ] SDA de Wire1 (GP26) à la masse 30 s puis relâché → « Bus bloqué (SDA bas) », « Bus I2C1 débloqué à chaud » ; capteurs (Wire) non affectés ; relais de nouveau commandables
- [ ] Câble de la carte interface retiré > 10 min avec Wire1 seul muet → « Bus I2C1 muet depuis 600 s : reboot », I2C_DEAD_REBOOT data1 = 1
- [ ] SDA (GP4) à la masse 30 s puis relâché → « Bus bloqué (SDA bas) : déblocage ÉCHOUÉ » tant que tenu, mesures revenues après (« Bus I2C débloqué à chaud » si libéré entre sonde et déblocage)
- [ ] SCL (GP5) à la masse 30 s puis relâché → pas de blocage définitif, mesures revenues
- [ ] SDA à la masse pendant le boot, relâché 30 s après → « déblocage ÉCHOUÉ » au boot ; les capteurs et relais restent-ils absents jusqu'au reboot suivant ? (probable : HAL non réinitialisés, plus de coupure sous-tension)
- [ ] `reboot` en plein `history` (lectures EEPROM continues), 10 fois → boot correct, au pire « déblocage réussi »
- [ ] NRESET radio 433 (GP21) brièvement à la masse → sous 60 s « Radio 2 hors RX : remise en réception » ou « muette : réinitialisée » ; puis vérifier qu'une trame du second poste est **réellement reçue** et que `beacon` part sur la bonne fréquence (la puce a perdu sa config : une simple remise en RX la laisserait sourde)
- [ ] Idem radio 868 (NRESET GP10) → message relayé de nouveau après
- [ ] NRESET 433 tenu à la masse → 3 réinitialisations en échec (~3 min), « irrécupérable : reboot », RADIO_DEAD_REBOOT ; MeshCore fonctionne entre-temps ; au plus 3 reboots
- [ ] NRESET relâché après le mode dégradé → la radio revient au contrôle suivant
- [ ] **Radio 433 morte** (NRST tenu à la masse, puis BUSY tenu à 3,3 V) à la mise sous tension → le boot se termine (1 à 3 min), 868, relais et mesures marchent, pas de reboot watchdog ; 3 reboots d'auto-réparation au plus, puis mode dégradé sans reboot. Idem radio 868 (NRST GP10)
- [ ] Configuration 433 ratée en route (MISO coupé 1 s juste après `set radio.aprs.sf 11`) → « Retour LoRa FAIL », puis reconfiguration seule en 2 s (échec répété : toutes les 60 s) et trame reçue au bon SF : la radio ne reste pas en RX avec de mauvais réglages
- [ ] Radio en reset pendant le boot puis relâchée → « Init radio 433 FAIL » ; est-elle récupérée par le contrôle de santé ? (si le pilote ne se croit pas en RX, jamais contrôlée)
- [ ] Victron débranché à chaud → après max(60 s, 2 × poll) « Erreur lecture chargeur solaire », tension MPPT à 0, relais pilotés par l'INA seul, aucune fausse coupure ; rebranché → reprise
- [ ] Alim batterie sous le seuil `energy.mppt_pwr_off_mv` → « MPPT: extinction imminente détectée », MPPT_SHUTDOWN (1), statut APRS « ALERTE MPPT: extinction imminente » avant la coupure de la carte ; maintenue → une seule alerte
- [ ] `set energy.mppt_pwr_off_mv 11800` → la carte MPPT coupe bien vers 11,8 V (vérifier qu'elle a reçu la valeur) ; MPPT absent → « MPPT: non détecté/échec »
- [ ] Carte MPPT branchée, `set energy.mppt_pwr_off_mv 11800` puis `set energy.mppt_pwr_on_mv 12600` → aucune ligne « MPPT: … ». Si « MPPT: erreur, le chargeur garde N mV » apparaît, `get` affiche N : noter N (arrondi ou limite de la carte)
- [ ] USB débranché/rebranché en fonctionnement → pas de plantage, logs revenus
- [x] Terminal ouvert mais figé (picocom suspendu) 5 min en log debug → pas de reboot watchdog (les tâches qui loguent ne doivent pas bloquer sur l'USB)

### 14. Watchdog

- [x] Log « Watchdog matériel armé (8000 ms) » ; `eventlog` sans WDT_REBOOT après un boot normal
- [x] 6 `reboot` en moins de 5 min → jamais « Reboot cause par watchdog » (reset logiciel non compté)
- [x] Opérations longues légitimes sans reboot : `history` texte complet (~30 s), `eventlog` complet, OTA complet, `weather.wh65b.timeout 120000` + `resend_delay_ms 60000` *(banc : OTA et écoute 120 s ; `history` et `eventlog` avec quelques dizaines de records seulement)*
- [x] Tâche figée : aucune commande ne le permet → build de test avec une commande temporaire (`for(;;)` dans le CLI) : « Tâche CLI bloquée » après 20 s, reboot ≤ 8 s, « Reboot cause par watchdog (#1) », WDT_REBOOT *(banc : build de test hors dépôt, « Tâche CLI bloquée » 20 s après, WDT_REBOOT 1/2/3)*
- [ ] Même build, 6 blocages de suite → « Trop de reboots watchdog consécutifs », WDT_TOO_MANY_REBOOTS, carte qui reste en marche malgré la tâche bloquée, puis reboot 1 h après le boot, et ainsi de suite ; 5 min saines → « compteur de reboots watchdog remis à zéro », un nouveau blocage redémarre aussitôt
- [ ] Même build, blocage dans `setup()` → la carte réessaie sans fin (un reboot toutes les 8 s) et démarre dès que la cause disparaît, sans coupure d'alimentation
- [ ] Pendant une écoute météo de 120 s, baisser `weather.wh65b.timeout` à 5000 et `resend_delay_ms` à 0 → pas de « Tâche APRS bloquée » ni de reboot *(à refaire : la météo tourne maintenant dans la tâche aprs, seuil 90 s)*

### 15. Alimentation : cas limites

- [ ] Montée lente 0 → 13 V (0,1 V/s) → un seul démarrage propre, pas de boucle de reboot près du seuil ; noter la tension de démarrage
- [ ] Descente lente 12,5 → 9 V → relais coupés à 11,75 V, carte MPPT coupée à son seuil, arrêt sans corruption (historique et config intacts au redémarrage)
- [ ] Batterie vide puis soleil : batterie à 10,5 V (tout éteint), puis entrée panneau alimentée et batterie remontée → redémarrage au seuil `mppt_pwr_on_mv`, relais selon `boot_on` puis coupés si la tension retombe (pas d'oscillation ON/OFF)
- [ ] 20 coupures d'alim juste après `save` → toujours une config valide au boot (LittleFS ou EEPROM), jamais de valeurs absurdes
- [ ] 20 coupures d'alim pendant des `save` répétés → LittleFS monte sans reformatage : même « Repeater ID », config chargée depuis LittleFS (un reformatage automatique ferait perdre l'identité MeshCore)
- [ ] Alim limitée à 1 A à 11,5 V pendant une émission 433 pleine puissance → pas de reset (chute de tension mesurée à l'oscillo)
- [ ] Émission 433 et 868 simultanées + impulsion relais → pas de brown-out
- [ ] Commutation des charges réelles sur les relais (Pi, caméra) → pas de reset du RP2040
- [ ] Froid : carte au congélateur 2 h, alimentée → démarrage à froid OK, RTC à l'heure, porteuses dans ±2 kHz, liaisons APRS et MeshCore OK, écritures EEPROM OK (attention à la condensation à la sortie)
- [ ] Chaud : boîtier fermé au soleil → BME280 interne < 60 °C, pas de reboot

### 16. Concurrence

- [ ] Balise APRS à 2 W + trafic MeshCore → le 868 relaie pendant l'émission 433 ; mesurer la désensibilisation du 868 quand le 433 émet à 2 W
- [ ] `history` texte complet pendant le trafic APRS → APRS en attente du verrou pendant le dump (trames perdues ?), MeshCore non affecté, pas de reboot
- [ ] `./dump_eeprom_csv.sh … history` pendant une sous-tension simulée → impulsions relais réussies (verrou I2C 500 ms) ou retentées au poll suivant
- [ ] Radio 433 tenue par la seule tâche aprs (à passer en premier) : réception et émission APRS, digipeat, cycle météo avec et sans relais, `img send`, `ota fsk` et `ota lora` se comportent comme avant
- [ ] `send aprs x` en rafale (série) pendant une écoute météo, un `img send` et un `ota fsk` → aucune trame FSK perdue ni image coupée ; les messages partent ensuite
- [ ] `img send` à 300 kbit/s → même nombre de paquets reçus qu'avant ; MeshCore relaie toujours pendant l'image (même priorité que la tâche mesh)
- [ ] `set radio.aprs.sf` pendant une écoute météo de 120 s → appliqué à la fin de l'écoute, sans reboot (trame reçue au nouveau SF) ; un échec se voit dans les logs (« Retour LoRa FAIL ») et dans `eventlog` (RADIO_REINIT), plus dans la réponse
- [ ] `set radio.aprs.power …` pendant une émission APRS → la trame en cours n'est pas coupée *(à refaire : appliqué par la tâche aprs)*
- [x] 10 messages-commandes APRS en rafale → tous acquittés et répondus, file TX non saturée *(banc : 10/10 répondus, espacés de 5 s ; dos à dos 3/10, half duplex)*
- [ ] Commande APRS distante pendant une commande CLI longue → exécutée après, réponse correcte
- [ ] `mesh …` pendant un relais MeshCore chargé → réponse sous 5 s, sinon « Mesh occupé, commande abandonnée » sans effet de bord
- [ ] Verrou du bus SPI 433 (`variant/Spi433Bus.h`), sans W5500 branché : APRS émission/réception, un cycle météo complet, `img send` et `ota lora` se comportent comme avant, `aprs.noise_floor` inchangé

### 17. Endurance

- [ ] 72 h en mode full, antennes ou charges, trafic APRS du second poste (1 trame/min), trafic MeshCore, météo toutes les 10 min, logs enregistrés : `uptime` jamais remis à zéro
- [ ] Après 72 h : `eventlog 50` sans WDT_REBOOT, RADIO\_*, I2C_DEAD_REBOOT ; une nuit sans RADIO_RX_RESTARTED (sinon faux positif du contrôle de santé)
- [ ] `freemem` relevé toutes les heures (script) → stable à ±1 Ko après la première heure (pas de fuite de tas)
- [ ] Consommation au repos à 12 V (sans émission) : mode full, `int_thresh` 0 et 10, mode telemetry
- [ ] Consommation en émission : 433 à 22 dBm (crête + durée d'une balise SF12), 868
- [ ] Bilan journalier (Ah/jour) comparé au panneau et à la batterie, nuits d'hiver comprises
- [ ] Bouclage de l'historique : `telemetry_log_interval 10000` pendant 16 h (&gt; 5411 records) → compteur plafonné, dump dans l'ordre, plus ancien écrasé ; remettre 300000
- [ ] Usure EEPROM : l'en-tête est réécrit à chaque record ; à 5 min ≈ 105 000 écritures/an pour 1 M de cycles → ne jamais descendre sous 60 s en prod ; nombre d'événements sur 72 h faible
- [x] 100 `save` d'affilée → aucune « Erreur save »
- [ ] Cycle périodique relais sur 72 h → nombre de bascules conforme, aucune ratée

### 18. Sécurité de l'accès distant

- [x] N'importe quelle station APRS peut envoyer `set …`, `save`, `defaults`, `relay N off`, `reboot` à l'indicatif (`dfu` est refusée hors USB) : le confirmer sur table et décider d'un filtrage avant de monter
- [ ] `dfu` par APRS (message à l'indicatif) et par MeshCore (`my dfu`) → « dfu refusée hors USB », la carte ne bascule pas en bootloader ; `reboot` à distance fonctionne toujours ; `dfu` en USB → lecteur RPI-RP2 *(banc : APRS et USB vérifiés, MeshCore à faire)*
- [ ] Mot de passe admin MeshCore par défaut (« password ») → changé et testé

### 18 bis. Ethernet W5500 (`eth.enabled`, `eth.ip/mask/gw`, câblage dans `docs/CARTES.md`)

Rien n'a encore été essayé sur une vraie puce. Prévoir un switch ou un routeur : le lien est forcé à 10 Mbit/s et le W5500 ne croise pas les paires tout seul.

- [ ] Avant de brancher le module : `eth.enabled true` + `save` + `reboot` → « W5500 absent ou muet », une seule ligne, radios et CLI normales
- [ ] Module branché, `eth.enabled false` : la radio 433 marche comme avant
- [ ] Module branché et activé : « W5500 OK, 192.168.1.20 », `ping`, `eth stat` → lien OK
- [ ] `telnet` : accueil, `uptime`, `list`, `history 50` ; `dfu` et `img rm` → « Commande refusée hors USB »
- [ ] `curl http://IP/status | python3 -m json.tool` ; `/config` = `list` ; `curl -d 'uptime' http://IP/` ; page ouverte dans Firefox et Chrome
- [ ] Bruit : `aprs.noise_floor` et trames APRS faibles, comparés entre `eth off`, PHY allumé sans trafic et `curl` en boucle ; même chose en 868
- [ ] `curl` en boucle pendant une émission APRS, un cycle météo complet et `img send` : aucune trame perdue de plus, `err_flags` inchangé
- [ ] `history` complet par telnet : les autres tâches continuent, pas de reboot watchdog
- [ ] Ligne INT : réponse telnet immédiate ; INT débranché → réponse en 1 s au plus
- [ ] Câble débranché 5 min pendant une session telnet puis rebranché : reconnexion possible sans reboot
- [ ] CS ou alimentation du module coupé un instant : « W5500 muet », puis « W5500 OK » en 30 s au plus, sans reboot (alimentation coupée : vérifier aussi si la 433 devient sourde)
- [ ] `eth off` par telnet, par APRS et par MeshCore : lien coupé ; `eth on` : retour en quelques secondes ; reboot → réseau rallumé
- [ ] Pendant `eth off`, la puce répond toujours en SPI (pas de « W5500 muet » dans les logs)
- [ ] Consommation 3,3 V : PHY allumé, avec trafic, `eth off` ; échauffement du régulateur du Pico
- [ ] `freemem` avec Ethernet (référence sans : ≈ 23 700), puis après 1000 requêtes : stable
- [ ] Ligne RST (GP2) partagée avec l'INT du TCA9555 : bascule des relais pendant une session telnet → pas de coupure

### Tableau de bord série (`dashboard/`)

- [ ] Sur la carte en USB : télémétrie affichée, `list` et `history 5000` complets dans la console
- [ ] `reboot` depuis la page : port rouvert tout seul, télémétrie de retour
- [ ] Envois de fichier : `img put` (image préparée par la page) puis `img info`, `ota` (bon slot choisi, `version` après confirmation)
- [ ] Export CSV historique et événements comparé à `history` / `eventlog`
- [ ] BeagleBone : un cycle complet (`cycle.log` : status, telemetry, img put « ok »), puis page ouverte depuis un autre poste si batterie pleine
- [ ] BeagleBone resté allumé : le cycle suivant reprend le port et relance la page
- [ ] Maison : relais `bbb/` avec BeagleBone allumé puis éteint ; tunnel `socat` + `tunnel.sh`

### 19. Check-list avant de monter

- [ ] Firmware final flashé (bootloader + slot 0, `version` = « slot 0 OK »), `version` et commit git notés ; OTA de test vers le slot 1 puis retour réussi avant de partir
- [ ] Si `Settings` a changé : `defaults` + `save` + `reboot`, puis réapplication de la config de prod (script de commandes `set`)
- [ ] `aprs.callsign` (indicatif + SSID), `aprs.latitude`/`longitude`/`altitude`, `aprs.symbol`/`symbolTable`, `aprs.comment`, `aprs.path` WIDE1-1, `aprs.pathTelemetry`
- [ ] `radio.aprs.freq` 433.775, `bw` 125, `sf` 12, `cr` 5, `power` adaptée (licence, consommation)
- [ ] Intervalles `aprs.interval.position`/`telemetry`/`weather`/`status` de prod
- [ ] MeshCore : `mesh get freq`/`bw`/`sf`/`tx`, nom, position, mot de passe admin et invité changés
- [ ] Relais : `min_mv`/`restore_mv`/`debounce_ms`/`boot_on` adaptés à chaque charge, `energy.relay_manual_timeout_ms`, seuils `energy.mppt_pwr_off_mv`/`on_mv`
- [ ] Météo : `weather.wh65b.enabled`, décision sur `weather.resend.enabled` 
- [ ] `system.log_level info` (ou `warn`), `system.telemetry_log_interval 300000`, journaux activés, `aprs.enabled true`, `mesh.enabled true`
- [ ] `clockdate` réglé en UTC depuis un PC NTP juste avant le départ
- [ ] `history clear` + `eventlog clear` pour partir propre
- [ ] `save`, coupure totale, rallumage : `list` identique à la config attendue
- [ ] Sortie de `list` sauvegardée sur le PC (dans le dépôt), avec le `.bin` du firmware et le `Repeater ID`
- [ ] Dernières 24 h de rodage avec la config finale : `eventlog` vide d'erreurs, `freemem` stable
- [ ] Antennes branchées et ROS vérifié, connecteurs I2C et VE.Direct bloqués (colle/gaine), câble USB retiré et carte vérifiée sans USB