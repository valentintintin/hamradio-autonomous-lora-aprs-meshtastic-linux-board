# Projet répéteur APRS/Meshcore

## Chose qu'il faudrait faire

### Pour aue je comprenne

- receiveWh65bFrame comment elle fonctionne avec FreeRTOS ?

### Dans le code

- Déplacer les fchiers Header dans le dossier include
- Mettre des stroul etc au lieu de atoi. Idem float et int
- Factoriser EventLogHistory et TelemetryHistory si possible
- Pour la commande reboot et dfu, mettre un timer pour que le message soit envoyé s'il vient d'une commande LoRa
- Meshcore repeater : faire un concat de version.h pour la date et la version. Idem cote commande version de mon code
- APRS : rajouté le CAD comme dans le Dispatcher Meshcore pour le noise floor ?
- APRS : gérer un texte de statut ?
- APRS priority devrait être une enum au lieu de #define APRS_PRIO_ACK_MESSAGE #define APRS_PRIO_DIGIPEAT #define APRS_PRIO_BEACON #define APRS_PRIO_LOW
- APRS position : rajouter les propriétés de l'antenne (gain, puissance etc)
- APRS status changed : utiliser timer plutôt que : (now - _last_status_sent_ms) >= max_interval_ms
- APRS télémétries : voir si les valeurs sont dans la plage sinon prévoir params
- APRS Recu : en cas de qurery on repeat, c'est voulu ?
- APRS dispatcher : les actions de isSendComplete doivent devenir une fonction car il y a de la duplication
- Utiliser le CAD hardware ?
- APRS dedup : pourquoi has sans destination SSID ?
- APRS dedup : refaire la fonction remember pour mieux la comprendre
- APRS carrier : ne pas appeler ca comme ca car ca n'a rien a voir avec l'APRS. Mettr ca dant I433RadioHW ?

### Pour un déploiement sans encombres
- Préparer un scénario de test avec le vrai matériel
- Mettre des tests unitaires afin de pouvoir tester sans matériel
 