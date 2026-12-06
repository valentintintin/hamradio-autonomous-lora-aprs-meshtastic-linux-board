# Projet répéteur APRS/Meshcore

## Chose qu'il faudrait faire

### Dans le code

- Factoriser EventLogHistory et TelemetryHistory si possible
- Pour la commande reboot et dfu, mettre un timer pour que le message soit envoyé s'il vient d'une commande LoRa
- Meshcore repeater : faire un concat de version.h pour la date et la version. Idem cote commande version de mon code
- APRS : rajouté le CAD comme dans le Dispatcher Meshcore pour le noise floor ?
- APRS : gérer un texte de statut ?
- APRS position : rajouter les propriétés de l'antenne (gain, puissance etc)
- APRS télémétries : voir si les valeurs sont dans la plage sinon prévoir params
- APRS Recu : en cas de qurery on repeat, c'est voulu ?
- Utiliser le CAD hardware ?
- APRS dedup : pourquoi has sans destination SSID ?
- APRS dedup : refaire la fonction remember pour mieux la comprendre
- APRS carrier : ne pas appeler ca comme ca car ca n'a rien a voir avec l'APRS. Mettr ca dant I433RadioHW ?
- Mettre à jour Meshcore et regarder les diff sur la partie radio entre la lib et nous (Dipatcher, CAD etc)
- Review du code touchant à FreeRtos (communication entre tâches, bloquages etc)

### Pour un déploiement sans encombres
- Préparer un scénario de test avec le vrai matériel
- Mettre des tests unitaires afin de pouvoir tester sans matériel
 