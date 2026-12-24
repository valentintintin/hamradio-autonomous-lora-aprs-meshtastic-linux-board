# Cartes du répéteur : récapitulatif et brochages

Sources : `SCH_Interface_2026-07-21.pdf` (carte interface « Remote F1ZIC » V1.0) et `SCH_Dual_430-868.pdf`
(carte fille « RP-LoRA_Mini_v3_dual » V3.0). Lecture des schémas, recoupée avec le firmware (`platformio.ini`,
`src/main.cpp`). NC = non connecté (croix verte sur le schéma).

## 1. Récapitulatif de la carte interface


| Bloc                     | Composant                                                | Rôle                                                                                                                                                             |
| ------------------------ | -------------------------------------------------------- | ---------------------------------------------------------------------------------------------------------------------------------------------------------------- |
| Régulateur 5 V 5 A       | U2 AP64500                                               | VBAT → P5V ≈ 4,96 V (R7 115 k / R10 22,1 k, Vref 0,8 V). EN sur VIN, sans fusible ni protection visible.                                                         |
| Mesure U/I               | U11 INA3221, 0x42 sur `Wire`                             | Voie 1 batterie : VBAT → VDD (R39 33 mΩ). Voie 2 solaire : K8 (R45 33 mΩ). Voie 3 : P5V → +5V (R48 33 mΩ). Plage : ±4,96 A (1,2 mA) et 0 à 26 V (8 mV), voir §5. |
| Relais 4 A               | RLY1..4 G6KU-2F-Y DC5 (bistables, bobine unique)         | RLY1/RLY2 commutent VDD (K6/K7), RLY3/RLY4 commutent +5V (K9/K10). Bobines pilotées en push-pull par le TCA9555.                                                 |
| PIO                      | U10 TCA9555, 0x20 sur `Wire1` (GP26/27, via BSS138), 5 V | Relais (P00..P07), Q1..Q4/NSTQ (DTMF), CAM/CCW (audio), CPTT (PTT). INT# → INT\_PIO (GP2).                                                                       |
| Adaptateur de niveau I2C | Q1/Q2 BSS138                                             | I2C1 3,3 V (SDA1/SCL1 = GP26/GP27) ↔ bus 5 V SDAH/SCLH.                                                                                                          |
| I2C1 Ext.                | U4 TCA9546A (0x70, `Wire1`) + U3/U5/U6/U8 P82B715        | 4 bus I2C longue distance (K1..K4), chacun derrière un multiplexeur et un extenseur.                                                                             |
| RTC                      | U14 RX8025T + pile B1                                    | 0x32 sur `Wire`, INT# → INT\_RTC (GP3).                                                                                                                          |
| EEPROM                   | U15 M24M01, 0x50                                         | `Wire`, WC# NC.                                                                                                                                                  |
| BME280                   | K13 (module externe)                                     | 0x76 sur `Wire`.                                                                                                                                                 |
| UART1 3V3→5V             | U12/U13 SN74LVC1T45                                      | U1RX ← URX (U12) et U1TX → UTX (U13), vers le RJ45 AnyTone.                                                                                                      |
| PTT                      | U9 PC817C                                                | CPTT → PTT en collecteur ouvert (K11).                                                                                                                           |
| Audio                    | U1 CD4066                                                | CCW ferme CW → MIC, CAM ferme AM → MIC. Filtres : GENCW → CW, SPK → AM.                                                                                          |
| DTMF                     | H4                                                       | Module décodeur : Q1..Q4, NSTQ, DTMF.                                                                                                                            |
| TRX                      | K11 (Telco), K12 RJ45 (AnyTone D578)                     | Liaison avec le transceiver.                                                                                                                                     |


### Rails


| Rail        | Origine                          | Usage                                                                     |
| ----------- | -------------------------------- | ------------------------------------------------------------------------- |
| VBAT (12 V) | Batterie (K5 broche 1)           | Entrée du régulateur, voie 1 de l'INA.                                    |
| VDD (12 V)  | VBAT après le shunt R39          | Relais 1-2, H2 broches 34/36.                                             |
| P5V         | Sortie du régulateur U2          | Voie 3 de l'INA.                                                          |
| +5V         | P5V après le shunt R48           | TCA9555, TCA9546, P82B715, CD4066, relais 3-4, carte fille (via D1 SS24). |
| +3V3        | Sortie 3V3 du Pico (H1 broche 5) | INA, RTC, EEPROM, BME280, pull-ups I2C0.                                  |


## 2. Synoptique de la carte interface

![Synoptique de la carte interface](synoptique_interface.svg)

## 3. Interconnexion carte fille ↔ interface

### K2 (carte fille, 12P) ↔ H3 (interface, 1×12)


| Broche | Pico | Interface | Fonction firmware                |
| ------ | ---- | --------- | -------------------------------- |
| 1      | GP0  | U0TX      | `Serial1` TX (VE.Direct Victron) |
| 2      | GP1  | U0RX      | `Serial1` RX (VE.Direct Victron) |
| 3      | GND  | GND       |                                  |
| 4      | GP2  | INT\_PIO  | RST du W5500 (§8)                |
| 5      | GP3  | INT\_RTC  | INT du W5500 (§8)                |
| 6      | GP4  | SDA0      | `Wire` SDA                       |
| 7      | GP5  | SCL0      | `Wire` SCL                       |
| 8      | GND  | GND       |                                  |
| 9      | GP8  | U1TX      | CS du W5500 (§8)                 |
| 10     | GP9  | U1RX      | non utilisé (UART AnyTone)       |
| 11, 12 | GND  | GND       |                                  |


### K3 (carte fille, 20P) ↔ H1 (interface, 1×20)


| Broche | Carte fille | Interface              | Remarque                                                |
| ------ | ----------- | ---------------------- | ------------------------------------------------------- |
| 1      | GND         | GND                    |                                                         |
| 2      | +5V (VSYS)  | +5V via D1 SS24        | Alimentation de la carte fille.                         |
| 3      | GND         | GND                    |                                                         |
| 4      | 3V3\_ENI    | NC                     | 3V3\_EN laissé libre (le Pico reste allumé).            |
| 5      | +3V3        | +3V3                   | La sortie 3V3 du Pico alimente le 3,3 V de l'interface. |
| 6      | GND         | GND                    |                                                         |
| 7      | NC          | GP28                   | Non relié : GP28 = RXEN 433 sur la fille.               |
| 8      | GND         | GND                    |                                                         |
| 9      | GP27        | SCL1                   | `Wire1` SCL                                             |
| 10     | GP26        | SDA1                   | `Wire1` SDA                                             |
| 11     | GND         | GND                    |                                                         |
| 12     | NC          | GP22                   | Non relié                                               |
| 13     | GND         | GND                    |                                                         |
| 14..17 | NC          | GP21, GP20, GP19, GP18 | Non reliés (radio 433 sur la fille)                     |
| 18     | GND         | GND                    |                                                         |
| 19, 20 | NC          | GP17, GP16             | Non reliés                                              |


Les nets GP16..GP22/GP28 de l'interface (H1, H2) ne sont donc reliés à rien avec cette carte fille.

## 4. Carte fille RP-LoRA_Mini_v3_dual

### Pico W (U1)


| Broche | GPIO | Net              |     | Broche | GPIO      | Net                                 |
| ------ | ---- | ---------------- | --- | ------ | --------- | ----------------------------------- |
| 1      | GP0  | GPIO0 → K2.1     |     | 21     | GP16      | MISO2 (433)                         |
| 2      | GP1  | GPIO1 → K2.2     |     | 22     | GP17      | NSS2 (433)                          |
| 3      | GND  |                  |     | 23     | GND       |                                     |
| 4      | GP2  | GPIO2 → K2.4     |     | 24     | GP18      | SCK2 (433)                          |
| 5      | GP3  | GPIO3 → K2.5     |     | 25     | GP19      | MOSI2 (433)                         |
| 6      | GP4  | GPIO4 → K2.6     |     | 26     | GP20      | DIO12 (433 DIO1)                    |
| 7      | GP5  | GPIO5 → K2.7     |     | 27     | GP21      | NRST2 (433)                         |
| 8      | GND  |                  |     | 28     | GND       |                                     |
| 9      | GP6  | RXEN1 (868)      |     | 29     | GP22      | BUSY2 (433)                         |
| 10     | GP7  | BUSY1 (868)      |     | 30     | RUN       | SW1 (via R13 1 k)                   |
| 11     | GP8  | GPIO8 → K2.9     |     | 31     | GP26      | GPIO26 → K3.10                      |
| 12     | GP9  | GPIO9 → K2.10    |     | 32     | GP27      | GPIO27 → K3.9                       |
| 13     | GND  |                  |     | 33     | AGND      | GND                                 |
| 14     | GP10 | NRST1 (868)      |     | 34     | GP28      | RXEN2 (433)                         |
| 15     | GP11 | DIO11 (868 DIO1) |     | 35     | ADC\_VREF | NC                                  |
| 16     | GP12 | MISO1 (868)      |     | 36     | 3V3(OUT)  | +3V3 → K3.5                         |
| 17     | GP13 | NSS1 (868)       |     | 37     | 3V3\_EN   | 3V3\_EN (grilles Q1/Q2, R16 → K3.4) |
| 18     | GND  |                  |     | 38     | GND       |                                     |
| 19     | GP14 | SCK1 (868)       |     | 39     | VSYS      | +5V ← K3.2                          |
| 20     | GP15 | MOSI1 (868)      |     | 40     | VBUS      | NC                                  |


BOOT : SW2 vers GND. Brochage radio identique à `platformio.ini`
(`P_LORA_*` = 868 sur SPI1, `P_APRS_*` = 433 sur SPI0).

### Modules E22 (U4 E22-900M30S 868 MHz, U3 E22-400M33S 433 MHz)


| Broche              | Nom  | 868 (U4)                          | 433 (U3)                          |
| ------------------- | ---- | --------------------------------- | --------------------------------- |
| 1-5, 11, 12, 20, 22 | GND  | GND                               | GND                               |
| 6                   | RXEN | R11 220 Ω → GP6                   | R15 220 Ω → GP28                  |
| 7                   | TXEN | relié à DIO2 (+ LED6 via R12 1 k) | relié à DIO2 (+ LED7 via R14 1 k) |
| 8                   | DIO2 | → TXEN                            | → TXEN                            |
| 9, 10               | VCC  | P5V1                              | P5V2                              |
| 13                  | DIO1 | GP11                              | GP20                              |
| 14                  | BUSY | GP7                               | GP22                              |
| 15                  | NRST | GP10                              | GP21                              |
| 16                  | MISO | GP12                              | GP16                              |
| 17                  | MOSI | GP15                              | GP19                              |
| 18                  | SCK  | GP14                              | GP18                              |
| 19                  | NSS  | GP13                              | GP17                              |
| 21                  | ANT  | NC (antenne IPEX)                 | NC (antenne IPEX)                 |


TXEN est piloté par le module lui-même (DIO2, `SX126X_DIO2_AS_RF_SWITCH`). La LED s'allume en émission.
Découplage : 2 × 100 nF + 2 × 47 µF par module. Alimentation : +5V → D1/D2 SS24 → Q1/Q2 AO3422 (grille = 3V3_EN) → P5V1/P5V2.

## 5. Carte interface : connecteurs

### H2 extension (2×20)


| Broche | Net  | Broche | Net   |
| ------ | ---- | ------ | ----- |
| 1      | GND  | 2      | U0TX  |
| 3      | +5V  | 4      | U0RX  |
| 5      | GND  | 6      | GND   |
| 7      | NC   | 8      | NC    |
| 9      | +3V3 | 10     | NC    |
| 11     | GND  | 12     | SDA0  |
| 13     | GP28 | 14     | SCL0  |
| 15     | GND  | 16     | GND   |
| 17     | SCL1 | 18     | U1TX  |
| 19     | SDA1 | 20     | U1RX  |
| 21     | GND  | 22     | GND   |
| 23     | GP22 | 24     | GND   |
| 25     | GND  | 26     | DTMF  |
| 27     | GP21 | 28     | GND   |
| 29     | GP20 | 30     | GENCW |
| 31     | GP19 | 32     | GND   |
| 33     | GP18 | 34     | VDD   |
| 35     | GND  | 36     | VDD   |
| 37     | GP17 | 38     | GND   |
| 39     | GP16 | 40     | GND   |


### U10 TCA9555 (0x20 sur `Wire1`, bus SDAH/SCLH 5 V)


| Port | Broche | Net   | Bit firmware       | Fonction                     |
| ---- | ------ | ----- | ------------------ | ---------------------------- |
| P00  | 4      | RLY11 | 0 (set relais 1)   | Bobine RLY1, broche 1        |
| P01  | 5      | RLY18 | 1 (reset relais 1) | Bobine RLY1, broche 8        |
| P02  | 6      | RLY21 | 2 (set relais 2)   | Bobine RLY2, broche 1        |
| P03  | 7      | RLY28 | 3 (reset relais 2) | Bobine RLY2, broche 8        |
| P04  | 8      | RLY31 | 4 (set relais 3)   | Bobine RLY3, broche 1        |
| P05  | 9      | RLY38 | 5 (reset relais 3) | Bobine RLY3, broche 8        |
| P06  | 10     | RLY41 | 6 (set relais 4)   | Bobine RLY4, broche 1        |
| P07  | 11     | RLY48 | 7 (reset relais 4) | Bobine RLY4, broche 8        |
| P10  | 13     | Q1    |                    | DTMF (H4.1)                  |
| P11  | 14     | Q2    |                    | DTMF (H4.2)                  |
| P12  | 15     | Q3    |                    | DTMF (H4.3)                  |
| P13  | 16     | Q4    |                    | DTMF (H4.4)                  |
| P14  | 17     | NSTQ  |                    | DTMF (H4.6), tonalité valide |
| P15  | 18     | CAM   |                    | CD4066 contrôle B (AM → MIC) |
| P16  | 19     | CCW   |                    | CD4066 contrôle A (CW → MIC) |
| P17  | 20     | CPTT  |                    | PC817 → PTT                  |


INT# (1) → INT_PIO (GP2), pull-up R40 10 k vers +3V3. A0/A1/A2 à GND. VCC +5V.
Sens validé par le code de test de la carte : bit `2×N` = fermeture, bit `2×N+1` = ouverture (impulsion).

### Borniers de puissance (WJ500V-5.08-2P)


| Bornier | Broche 1                              | Broche 2                               |
| ------- | ------------------------------------- | -------------------------------------- |
| K5      | Batterie 12 V (VBAT, côté IN+1)       | GND                                    |
| K6      | Sortie RLY1 (VDD commuté)             | GND                                    |
| K7      | Sortie RLY2 (VDD commuté)             | GND                                    |
| K9      | Sortie RLY3 (+5V commuté)             | GND                                    |
| K10     | Sortie RLY4 (+5V commuté)             | GND                                    |
| K8      | Solaire : arrivée panneau (côté IN+2) | Solaire : vers le chargeur (côté IN-2) |


Les deux contacts de chaque relais sont en parallèle (4 A).

### U11 INA3221 (0x42 : A0 relié à SDA, sur `Wire`)


| Voie | Broches               | Shunt     | Mesure                               |
| ---- | --------------------- | --------- | ------------------------------------ |
| 1    | IN+1 (12) / IN-1 (11) | R39 33 mΩ | Batterie : VBAT → VDD                |
| 2    | IN+2 (15) / IN-2 (14) | R45 33 mΩ | Solaire (K8)                         |
| 3    | IN+3 (2) / IN-3 (1)   | R48 33 mΩ | Sortie du régulateur 5 V : P5V → +5V |


Filtres d'entrée : 2 × 10 Ω + 100 nF par voie. WARNING (8), CRITICAL (9), TC (13) : pull-up 10 k vers +3V3, non
reliés au Pico. PV (10) via R37 → VPU (16).

**Plages de mesure (identiques sur les 3 voies, shunt 33 mΩ)**


| Grandeur                             | Pleine échelle INA3221  | Avec 33 mΩ                                               |
| ------------------------------------ | ----------------------- | -------------------------------------------------------- |
| Tension shunt                        | ±163,8 mV, pas de 40 µV | Courant ±4,96 A, pas de 1,21 mA                          |
| Tension bus (IN−, par rapport à GND) | 0 à 26 V, pas de 8 mV   | Batterie 12 V et panneau 12 V (Voc ≈ 22 V) dans la plage |
| Dissipation du shunt                 |                         | 0,81 W à 4,96 A (I² × R)                                 |


Limites : au-delà de 4,96 A la mesure sature. Les relais 1 et 2 (4 A chacun) sont sur la voie 1, et le régulateur
(5 A) sur la voie 3 : à pleine charge, le courant lu plafonne. Un panneau de plus de 26 V en circuit ouvert
(panneau « 24 V ») dépasse la tension maximale des entrées de l'INA3221.

### I2C1 Ext. : K1..K4 (PZ254V 4P)


| Bornier | Voie TCA9546 | Extenseur | 1   | 2         | 3         | 4   |
| ------- | ------------ | --------- | --- | --------- | --------- | --- |
| K1      | 0            | U3        | +5V | LD0 (SDA) | LC0 (SCL) | GND |
| K2      | 1            | U5        | +5V | LD1       | LC1       | GND |
| K3      | 2            | U6        | +5V | LD2       | LC2       | GND |
| K4      | 3            | U8        | +5V | LD3       | LC3       | GND |


Pull-ups côté câble : 330 Ω vers +5V. Côté multiplexeur : 4,7 kΩ vers +5V. TCA9546 : A0..A2 à GND (0x70),
RESET# tiré à +5V par R11.

### Liaison radio et capteurs


| Connecteur            | 1    | 2   | 3    | 4    | 5   | 6    | 7    | 8                     | 9                     |
| --------------------- | ---- | --- | ---- | ---- | --- | ---- | ---- | --------------------- | --------------------- |
| K11 TRX Telco         | DTMF | MIC | PTT  | GND  |     |      |      |                       |                       |
| K12 RJ45 AnyTone D578 | URX  | NC  | UTX  | SPK  | GND | CW   | GND  | GND                   |                       |
| K13 BME280            | +3V3 | GND | SDA0 | SCL0 |     |      |      |                       |                       |
| H4 DTMF (1×9)         | Q1   | Q2  | Q3   | Q4   | NC  | NSTQ | DTMF | +5V/GND (R27/R33 0 Ω) | +5V/GND (R26/R32 0 Ω) |


H4 broches 8 et 9 : une seule des deux 0 Ω doit être montée par broche, sinon +5V est en court-circuit avec GND.

## 6. Bus I2C et adresses


| Bus            | Broches Pico | Niveau           | Composant                     | Adresse                        |
| -------------- | ------------ | ---------------- | ----------------------------- | ------------------------------ |
| `Wire` (I2C0)  | GP4 / GP5    | 3,3 V            | INA3221                       | 0x42                           |
|                |              |                  | RX8025T                       | 0x32                           |
|                |              |                  | M24M01                        | 0x50 (+0x51 pour la 2ᵉ moitié) |
|                |              |                  | BME280 (K13)                  | 0x76 ou 0x77 selon le module   |
|                |              |                  | MPPT MakerPower (hors schéma) | 0x12                           |
| `Wire1` (I2C1) | GP26 / GP27  | 5 V après BSS138 | TCA9555                       | 0x20                           |
|                |              |                  | TCA9546A                      | 0x70, puis K1..K4              |


## 7. UART


| UART                          | Broches Pico    | Destination                                                         |
| ----------------------------- | --------------- | ------------------------------------------------------------------- |
| UART0 (`Serial1` du firmware) | GP0 TX / GP1 RX | U0TX/U0RX → H2 broches 2/4 uniquement (pas d'adaptation de niveau). |
| UART1                         | GP8 TX / GP9 RX | SN74LVC1T45 → UTX/URX 5 V → K12 RJ45 (AnyTone).                     |


## 8. Module Ethernet W5500 (ajouté, hors schéma)

Sur le SPI0 de la radio 433. AnyTone, DTMF, audio et I2C1 Ext. ne sont pas utilisés : leurs broches sont reprises.


| W5500            | Pico               | Remarque                                                                                                    |
| ---------------- | ------------------ | ----------------------------------------------------------------------------------------------------------- |
| SCK, MOSI, MISO  | GP18, GP19, GP16   | À souder sur la carte fille : ces nets n'arrivent pas sur l'interface. Fils courts.                         |
| CS               | GP8                | Pull-up 10 k vers +3V3 : le module reste muet tant que le firmware n'a pas démarré. U13 recopie vers K12.   |
| INT              | GP3                | Résistance série 1 k : ligne partagée avec l'INT# du RX8025T (inactive, alarmes non utilisées).             |
| RST              | GP2                | Tiré à 0 ou relâché, jamais à 1. Partagé avec l'INT# du TCA9555 (pull-up R40).                               |
| 3V3, GND         | +3V3, GND          | De l'ordre de 80 mA à 10 Mbit/s, 130 mA à 100 Mbit/s (à mesurer).                                           |


- GP9 n'est pas utilisable : la sortie de U12 le pilote.
- **Ne pas couper l'alimentation du W5500 seul** (relais) : éteint, il chargerait le bus SPI par ses broches et la radio
  433 deviendrait sourde. Pour économiser : `eth off` (PHY en veille).
- Le W5500 ne croise pas les paires tout seul (pas d'auto-MDIX) : passer par un switch.
