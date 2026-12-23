#pragma once

#include <Arduino.h>

// Priorités (plus haut = plus prioritaire)
#define TASK_PRIO_MESH_LOOP     4   // Dispatcher MeshCore — haute prio (perte de paquets sinon)
#define TASK_PRIO_APRS_LOOP     4   // Dispatcher APRS — haute prio aussi
#define TASK_PRIO_BEACON        1   // Beacons APRS périodiques
#define TASK_PRIO_SENSORS       1   // Lecture capteurs (INA3221/MPPT/BME280/Victron) + historique
#define TASK_PRIO_ENERGY        1   // Supervision énergie (watchdog MPPT, coupure relais sur sous-tension)
#define TASK_PRIO_WEATHER       3   // WH65B FSK — prio > beacon, < radio loops
#define TASK_PRIO_IMAGE         3   // Émission d'image FSK — comme la météo (radio 433)
#define TASK_PRIO_CLI           1   // Commandes série
#define TASK_PRIO_WATCHDOG      1   // Nourrit le watchdog matériel RP2040

// Stack sizes (en words, 1 word = 4 bytes sur ARM)
#define TASK_STACK_MESH         4096
#define TASK_STACK_APRS         4096
#define TASK_STACK_BEACON       2048
#define TASK_STACK_SENSORS      2048
#define TASK_STACK_ENERGY       2048
#define TASK_STACK_WEATHER      2048
#define TASK_STACK_IMAGE        2048
#define TASK_STACK_CLI          2048
#define TASK_STACK_WATCHDOG     2048

// Task functions
void taskMeshLoop(void* params);
void taskAprsLoop(void* params);
void taskAprsBeacon(void* params);
void taskSensors(void* params);
void taskEnergy(void* params);
void taskWeather(void* params);
void taskImage(void* params);
void taskCli(void* params);

// Image FSK (task_image.cpp). La ROM = /img.webp dans LittleFS, écrite seulement par imagePut().
// imageRequestSend : lance l'émission de l'image en ROM dans la tâche image ; renvoie nullptr si lancée, sinon la raison du refus.
// Débit : réglage img.speed. L'émission démarre après delayMs : par radio, la réponse (ack) doit partir avant
// que l'émetteur ne prenne la radio 433 (même délai que le reboot, cf. core/Reboot.h).
const char* imageRequestSend(uint32_t delayMs);
bool imageRomSize(uint32_t& size);  // false : pas d'image en ROM
bool imageRomRemove();              // false : émission en cours ou rien à supprimer
// Réception OTA (`ota fsk` / `ota lora`) dans la tâche image, réglages ota.*. nullptr si lancée, sinon la raison.
const char* otaRequestReceive(bool lora, uint32_t delayMs);
#define OTA_RX_FIRST_WAIT_MS 60000  // temps laissé pour lancer l'émetteur après l'ack
void otaPrintStat(Print& out);  // bilan de la dernière réception (ou de celle en cours)
// USB seulement : `args` = "<taille>" (put) ou "<taille>" (stream). Écrivent "READY" puis lisent la taille en octets sur `in`.
bool imagePut(const char* args, Stream& in, Print& out, void (*beat)());
bool imageStream(const char* args, Stream& in, Print& out, void (*beat)());
void taskWatchdog(void* params);
void watchdogEarlyInit();
bool allTasksAlive();  // faux : une tâche n'a plus battu depuis son seuil (journalisée)
bool watchdogMustFeed(bool alive, uint32_t uptime_ms);  // faux : laisser le chien redémarrer la carte
extern uint32_t g_wdt_reboot_count;
extern bool g_wdt_too_many_reboots;

// Exécute une commande MeshCore dans la tâche mesh (MeshCore n'est pas thread-safe).
// INACTIVE : pas de tâche mesh ; BUSY : pas de réponse en 5 s (reply non modifié).
enum MeshCmdResult { MESH_CMD_OK, MESH_CMD_INACTIVE, MESH_CMD_BUSY };
MeshCmdResult meshRunCommand(const char* cmd, char* reply, size_t reply_size);
