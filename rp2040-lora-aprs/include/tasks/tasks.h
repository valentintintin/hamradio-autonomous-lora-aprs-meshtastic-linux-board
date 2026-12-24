#pragma once

#include <Arduino.h>

// Priorités (plus haut = plus prioritaire)
#define TASK_PRIO_MESH_LOOP     4   // Dispatcher MeshCore — haute prio (perte de paquets sinon)
#define TASK_PRIO_APRS_LOOP     4   // Radio 433 : APRS, balises, météo, image — haute prio aussi
#define TASK_PRIO_SENSORS       1   // Lecture capteurs (INA3221/MPPT/BME280/Victron), relais sur sous-tension, historique
#define TASK_PRIO_CLI           1   // Commandes série
#define TASK_PRIO_WATCHDOG      1   // Nourrit le watchdog matériel RP2040

// Stack sizes (en words, 1 word = 4 bytes sur ARM)
#define TASK_STACK_MESH         4096
#define TASK_STACK_APRS         4096
#define TASK_STACK_SENSORS      2048
#define TASK_STACK_CLI          2048
#define TASK_STACK_WATCHDOG     2048

// Task functions
void taskMeshLoop(void* params);
void taskAprsLoop(void* params);
void taskSensors(void* params);
void taskCli(void* params);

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
