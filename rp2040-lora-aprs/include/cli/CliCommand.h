#pragma once

#include <Print.h>

// Commandes communes à l'USB et au réseau : `mesh ...`, cible, puis CommandHandler. false : commande inconnue.
// Appelée seulement par la tâche cli (tampon de réponse MeshCore statique).
bool cliRun(const char* cmd, Print& out);

// Une ligne reçue par telnet ou HTTP. Refuse ce qui est réservé à l'USB.
void cliRunRemote(const char* cmd, Print& out);
