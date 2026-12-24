#pragma once

#include <Print.h>

// Ethernet (W5500) : telnet et HTTP, servis par la tâche cli. Une puce absente ou en panne ne redémarre jamais la
// carte : elle est réinitialisée à chaud toutes les ETH_CHECK_PERIOD_MS.
#define ETH_CHECK_PERIOD_MS 30000
#define ETH_FALLBACK_POLL_MS 1000  // passage de secours si la ligne INT ne bouge pas

void ethBegin();  // dans setup(), après les relais ; sans effet si eth.enabled=false
void ethPoll();   // à chaque tour de la tâche cli

// Appelables depuis n'importe quelle tâche. La demande est appliquée par la tâche cli, après la réponse à la commande.
void ethRequestPower(bool on);
void ethPrintStat(Print& out);
