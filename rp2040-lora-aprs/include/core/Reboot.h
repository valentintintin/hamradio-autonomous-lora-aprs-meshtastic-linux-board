#pragma once

#include <stdint.h>

// Délais avant redémarrage. Depuis la radio, la réponse n'est mise en file qu'au retour
// de la commande, puis attend le CAD (jusqu'à ~4 s) et le temps d'antenne : redémarrer
// plus tôt la ferait perdre.
constexpr uint32_t REBOOT_DELAY_LOCAL_MS = 100;
constexpr uint32_t REBOOT_DELAY_RADIO_MS = 10000;

enum class RebootResult : uint8_t { Scheduled, AlreadyPending, Failed };

// Reboot volontaire immédiat. Laisse une marque : un slot à l'essai démarre sous le watchdog du bootloader,
// sans elle le reboot d'un ota serait compté (et journalisé) comme un plantage.
void rebootNow();

// Redémarre (ou passe en bootloader USB si `dfu`) après `delayMs`, depuis une tâche dédiée :
// l'appelant (commande CLI/LoRa) peut donc répondre avant. Une seule demande à la fois.
RebootResult requestReboot(bool dfu, uint32_t delayMs);
