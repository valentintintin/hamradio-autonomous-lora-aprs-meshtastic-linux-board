#pragma once

// Reboots d'auto-réparation (radio sourde, bus I2C mort) : au plus 3 d'affilée,
// ensuite mode dégradé sans reboot plutôt qu'une boucle infinie sur un site inaccessible.
// Le compteur vit en scratch (survit au reboot logiciel, pas à une coupure).

// Reboot propre si la limite n'est pas atteinte. false = rien fait (limite atteinte ou reboot impossible).
bool selfHealReboot();

// À appeler à chaque constat de problème : repousse la remise à zéro du compteur.
void selfHealProblem();

// Périodique (taskWatchdog) : compteur remis à 0 après 10 min sans problème.
void selfHealTick();
