#pragma once
// API applicative du bootloader double slot (Arduino-pico). Tout ce qu'il faut pour piloter une mise à jour
// et la confirmation depuis le projet, en quelques lignes. Voir README.md.
#include <Arduino.h>

namespace AbSlot {

// Slot dans lequel tourne le code (0 ou 1) ; -1 hors d'un slot (image lancée par SWD sans bootloader).
int current();

// "OK" (confirmé), "TRIAL" (à l'essai), "INVALID" ou "VIDE" pour le slot demandé.
const char *stateName(int slot);

// Une ligne pour la commande de statut : "slot 0 OK ; autre slot : VIDE".
void printStatus(Print &out);

// À appeler quand l'application se juge saine (radios initialisées, N minutes stables…) : invalide l'ancien
// slot puis confirme celui-ci. Sans effet (true) si déjà confirmé ; false si échec ou hors d'un slot.
bool confirm();

// Installation d'une image dans le slot inactif, par morceaux (source : série, radio…).
// Refuse de démarrer tant que le slot courant n'est pas confirmé (sinon on effacerait le seul repli).
class Updater {
public:
    ~Updater() { abort(); }
    bool begin(uint32_t totalSize);                    // totalSize = taille du .bin (en-tête + corps)
    bool write(const uint8_t *data, uint32_t len);     // false : erreur, voir error() ; l'installation est abandonnée
    bool end();                                        // vérifie le CRC sur la flash puis pose l'en-tête (TRIAL)
    void abort();                                      // abandonne : le slot reste invalide, l'ancien firmware continue
    const char *error() const { return _error; }
    uint32_t received() const;
private:
    struct Impl;
    Impl *_w = nullptr;
    const char *_error = "";
};

// Commande série complète, à brancher telle quelle dans la CLI :
//   "info"      -> "slot=<courant> state=<OK|TRIAL> send=<slot dont envoyer le .bin>"
//   "<taille>"  -> "OK", puis lit <taille> octets sur io ; termine par "OTA OK" ou "ERREUR: ..."
// `tick` est appelé régulièrement (heartbeat watchdog). Retourne true si une image a été installée :
// l'appelant redémarre alors (requestReboot) pour la lancer à l'essai.
bool otaCommand(const char *args, Stream &io, void (*tick)() = nullptr);

}  // namespace AbSlot
