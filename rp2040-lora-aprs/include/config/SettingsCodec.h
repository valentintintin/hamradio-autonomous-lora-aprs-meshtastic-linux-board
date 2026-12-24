#pragma once

#include "Settings.h"
#include <stddef.h>

// Réglages en texte « clé valeur » : une ligne par réglage différent du défaut, sous la forme de `set`.
// Même texte dans LittleFS (/settings.txt) et dans la copie EEPROM. Lisible par l'ancien comme par le nouveau
// firmware (retour auto sur l'ancien slot) : une clé inconnue ou une valeur refusée ne coûte que sa ligne.
// Ne jamais réutiliser une clé avec un autre sens ou une autre unité : en créer une.
#define SETTINGS_TEXT_MAX 3000  // pire cas ~2670 octets (toutes chaînes pleines, tout modifié : test_text_worst_case_fits)

// Longueur du texte écrit dans buf (terminé par NUL), -1 s'il ne tient pas dans cap : jamais tronqué.
int settingsToText(const Settings& s, char* buf, size_t cap);
// Défauts, puis chaque ligne rejouée comme un `set` (text est découpé sur place). false : texte non vide sans aucune ligne valide (corrompu).
bool settingsFromText(Settings& s, char* text);

// buf : tampon de travail d'au moins SETTINGS_TEXT_MAX + 1 octets (fourni par l'appelant, pas d'allocation).
bool settingsLoadFromLittleFS(Settings& s, char* buf, size_t cap);
bool settingsSaveToLittleFS(const char* text, size_t len);
