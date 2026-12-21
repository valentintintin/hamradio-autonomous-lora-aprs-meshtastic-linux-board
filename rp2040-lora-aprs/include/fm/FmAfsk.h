#pragma once

#include "fm/FmGen.h"

// AFSK Bell 202 : 1200 Hz = 1, 2200 Hz = 0, 1200 bauds, phase continue (le NCO du moteur garde la phase).
#define FM_AFSK_MARK_HZ  1200
#define FM_AFSK_SPACE_HZ 2200
#define FM_AFSK_PREAMBLE_FLAGS 45  // TXDELAY de 300 ms (45 fanions), le temps que le squelch du récepteur s'ouvre
#define FM_AX25_MAX_FRAME 330  // 10 adresses de 7 octets + 2 + 256 d'info, plafond défensif

// FCS de l'AX.25 : CRC-16/X.25 (CCITT inversé, init 0xFFFF, XOR final 0xFFFF).
uint16_t fmCrc16(const uint8_t* data, size_t len);

// Trame UI AX.25 (sans FCS) depuis le format TNC2 que produit le moteur APRS : "SRC>DST,VIA1,VIA2*:info".
// Indicatifs en majuscules, SSID 0..15, '*' = relayé (bit H). Rend la longueur, 0 si le texte est invalide
// ou si `cap` est trop petit.
size_t fmAx25Ui(uint8_t* out, size_t cap, const char* tnc2);

// Trame (sans FCS) -> événements : `preambleFlags` fanions 0x7E (TXDELAY : 45 = 300 ms), trame, FCS, 2 fanions.
// Bourrage de bits après cinq 1, NRZI. La durée du bit (833,33 µs) est répartie en unités entières sans dérive :
// durée totale = nombre de bits / 1200 s à 1/16 µs près.
void fmAfsk(FmSink& out, const uint8_t* ax25, size_t len, uint16_t preambleFlags);
