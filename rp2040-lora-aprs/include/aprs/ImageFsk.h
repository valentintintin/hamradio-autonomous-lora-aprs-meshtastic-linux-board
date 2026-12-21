#pragma once

#include <stddef.h>
#include <stdint.h>

// Image par paquets FSK sur la radio 433 : paquets de 255 octets = en-tête (seq, total : 2 x uint16 big-endian)
// + 251 octets de données (le dernier est complété par des 0). Le récepteur (SDR) réassemble par `seq`.
constexpr size_t IMG_PKT_LEN = 255;
constexpr size_t IMG_PKT_HDR = 4;
constexpr size_t IMG_PKT_DATA = IMG_PKT_LEN - IMG_PKT_HDR;
constexpr uint32_t IMG_MAX_BYTES = 131072;  // bien sous les 65535 paquets du champ `total`, et sous la place libre de LittleFS (444 Ko)
constexpr uint16_t IMG_PREAMBLE_BITS = 32;

// Un seul réglage utilisateur (le débit) : déviation et filtre en découlent. Le filtre RX ne sert pas en émission,
// mais beginFSK() l'exige valide. Valeurs mesurées au SDR (OBW 99 % : 13 kHz à 12 kbit/s, 110 kHz à 100, 450 à 300).
struct ImageFskProfile {
  uint16_t kbps;
  float devKhz;
  float rxBwKhz;
};

const ImageFskProfile* imageFskProfile(uint16_t kbps);  // nullptr si le débit n'est pas dans la table

// 0 si l'image est vide ou trop grande.
uint16_t imageFskPacketCount(uint32_t size);

// `n` octets de données (<= IMG_PKT_DATA), complétés par des 0.
void imageFskBuildPacket(uint8_t* out, uint16_t seq, uint16_t total, const uint8_t* data, size_t n);

// Durée d'émission estimée (ms), paquet 0 doublé compris : durée d'antenne + 4 ms d'écart par paquet.
uint32_t imageFskDurationMs(uint32_t size, uint16_t kbps);
