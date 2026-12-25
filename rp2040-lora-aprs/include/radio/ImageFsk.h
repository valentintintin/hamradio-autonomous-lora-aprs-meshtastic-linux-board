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

// Réception OTA (`ota fsk`, `ota lora`) : mêmes paquets que l'image, dans l'autre sens. Pour l'instant on compte seulement
// (pas d'écriture en flash) : de quoi choisir le débit qui passe. Plafond = un slot firmware (0xC0000, flash.h du bootloader).
constexpr uint32_t OTA_FSK_MAX_BYTES = 0xC0000;
constexpr uint16_t OTA_FSK_MAX_PKTS = (OTA_FSK_MAX_BYTES + IMG_PKT_DATA - 1) / IMG_PKT_DATA;

struct FskRxTally {
  uint16_t total;   // annoncé par la première trame valide, 0 avant
  uint16_t unique;  // numéros distincts reçus
  uint16_t bad;     // CRC faux, longueur ou en-tête incohérent
  float rssiMin;    // pire RSSI des trames valides, 0 avant la première
  uint8_t seen[(OTA_FSK_MAX_PKTS + 7) / 8];
};

void fskRxTallyReset(FskRxTally& t);
// len = 0 : trame reçue mais illisible (CRC). false si la trame est rejetée (comptée dans `bad`).
bool fskRxTallyAdd(FskRxTally& t, const uint8_t* pkt, size_t len, float rssi);
