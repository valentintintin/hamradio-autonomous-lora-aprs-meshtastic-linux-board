#pragma once

#include <Arduino.h>

// Travaux de la radio 433, appelés à chaque tour par la tâche aprs, seule à toucher cette radio.
// beaconUpdate ne fait que remplir la file d'émission. weatherUpdate et imageUpdate changent le mode de la radio :
// seulement hors émission (AprsDispatcher::isSending() faux) ; ils la rendent en LoRa.
void beaconUpdate();
void weatherUpdate();
void imageUpdate();

// Image FSK (ImageJobs.cpp). La ROM = /img.webp dans LittleFS, écrite seulement par imagePut().
// imageRequestSend : demande l'émission de l'image en ROM ; renvoie nullptr si acceptée, sinon la raison du refus.
// Débit : réglage img.speed. L'émission démarre après delayMs : par radio, la réponse (ack) doit partir avant
// que l'émetteur ne prenne la radio 433 (même délai que le reboot, cf. core/Reboot.h).
const char* imageRequestSend(uint32_t delayMs);
bool imageRomSize(uint32_t& size);  // false : pas d'image en ROM
bool imageRomRemove();              // false : émission en cours ou rien à supprimer
// Écrit l'image en ROM sur `out`, octets bruts après l'en-tête écrit par `header`. nullptr si envoyée, sinon la raison
// (rien n'est alors écrit). Tâche cli seulement.
typedef void (*ImageHeaderFn)(Print& out, uint32_t size, uint32_t crc);
const char* imageRomRead(Print& out, ImageHeaderFn header);
// Réception OTA (OtaReceive.cpp ; `ota fsk` / `ota lora`), réglages ota.*. nullptr si acceptée, sinon la raison.
const char* otaRequestReceive(bool lora, uint32_t delayMs);
#define OTA_RX_FIRST_WAIT_MS 60000  // temps laissé pour lancer l'émetteur après l'ack
void otaPrintStat(Print& out);  // bilan de la dernière réception (ou de celle en cours)
// USB seulement : `args` = "<taille>". Écrit "READY" puis lit la taille en octets sur `in`.
bool imagePut(const char* args, Stream& in, Print& out, void (*beat)());

// Interne à Radio433Jobs.cpp, ImageJobs.cpp et OtaReceive.cpp : un seul travail image ou OTA à la fois.
enum ImageJob : uint8_t { JOB_NONE, JOB_SEND, JOB_RX_FSK, JOB_RX_LORA };
uint8_t currentJob();
bool isReceiveJob(uint8_t j);
bool takeBusy();  // faux : opération déjà en cours
void freeBusy();
void requestJob(ImageJob j, uint32_t delayMs);
void sendRom();                     // tâche aprs seulement
void otaReceiveSession(bool lora);  // tâche aprs seulement
