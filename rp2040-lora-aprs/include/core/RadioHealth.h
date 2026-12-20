#pragma once

#include <stdint.h>

// Radio sourde sans erreur : une SX126x peut sortir du mode RX (glitch, ESD, BUSY bloqué)
// alors que les heartbeats restent bons. Contrôle périodique par lecture de GetStatus.

enum RadioId : int32_t { RADIO_ID_MESH = 1, RADIO_ID_APRS = 2 };

#define RADIO_HEALTH_PERIOD_MS 60000

enum class RadioChipState : uint8_t { Rx, NotRx, Dead };

// Octet GetStatus du SX126x : mode courant bits 6:4 (0x5 = RX) ; 0x00/0xFF = pas de réponse SPI.
RadioChipState radioChipState(uint8_t status);

void radioHealthOk(RadioId id);
void radioHealthRearmed(RadioId id);          // puce répondait mais n'était pas en RX : remise en RX faite
void radioHealthReinit(RadioId id, bool ok);  // reset matériel + reconfiguration tentés
