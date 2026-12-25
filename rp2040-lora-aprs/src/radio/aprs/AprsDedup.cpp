#include "radio/aprs/AprsDedup.h"
#include <string.h>

AprsDedup::AprsDedup() {
  memset(_slots, 0, sizeof(_slots));
}

// Source avec SSID (W1AW-1 et W1AW-2 sont deux stations), destination sans :
// c'est un tocall / code de routage, pas une identité, et le path (digis)
// est exclu pour la même raison : la copie digipeatée doit donner le même hash.
// En pratique sans effet : le SSID de destination est presque toujours 0
// (historiquement un raccourci de path, APRS101 ch. 4) et le digipeater ne
// modifie pas la destination.
uint32_t AprsDedup::hash(const aprs::PacketLite& p) const {
  char destNoSsid[aprs::kCallsignLength + 1];
  size_t i = 0;
  for (; p.destination[i] && p.destination[i] != '-' && i < sizeof(destNoSsid) - 1; i++) {
    destNoSsid[i] = p.destination[i];
  }
  destNoSsid[i] = '\0';

  uint32_t h = 5381;
  for (const char* s = p.source; *s; s++) {
    h = (h * 33) ^ (uint8_t)*s;
  }
  h = (h * 33) ^ '>';  // séparateurs : AB>CD != A>BCD
  for (const char* s = destNoSsid; *s; s++) {
    h = (h * 33) ^ (uint8_t)*s;
  }
  h = (h * 33) ^ ':';
  for (const char* s = p.content; *s; s++) {
    h = (h * 33) ^ (uint8_t)*s;
  }
  return h;
}

bool AprsDedup::isDuplicate(uint32_t hash, uint32_t now) const {
  for (uint8_t i = 0; i < APRS_DEDUP_SLOTS; i++) {
    if (_slots[i].valid && _slots[i].hash == hash && (now - _slots[i].timeMs) < APRS_DEDUP_WINDOW_MS) {
      return true;
    }
  }
  return false;
}

void AprsDedup::remember(uint32_t hash, uint32_t now) {
  // Victime : le premier slot libre, sinon le plus ancien. L'âge est calculé
  // par soustraction pour rester correct au rebouclage de millis() (~49 j).
  uint8_t victim = 0;
  for (uint8_t i = 0; i < APRS_DEDUP_SLOTS; i++) {
    if (!_slots[i].valid) {
      victim = i;
      break;
    }
    if (now - _slots[i].timeMs > now - _slots[victim].timeMs) {
      victim = i;
    }
  }
  _slots[victim] = {hash, now, true};
}
