#include "fm/FmAfsk.h"
#include <ctype.h>
#include <string.h>

uint16_t fmCrc16(const uint8_t* data, size_t len) {
  uint16_t crc = 0xFFFF;
  while (len--) {
    crc ^= *data++;
    for (int i = 0; i < 8; i++) {
      crc = crc & 1 ? (crc >> 1) ^ 0x8408 : crc >> 1;
    }
  }
  return ~crc;
}

// Une adresse AX.25 de 7 octets depuis "CALL", "CALL-N" ou "CALL*" (n caractères, sans séparateur).
static bool ax25Address(uint8_t* out, const char* s, size_t n, bool last) {
  size_t i = 0;
  for (; i < n && s[i] != '-' && s[i] != '*'; i++) {
    if (i >= 6 || !isalnum((unsigned char)s[i])) {
      return false;
    }
    out[i] = (uint8_t)(toupper((unsigned char)s[i]) << 1);
  }
  if (i == 0) {
    return false;
  }
  memset(out + i, 0x40, 6 - i);  // espaces
  unsigned ssid = 0;
  bool repeated = false;
  if (i < n && s[i] == '-') {
    for (i++; i < n && isdigit((unsigned char)s[i]); i++) {
      ssid = ssid * 10 + (s[i] - '0');
    }
  }
  if (i < n && s[i] == '*') {
    repeated = true;
    i++;
  }
  if (i != n || ssid > 15) {
    return false;
  }
  out[6] = 0x60 | (repeated ? 0x80 : 0) | (ssid << 1) | (last ? 1 : 0);
  return true;
}

size_t fmAx25Ui(uint8_t* out, size_t cap, const char* tnc2) {
  const char* gt = strchr(tnc2, '>');
  const char* colon = strchr(tnc2, ':');
  if (!gt || !colon || gt > colon) {
    return 0;
  }
  // éléments avant ':' : destination, puis relais (8 au plus)
  const char* items[10];
  size_t lens[10];
  size_t count = 0;
  const char* start = gt + 1;
  for (const char* p = start;; p++) {
    if (*p == ',' || p == colon) {
      if (count == 10) {
        return 0;
      }
      items[count] = start;
      lens[count++] = p - start;
      if (p == colon) {
        break;
      }
      start = p + 1;
    }
  }
  if (count > 9) {
    return 0;
  }
  const size_t infoLen = strlen(colon + 1);
  const size_t total = 7 * (count + 1) + 2 + infoLen;
  if (total > cap) {
    return 0;
  }
  uint8_t* o = out;
  if (!ax25Address(o, items[0], lens[0], false) || !ax25Address(o + 7, tnc2, gt - tnc2, count == 1)) {
    return 0;
  }
  o += 14;
  for (size_t i = 1; i < count; i++, o += 7) {
    if (!ax25Address(o, items[i], lens[i], i == count - 1)) {
      return 0;
    }
  }
  *o++ = 0x03;  // UI
  *o++ = 0xF0;  // pas de couche 3
  memcpy(o, colon + 1, infoLen);
  return total;
}

namespace {
struct BitOut {
  FmSink& out;
  uint32_t n = 0, start = 0;
  uint16_t hz = FM_AFSK_MARK_HZ;
  uint8_t ones = 0;

  // NRZI : un 0 change de ton, un 1 le garde. Bit k : de k*40000/3 à (k+1)*40000/3 unités (833,33 µs).
  void bit(bool one) {
    if (!one) {
      hz = hz == FM_AFSK_MARK_HZ ? FM_AFSK_SPACE_HZ : FM_AFSK_MARK_HZ;
    }
    uint32_t end = ++n * 40000u / 3;
    out.put(hz, end - start);
    start = end;
  }
  void flag() {
    for (int k = 0; k < 8; k++) bit((0x7E >> k) & 1);
    ones = 0;
  }
  // Données : poids faible d'abord, un 0 inséré après cinq 1 consécutifs.
  void byte(uint8_t b) {
    for (int k = 0; k < 8; k++) {
      bool one = (b >> k) & 1;
      bit(one);
      ones = one ? ones + 1 : 0;
      if (ones == 5) {
        bit(false);
        ones = 0;
      }
    }
  }
};
}  // namespace

void fmAfsk(FmSink& out, const uint8_t* ax25, size_t len, uint16_t preambleFlags) {
  if (len == 0 || len > FM_AX25_MAX_FRAME) {
    return;
  }
  BitOut b{out};
  for (uint16_t i = 0; i < preambleFlags; i++) b.flag();
  for (size_t i = 0; i < len; i++) b.byte(ax25[i]);
  const uint16_t fcs = fmCrc16(ax25, len);
  b.byte(fcs & 0xFF);  // poids faible d'abord
  b.byte(fcs >> 8);
  b.flag();
  b.flag();
}
