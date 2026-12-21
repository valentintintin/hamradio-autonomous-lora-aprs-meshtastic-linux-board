#include "fm/FmGen.h"
#include <ctype.h>

static const char* const MORSE_LETTERS[26] = {
  ".-", "-...", "-.-.", "-..", ".", "..-.", "--.", "....", "..", ".---", "-.-", ".-..", "--",
  "-.", "---", ".--.", "--.-", ".-.", "...", "-", "..-", "...-", ".--", "-..-", "-.--", "--.."};
static const char* const MORSE_DIGITS[10] = {
  "-----", ".----", "..---", "...--", "....-", ".....", "-....", "--...", "---..", "----."};

static const char* morseCode(char c) {
  if (c >= 'A' && c <= 'Z') return MORSE_LETTERS[c - 'A'];
  if (c >= '0' && c <= '9') return MORSE_DIGITS[c - '0'];
  switch (c) {
    case '/': return "-..-.";
    case '?': return "..--..";
    case '.': return ".-.-.-";
    case ',': return "--..--";
    case '-': return "-....-";
    default: return nullptr;
  }
}

void fmMorse(FmSink& out, const char* text, uint8_t wpm, uint16_t toneHz) {
  if (!wpm) {
    return;
  }
  const uint32_t dit = 19200000u / wpm;  // 1200/wpm ms en 1/16 µs (erreur < 1 unité)
  uint32_t gap = 0;                      // silences cumulés : un seul événement avant le prochain élément
  for (; *text; text++) {
    if (*text == ' ') {
      gap += 4 * dit;  // 3 déjà posés après la lettre précédente
      continue;
    }
    const char* code = morseCode((char)toupper((unsigned char)*text));
    if (!code) {
      continue;
    }
    for (; *code; code++) {
      if (gap) {
        out.put(0, gap);
      }
      out.put(toneHz, (*code == '-' ? 3 : 1) * dit);
      gap = dit;
    }
    gap += 2 * dit;
  }
  gap += 4 * dit;
  out.put(0, gap);
}

void fmSstvHeader(FmSink& out, const SSTVMode_t& m) {
  out.put(1900, fmUs(300000));
  out.put(1200, fmUs(10000));
  out.put(1900, fmUs(300000));
  out.put(1200, fmUs(30000));  // bit de start VIS
  uint8_t ones = 0;
  for (uint8_t mask = 0x01; mask < 0x80; mask <<= 1) {  // 7 bits, poids faible d'abord
    bool one = m.visCode & mask;
    ones += one;
    out.put(one ? 1100 : 1300, fmUs(30000));
  }
  out.put(ones & 1 ? 1100 : 1300, fmUs(30000));  // parité paire
  out.put(1200, fmUs(30000));                     // stop
}

// Conversion RGB -> YCbCr en entiers (même résultat que le double de RadioLib, à 1 niveau près).
void fmSstvLine(FmSink& out, const SSTVMode_t& m, uint16_t y, const uint8_t* rgb) {
  const bool r36 = m.visCode == RADIOLIB_SSTV_ROBOT_36;
  const bool robot = r36 || m.visCode == RADIOLIB_SSTV_ROBOT_72;
  if (y == 0 && (m.visCode == RADIOLIB_SSTV_SCOTTIE_1 || m.visCode == RADIOLIB_SSTV_SCOTTIE_2 ||
                 m.visCode == RADIOLIB_SSTV_SCOTTIE_DX)) {
    out.put(1200, fmUs(9000));  // synchro de départ des modes Scottie
  }
  for (uint8_t i = 0; i < m.numTones; i++) {
    const tone_t& t = m.tones[i];
    if (t.type == tone_t::GENERIC && t.len > 0) {
      uint16_t f = t.freq;
      if (r36 && i == 3 && (y & 1)) {
        f = 2300;  // séparateur Cb des lignes impaires
      }
      out.put(f, fmUs((uint32_t)t.len));
      continue;
    }
    // Chroma Robot : pixels moitié moins longs (137,5 µs en Robot36, exact en 1/16 µs)
    const uint32_t len = fmUs(m.scanPixelLen) >> (robot && t.type != tone_t::SCAN_GREEN_Y ? 1 : 0);
    for (uint16_t x = 0; x < m.width; x++) {
      const int32_t r = rgb[3 * x], g = rgb[3 * x + 1], b = rgb[3 * x + 2];
      int32_t v;
      if (t.type == tone_t::SCAN_GREEN_Y) {
        v = robot ? 16 + ((16829 * r + 33038 * g + 6416 * b) >> 16) : g;
      } else if (t.type == tone_t::SCAN_BLUE_CB) {
        const int32_t cb = 128 + ((-9714 * r - 19070 * g + 28784 * b) >> 16);
        const int32_t cr = 128 + ((28784 * r - 24103 * g - 4681 * b) >> 16);
        v = r36 ? ((y & 1) ? cb : cr) : robot ? cb : b;  // Robot36 : Cr sur les lignes paires, Cb sur les impaires
      } else {
        v = robot ? 128 + ((28784 * r - 24103 * g - 4681 * b) >> 16) : r;
      }
      out.put(1500 + v * 800 / 255, len);
    }
  }
}
