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
