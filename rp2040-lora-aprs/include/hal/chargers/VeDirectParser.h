#pragma once

#include <stdint.h>
#include <stdlib.h>
#include <string.h>

// Parseur VE.Direct (mode texte) sans dépendance matérielle.
// Trame : lignes "<label>\t<valeur>\r\n" ; le bloc finit par "Checksum\t<octet>" et la
// somme de TOUS ses octets (\r\n compris, checksum inclus) modulo 256 doit valoir 0.
// Les valeurs ne sont publiées qu'après un bloc valide : un octet perdu ou une
// étiquette inconnue ne peut donc pas corrompre les mesures.
class VeDirectParser {
public:
  struct Values {
    bool has_v = false, has_i = false, has_vpv = false, has_ppv = false, has_cs = false, has_soc = false;
    int32_t v_mv = 0, i_ma = 0, vpv_mv = 0, ppv_w = 0, cs = 0, soc_permille = 0;
  };

  // true quand ce byte termine un bloc valide ; values() donne alors ses valeurs.
  bool feed(uint8_t c) {
    if (_hex) {  // trame HEX entrelacée (":...\n") : hors somme de contrôle
      if (c == '\n') {
        _hex = false;
      }
      return false;
    }
    if (_expect_checksum) {
      _sum += c;
      const bool ok = !_bad && _sum == 0;
      if (ok) {
        _last = _pending;
      }
      _pending = Values();
      _sum = 0;
      _bad = false;
      _expect_checksum = false;
      return ok;
    }
    if (_len == 0 && c == ':') {
      _hex = true;
      return false;
    }

    _sum += c;
    if (c == '\n') {
      endLine();
      _len = 0;
    } else if (_len < sizeof(_buf)) {
      _buf[_len++] = c;
      if (c == '\t' && _len == 9 && memcmp(_buf, "Checksum", 8) == 0) {
        _expect_checksum = true;
        _len = 0;
      }
    } else {
      _bad = true;  // ligne trop longue : flux désynchronisé, bloc rejeté
    }
    return false;
  }

  const Values& values() const { return _last; }

private:
  void endLine() {
    if (_len && _buf[_len - 1] == '\r') {
      _len--;
    }
    _buf[_len] = 0;
    char* tab = strchr(_buf, '\t');
    if (!tab) {
      return;
    }
    *tab = 0;
    const char* label = _buf;
    const char* value = tab + 1;
    char* end;
    const long n = strtol(value, &end, 10);
    if (end == value || *end) {
      return;  // non numérique ("ON", "---", PID hexa...) : ignoré
    }

    if (!strcmp(label, "V")) { _pending.v_mv = n; _pending.has_v = true; }
    else if (!strcmp(label, "I")) { _pending.i_ma = n; _pending.has_i = true; }
    else if (!strcmp(label, "VPV")) { _pending.vpv_mv = n; _pending.has_vpv = true; }
    else if (!strcmp(label, "PPV")) { _pending.ppv_w = n; _pending.has_ppv = true; }
    else if (!strcmp(label, "CS")) { _pending.cs = n; _pending.has_cs = true; }
    else if (!strcmp(label, "SOC")) { _pending.soc_permille = n; _pending.has_soc = true; }
  }

  char _buf[40 + 1];
  uint8_t _len = 0;
  uint8_t _sum = 0;
  bool _bad = false;
  bool _hex = false;
  bool _expect_checksum = false;
  Values _pending;
  Values _last;
};
