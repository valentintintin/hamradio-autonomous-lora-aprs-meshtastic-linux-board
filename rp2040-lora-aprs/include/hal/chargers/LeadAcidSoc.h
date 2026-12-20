#pragma once

// Tension batterie plomb 12 V (mV) -> SOC (%), par paliers de 10 % (0 % en tête, 100 % en queue), interpolée.
// shortcut: la tension hors repos fausse le résultat (haute en charge, basse en décharge),
// pas de compensation courant/température ; à remplacer par un vrai suivi si le SOC doit être précis.
inline float leadAcidSocFromMv(float mv) {
  static const float table_mv[] = {10500, 11510, 11660, 11810, 11960, 12100, 12240, 12370, 12500, 12620, 12730};
  const int n = sizeof(table_mv) / sizeof(table_mv[0]);
  if (mv <= table_mv[0]) {
    return 0.0f;
  }
  for (int i = 1; i < n; i++) {
    if (mv < table_mv[i]) {
      return (i - 1 + (mv - table_mv[i - 1]) / (table_mv[i] - table_mv[i - 1])) * 10.0f;
    }
  }
  return 100.0f;
}
