#pragma once

#include <Arduino.h>
#include "config/Settings.h"
#include "hal/Telemetry.h"
#include "ChargeControllerHal.h"
#include "VeDirectParser.h"

extern Settings settings;

// Protocole texte VE.Direct sur UART à 19200 baud (fixe, imposé par Victron).
class VictronHal : public ChargeControllerHal {
public:
  VictronHal(SerialUART& serial) : _serial(&serial), _initialized(false) {}

  bool begin() override {
    // Le Victron envoie ~200 octets/s et on ne lit que toutes les poll_interval :
    // le FIFO par défaut (32 octets) déborderait et recollerait des morceaux de lignes.
    _serial->setFIFOSize(1024);
    _serial->begin(19200);

    // Présence = un bloc valide dans les 3 s (le Victron émet un bloc par seconde).
    const unsigned long start = millis();
    while (millis() - start < 3000 && !_seen_block) {
      pump();
      delay(20);
    }
    _initialized = _seen_block;
    return _initialized;
  }

  bool query(TelemetryData& telemetry) override {
    if (!_initialized) {
      return false;
    }

    pump();

    // Victron muet (câble, panne) : ne pas garder l'ancienne tension, 0 = pas de relevé.
    const unsigned long max_age = max(60000UL, 2UL * settings.energy.poll_interval_ms);
    if (millis() - _last_block_ms > max_age) {
      telemetry.battery_mppt.voltage_mv = 0;
      return false;
    }

    // V est déjà en mV (pas de conversion).
    if (_v.has_v && _v.v_mv > 0) {
      telemetry.battery_mppt.voltage_mv = (float)_v.v_mv;
    }
    if (_v.has_i) {
      telemetry.battery_mppt.current_ma = (float)_v.i_ma;
    }
    if (_v.has_vpv) {
      telemetry.solar_mppt.voltage_mv = (float)_v.vpv_mv;
      // Courant panneau = puissance (W) * 1e6 / tension (mV) ; 0 la nuit (tension nulle).
      telemetry.solar_mppt.current_ma = (_v.vpv_mv > 0 && _v.has_ppv) ? _v.ppv_w * 1e6f / _v.vpv_mv : 0;
    }
    if (_v.has_cs) {
      telemetry.mppt_status = _v.cs;
    }
    // SOC en dixièmes de % (absent sur un MPPT seul).
    if (_v.has_soc && _v.soc_permille >= 0) {
      telemetry.victron_soc = _v.soc_permille / 10.0f;
    }

    return true;
  }

  bool isInitialized() const override { return _initialized; }

  // SOC mesuré par le Victron (absent sur un MPPT seul : victron_soc reste à 0).
  bool getSoc(const TelemetryData& telemetry, float& soc_pct) const override {
    if (telemetry.victron_soc <= 0) {
      return false;
    }
    soc_pct = telemetry.victron_soc;
    return true;
  }

private:
  // Lit tous les octets disponibles ; chaque bloc valide met à jour le cache.
  void pump() {
    while (_serial->available() > 0) {
      const int c = _serial->read();
      if (c >= 0 && _parser.feed((uint8_t)c)) {
        const auto& b = _parser.values();
        if (b.has_v) { _v.has_v = true; _v.v_mv = b.v_mv; }
        if (b.has_i) { _v.has_i = true; _v.i_ma = b.i_ma; }
        if (b.has_vpv) { _v.has_vpv = true; _v.vpv_mv = b.vpv_mv; }
        if (b.has_ppv) { _v.has_ppv = true; _v.ppv_w = b.ppv_w; }
        if (b.has_cs) { _v.has_cs = true; _v.cs = b.cs; }
        if (b.has_soc) { _v.has_soc = true; _v.soc_permille = b.soc_permille; }
        _seen_block = true;
        _last_block_ms = millis();
      }
    }
  }

  SerialUART* _serial;
  bool _initialized;
  bool _seen_block = false;
  unsigned long _last_block_ms = 0;
  VeDirectParser _parser;
  VeDirectParser::Values _v;  // dernières valeurs reçues dans un bloc valide
};
