#pragma once

#include <stdint.h>
#include <cstring>


struct AprsSettings {
  char callsign[10];
  char destination[7];
  char path[16];
  char pathTelemetry[16];
  char symbol;
  char symbolTable;
  float latitude;
  float longitude;
  int16_t altitude;
  bool digipeaterEnabled;
  uint32_t intervalPosition_ms;
  uint32_t intervalTelemetry_ms;
  uint32_t intervalWeather_ms;
  uint32_t intervalStatus_ms;  // filet de sécurité : envoi forcé même si l'état n'a pas changé
  char comment[32];
};

struct RadioSettings {
  float aprs_freq;
  float aprs_bw;
  uint8_t aprs_sf;
  uint8_t aprs_cr;
  int8_t aprs_tx_power;
  bool aprs_cad_enabled;
  uint8_t aprs_interference_threshold;   // dB au-dessus du noise floor, 0 = désactivé (cf. MeshCore int.thresh)
  uint16_t aprs_agc_reset_interval_s;    // 0 = désactivé (cf. MeshCore agc.reset.interval)
};

struct WeatherSettings {
  bool wh65b_enabled;
  uint32_t wh65b_interval_ms;
  uint32_t wh65b_rx_timeout_ms;
  float wh65b_freq_mhz;  // écoute et retransmission FSK ; prise en compte au prochain cycle météo

  // Retransmission RF brute d'une trame WH65B décodée (mêmes octets, même fréquence) : pas une conversion APRS.
  bool resend_enabled;
  int8_t resend_power_dbm;
  uint32_t resend_delay_ms;
};

// Seuls nom et région sont persistés : le secret du canal est dérivé du nom par sha256 au chargement.
struct MeshChannelSettings {
  char name[32];    // "" = slot inutilisé
  char region[31];
};

// Image FSK (commande `img`). Débit : 12, 30, 50, 100, 150, 200 ou 300 kbit/s (cf. ImageFsk.h).
struct ImageSettings {
  uint16_t speed_kbps;
  float freq_mhz;
  int8_t power_dbm;  // pas de plafond autre que celui de la puce
  uint8_t repeat;    // émissions supplémentaires après la première
};

// Réception firmware par radio 433 (`ota fsk` / `ota lora`) : mêmes paquets que l'image, fréquence à part.
struct OtaSettings {
  float freq_mhz;
  uint16_t fsk_kbps;   // table de ImageFsk.h
  uint8_t lora_sf;
  float lora_bw_khz;
  uint8_t lora_cr;     // 5 à 8 (4/5 à 4/8)
};

struct EnergySettings {
  uint32_t poll_interval_ms;

  // 0 = ne pas toucher au réglage usine de la carte MPPT (poussé au chip seulement si > 0).
  uint16_t mppt_pwr_off_mv;
  uint16_t mppt_pwr_on_mv;

  // Au bout de ce délai en mode manuel, le relais rend la main à cutoff/périodique. 0 = jamais.
  uint32_t relay_manual_timeout_ms;
};

struct SystemSettings {
  uint32_t telemetry_log_interval_ms;
  bool telemetry_log_enabled;
  bool event_log_enabled;
  uint8_t log_level;
  // Prise d'effet au reboot (tâches créées une seule fois dans setup()). Énergie, relais, capteurs,
  // historiques et watchdog tournent toujours : seules les radios et leurs tâches sont concernées.
  bool aprs_enabled;  // radio 433 : APRS, balises, météo WH65B
  bool mesh_enabled;  // radio 868 : répéteur MeshCore
};

// Ethernet (W5500), IP fixe. Prise d'effet au reboot.
struct EthSettings {
  bool enabled;
  uint8_t ip[4];
  uint8_t mask[4];
  uint8_t gateway[4];
};

#define RELAY_COUNT       4

struct Settings {
  AprsSettings aprs;
  RadioSettings radio;
  WeatherSettings weather;
  EnergySettings energy;
  SystemSettings system;
  MeshChannelSettings mesh_channels[MAX_GROUP_CHANNELS];

  // L'état ON/OFF courant n'est pas ici (non persisté) : il vit dans RelayHal, restauré seulement
  // par un reset à chaud ; un démarrage à froid applique boot_on.
  // TODO renommer les variables car on s'y perd
  struct Relay {
    // debounce_ms : la tension doit rester du côté opposé à la décision courante pendant ce délai avant bascule.
    uint16_t min_voltage_mv;
    uint16_t restore_voltage_mv;
    uint32_t debounce_ms;
    uint32_t off_duration_ms;
    uint32_t on_duration_ms;
    bool boot_on; // position imposée au démarrage à froid (les relais bistables gardent la leur)
  };
  Relay relay[RELAY_COUNT];

  ImageSettings image;
  OtaSettings ota;
  EthSettings eth;
};

inline Settings getDefaultSettings(Settings &s) {

  strncpy(s.aprs.callsign, "F4HVV-15", sizeof(s.aprs.callsign));
  strncpy(s.aprs.destination, "APRS", sizeof(s.aprs.destination));
  strncpy(s.aprs.path, "WIDE1-1", sizeof(s.aprs.path));
  s.aprs.pathTelemetry[0] = '\0';
  s.aprs.symbol = '#';
  s.aprs.symbolTable = '/';
  s.aprs.latitude = 0.0f;
  s.aprs.longitude = 0.0f;
  s.aprs.altitude = 0;
  s.aprs.digipeaterEnabled = true;
  s.aprs.intervalPosition_ms = 43200000;
  s.aprs.intervalTelemetry_ms = 3600000;
  s.aprs.intervalWeather_ms = 900000;
  s.aprs.intervalStatus_ms = 21600000;
  strncpy(s.aprs.comment, "APRS Digi + Meshcore", sizeof(s.aprs.comment));

  s.radio.aprs_freq = 433.775f;
  s.radio.aprs_bw = 125.0f;
  s.radio.aprs_sf = 12;
  s.radio.aprs_cr = 5;
  s.radio.aprs_tx_power = 22;
  s.radio.aprs_cad_enabled = false;
  s.radio.aprs_interference_threshold = 0;
  s.radio.aprs_agc_reset_interval_s = 0;

  s.weather.wh65b_enabled = true;
  s.weather.wh65b_interval_ms = 600000;
  s.weather.wh65b_rx_timeout_ms = 60000;
  s.weather.wh65b_freq_mhz = 433.92f;
  s.weather.resend_enabled = false;
  s.weather.resend_power_dbm = 10;
  s.weather.resend_delay_ms = 5000;

  // Canal 0 = "Public" (PSK bien connue) par défaut, autres slots inutilisés.
  for (auto& ch : s.mesh_channels) {
    ch.name[0] = '\0';
    ch.region[0] = '\0';
  }
  strncpy(s.mesh_channels[0].name, "Public", sizeof(s.mesh_channels[0].name));
  strncpy(s.mesh_channels[0].region, "*", sizeof(s.mesh_channels[0].region));

  s.energy.poll_interval_ms = 30000;
  s.energy.mppt_pwr_off_mv = 11500;
  s.energy.mppt_pwr_on_mv = 12500;
  s.energy.relay_manual_timeout_ms = 86400000;

  s.system.telemetry_log_interval_ms = 300000;
  s.system.telemetry_log_enabled = true;
  s.system.event_log_enabled = true;
  s.system.log_level = 3;
  s.system.aprs_enabled = true;
  s.system.mesh_enabled = true;

  s.image.speed_kbps = 100;
  s.image.freq_mhz = 434.0f;
  s.image.power_dbm = 10;
  s.image.repeat = 0;
  s.ota.freq_mhz = 434.0f;  // fréquence par défaut du lora_tester, hors APRS (433.775) et WH65B (433.92)
  s.ota.fsk_kbps = 100;
  s.ota.lora_sf = 5;  // le plus rapide du SX1262 : SF5, 500 kHz, CR 4/5 (62,5 kbit/s brut, ~35 ms par trame de 255 o)
  s.ota.lora_bw_khz = 500.0f;
  s.ota.lora_cr = 5;

  static const uint8_t ETH_IP[4] = {192, 168, 1, 20};
  static const uint8_t ETH_MASK[4] = {255, 255, 255, 0};
  static const uint8_t ETH_GATEWAY[4] = {192, 168, 1, 1};
  s.eth.enabled = false;
  memcpy(s.eth.ip, ETH_IP, sizeof(s.eth.ip));
  memcpy(s.eth.mask, ETH_MASK, sizeof(s.eth.mask));
  memcpy(s.eth.gateway, ETH_GATEWAY, sizeof(s.eth.gateway));

  for (auto& relay : s.relay) {
    relay.min_voltage_mv = 11750;
    relay.restore_voltage_mv = 12000;
    relay.debounce_ms = 10000;
    relay.off_duration_ms = 0;
    relay.on_duration_ms = 0;
    relay.boot_on = true;
  }

  return s;
}
