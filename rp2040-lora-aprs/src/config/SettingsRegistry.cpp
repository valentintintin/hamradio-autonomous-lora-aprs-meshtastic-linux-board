#include "config/SettingsRegistry.h"
#include "core/Log.h"
#include <string.h>
#include <errno.h>
#include <stdio.h>
#include <stdlib.h>
#include <cmath>

static const EnumNameEntry LOG_LEVEL_NAMES[] = {
  { "none",  LOG_NONE },
  { "error", LOG_ERROR },
  { "warn",  LOG_WARN },
  { "info",  LOG_INFO },
  { "debug", LOG_DEBUG },
  { "trace", LOG_TRACE },
};

void SettingsRegistry::init(Settings& s) {
  _count = 0;
  _base = &s;

  add("aprs.callsign",       ST_STRING, s.aprs.callsign,       sizeof(s.aprs.callsign));
  add("aprs.destination",    ST_STRING, s.aprs.destination,     sizeof(s.aprs.destination));
  add("aprs.path",           ST_STRING, s.aprs.path,            sizeof(s.aprs.path));
  add("aprs.pathTelemetry",  ST_STRING, s.aprs.pathTelemetry,   sizeof(s.aprs.pathTelemetry));
  add("aprs.symbol",         ST_INT8,   &s.aprs.symbol);
  add("aprs.symbolTable",    ST_INT8,   &s.aprs.symbolTable);
  add("aprs.latitude",       ST_FLOAT,  &s.aprs.latitude,       -90.0f, 90.0f);
  add("aprs.longitude",      ST_FLOAT,  &s.aprs.longitude,      -180.0f, 180.0f);
  add("aprs.altitude",       ST_INT16,  &s.aprs.altitude,       -500.0f, 9999.0f);
  add("aprs.digipeat",       ST_BOOL,   &s.aprs.digipeaterEnabled);
  add("aprs.interval.position",  ST_UINT32, &s.aprs.intervalPosition_ms,  60000.0f, 604800000.0f);
  add("aprs.interval.telemetry", ST_UINT32, &s.aprs.intervalTelemetry_ms, 60000.0f, 604800000.0f);
  add("aprs.interval.weather",   ST_UINT32, &s.aprs.intervalWeather_ms,   60000.0f, 604800000.0f);
  add("aprs.interval.status",    ST_UINT32, &s.aprs.intervalStatus_ms,    60000.0f, 604800000.0f);
  add("aprs.comment",        ST_STRING, s.aprs.comment,         sizeof(s.aprs.comment));

  add("radio.aprs.freq",     ST_FLOAT,  &s.radio.aprs_freq,     430.0f, 440.0f);
  add("radio.aprs.bw",       ST_FLOAT,  &s.radio.aprs_bw,       7.8f, 500.0f);
  add("radio.aprs.sf",       ST_UINT8,  &s.radio.aprs_sf,       5.0f, 12.0f);
  add("radio.aprs.cr",       ST_UINT8,  &s.radio.aprs_cr,       5.0f, 8.0f);
  add("radio.aprs.power",    ST_INT8,   &s.radio.aprs_tx_power, -9.0f, 22.0f);
  add("radio.aprs.cad",      ST_BOOL,   &s.radio.aprs_cad_enabled);
  add("radio.aprs.int_thresh", ST_UINT8, &s.radio.aprs_interference_threshold, 0.0f, 60.0f);
  add("radio.aprs.agc_reset",  ST_UINT16, &s.radio.aprs_agc_reset_interval_s,  0.0f, 1020.0f);

  add("weather.wh65b.enabled",  ST_BOOL,   &s.weather.wh65b_enabled);
  add("weather.wh65b.interval", ST_UINT32, &s.weather.wh65b_interval_ms,  60000.0f, 3600000.0f);
  add("weather.wh65b.timeout",  ST_UINT32, &s.weather.wh65b_rx_timeout_ms, 5000.0f, 120000.0f);
  add("weather.wh65b.freq",     ST_FLOAT,  &s.weather.wh65b_freq_mhz,    430.0f, 440.0f);
  add("weather.resend.enabled", ST_BOOL,   &s.weather.resend_enabled);
  add("weather.resend_power_dbm", ST_INT8, &s.weather.resend_power_dbm, -9.0f, 22.0f);
  add("weather.resend_delay_ms",  ST_UINT32, &s.weather.resend_delay_ms, 0.0f, 60000.0f);

  // static obligatoire : add() garde le pointeur de la clé tel quel (pas de copie), une variable
  // locale ici laisserait un pointeur pendouillant après le retour de la boucle.
  static char channel_keys[MAX_GROUP_CHANNELS][2][24];
  for (int i = 0; i < MAX_GROUP_CHANNELS; i++) {
    snprintf(channel_keys[i][0], sizeof(channel_keys[i][0]), "mesh.channel.%d.name", i);
    snprintf(channel_keys[i][1], sizeof(channel_keys[i][1]), "mesh.channel.%d.region", i);
    add(channel_keys[i][0], ST_STRING, s.mesh_channels[i].name,   sizeof(s.mesh_channels[i].name));
    add(channel_keys[i][1], ST_STRING, s.mesh_channels[i].region, sizeof(s.mesh_channels[i].region));
  }

  add("energy.poll_interval",     ST_UINT32, &s.energy.poll_interval_ms,     1000.0f, 600000.0f);
  add("energy.mppt_pwr_off_mv", ST_UINT16, &s.energy.mppt_pwr_off_mv, 11000.0f, 13000.0f);
  add("energy.mppt_pwr_on_mv",  ST_UINT16, &s.energy.mppt_pwr_on_mv,  12000.0f, 13000.0f);
  add("energy.relay_manual_timeout_ms", ST_UINT32, &s.energy.relay_manual_timeout_ms, 0.0f, 604800000.0f);

  add("system.telemetry_log_interval",   ST_UINT32, &s.system.telemetry_log_interval_ms, 10000.0f, 86400000.0f);
  add("system.telemetry_log.enabled", ST_BOOL, &s.system.telemetry_log_enabled);
  add("system.event_log.enabled",     ST_BOOL, &s.system.event_log_enabled);
  add("system.log_level",      &s.system.log_level, LOG_LEVEL_NAMES, sizeof(LOG_LEVEL_NAMES) / sizeof(LOG_LEVEL_NAMES[0]));
  add("aprs.enabled",          ST_BOOL,   &s.system.aprs_enabled);
  add("mesh.enabled",          ST_BOOL,   &s.system.mesh_enabled);

  add("img.speed",   ST_UINT16, &s.image.speed_kbps, 12.0f, 300.0f);
  add("img.freq",    ST_FLOAT,  &s.image.freq_mhz,   430.0f, 440.0f);
  add("img.power",   ST_INT8,   &s.image.power_dbm,  -9.0f, 22.0f);
  add("img.repeat",  ST_UINT8,  &s.image.repeat,     0.0f, 5.0f);
  add("ota.freq",      ST_FLOAT,  &s.ota.freq_mhz,    430.0f, 440.0f);
  add("ota.fsk.speed", ST_UINT16, &s.ota.fsk_kbps,    12.0f, 300.0f);
  add("ota.lora.sf",   ST_UINT8,  &s.ota.lora_sf,     5.0f, 12.0f);
  add("ota.lora.bw",   ST_FLOAT,  &s.ota.lora_bw_khz, 7.8f, 500.0f);
  add("ota.lora.cr",   ST_UINT8,  &s.ota.lora_cr,     5.0f, 8.0f);

  add("eth.enabled", ST_BOOL, &s.eth.enabled);
  add("eth.ip",      ST_IP4,  s.eth.ip);
  add("eth.mask",    ST_IP4,  s.eth.mask);
  add("eth.gw",      ST_IP4,  s.eth.gateway);

  add("relay.1.min_mv",      ST_UINT16, &s.relay[0].min_voltage_mv,     11000.0f, 13000.0f);
  add("relay.1.restore_mv",  ST_UINT16, &s.relay[0].restore_voltage_mv, 11000.0f, 13000.0f);
  add("relay.1.debounce_ms", ST_UINT32, &s.relay[0].debounce_ms,        0.0f, 600000.0f);
  add("relay.1.off_duration_ms",  ST_UINT32, &s.relay[0].off_duration_ms,     0.0f, 604800000.0f);
  add("relay.1.on_duration_ms", ST_UINT32, &s.relay[0].on_duration_ms, 0.0f, 604800000.0f);
  add("relay.1.boot_on",   ST_BOOL,   &s.relay[0].boot_on);
  add("relay.2.min_mv",      ST_UINT16, &s.relay[1].min_voltage_mv,     11000.0f, 13000.0f);
  add("relay.2.restore_mv",  ST_UINT16, &s.relay[1].restore_voltage_mv, 11000, 13000.0f);
  add("relay.2.debounce_ms", ST_UINT32, &s.relay[1].debounce_ms,        0.0f, 600000.0f);
  add("relay.2.off_duration_ms",  ST_UINT32, &s.relay[1].off_duration_ms,     0.0f, 604800000.0f);
  add("relay.2.on_duration_ms", ST_UINT32, &s.relay[1].on_duration_ms, 0.0f, 604800000.0f);
  add("relay.2.boot_on",   ST_BOOL,   &s.relay[1].boot_on);
  add("relay.3.min_mv",      ST_UINT16, &s.relay[2].min_voltage_mv,     11000.0f, 13000.0f);
  add("relay.3.restore_mv",  ST_UINT16, &s.relay[2].restore_voltage_mv, 11000.0f, 13000.0f);
  add("relay.3.debounce_ms", ST_UINT32, &s.relay[2].debounce_ms,        0.0f, 600000.0f);
  add("relay.3.off_duration_ms",  ST_UINT32, &s.relay[2].off_duration_ms,     0.0f, 604800000.0f);
  add("relay.3.on_duration_ms", ST_UINT32, &s.relay[2].on_duration_ms, 0.0f, 604800000.0f);
  add("relay.3.boot_on",   ST_BOOL,   &s.relay[2].boot_on);
  add("relay.4.min_mv",      ST_UINT16, &s.relay[3].min_voltage_mv,     11000.0f, 13000.0f);
  add("relay.4.restore_mv",  ST_UINT16, &s.relay[3].restore_voltage_mv, 11000.0f, 13000.0f);
  add("relay.4.debounce_ms", ST_UINT32, &s.relay[3].debounce_ms,        0.0f, 600000.0f);
  add("relay.4.off_duration_ms",  ST_UINT32, &s.relay[3].off_duration_ms,     0.0f, 604800000.0f);
  add("relay.4.on_duration_ms", ST_UINT32, &s.relay[3].on_duration_ms, 0.0f, 604800000.0f);
  add("relay.4.boot_on",   ST_BOOL,   &s.relay[3].boot_on);
}

void SettingsRegistry::add(const char* key, SettingType type, void* ptr, uint8_t maxLen) {
  if (_count >= MAX_SETTINGS) {
    return;
  }
  _entries[_count++] = { key, type, ptr, maxLen, 0, 0, false, nullptr, 0 };
}

void SettingsRegistry::add(const char* key, SettingType type, void* ptr, float min, float max) {
  if (_count >= MAX_SETTINGS) {
    return;
  }
  _entries[_count++] = { key, type, ptr, 0, min, max, true, nullptr, 0 };
}

void SettingsRegistry::add(const char* key, void* ptr, const EnumNameEntry* table, uint8_t tableCount) {
  if (_count >= MAX_SETTINGS) {
    return;
  }
  _entries[_count++] = { key, ST_ENUM8, ptr, 0, 0, 0, false, table, tableCount };
}

bool SettingsRegistry::validate(const SettingEntry* e, float value, Print* out) const {
  if (!e->hasRange) {
    return true;
  }
  // 0 = ne pas toucher au réglage usine MPPT (cf. Settings.h)
  if (value == 0 && strncmp(e->key, "energy.mppt_pwr_", 16) == 0) {
    return true;
  }
  // !(>=min && <=max) plutôt que (<min || >max) : rejette aussi NaN
  if (!(value >= e->min && value <= e->max)) {
    if (out) {
      out->printf("Hors limites: %.4g [%.4g,%.4g]\n", value, e->min, e->max);
    }
    return false;
  }
  return true;
}

const SettingEntry* SettingsRegistry::find(const char* key) const {
  for (int i = 0; i < _count; i++) {
    if (strcmp(_entries[i].key, key) == 0) {
      return &_entries[i];
    }
  }
  return nullptr;
}

bool SettingsRegistry::get(const char* key, char* out, size_t outLen) const {
  const SettingEntry* e = find(key);
  if (!e) {
    return false;
  }

  switch (e->type) {
    case ST_STRING:
      strncpy(out, (const char*)e->ptr, outLen - 1);
      out[outLen - 1] = '\0';
      break;
    case ST_FLOAT:
      snprintf(out, outLen, "%.4f", *(float*)e->ptr);
      break;
    case ST_INT8:
      snprintf(out, outLen, "%d", (int)*(int8_t*)e->ptr);
      break;
    case ST_INT16:
      snprintf(out, outLen, "%d", (int)*(int16_t*)e->ptr);
      break;
    case ST_UINT8:
      snprintf(out, outLen, "%u", (unsigned)*(uint8_t*)e->ptr);
      break;
    case ST_UINT16:
      snprintf(out, outLen, "%u", (unsigned)*(uint16_t*)e->ptr);
      break;
    case ST_UINT32:
      snprintf(out, outLen, "%lu", *(uint32_t*)e->ptr);
      break;
    case ST_BOOL:
      strncpy(out, *(bool*)e->ptr ? "true" : "false", outLen - 1);
      out[outLen - 1] = '\0';
      break;
    case ST_IP4: {
      const uint8_t* ip = (const uint8_t*)e->ptr;
      snprintf(out, outLen, "%u.%u.%u.%u", ip[0], ip[1], ip[2], ip[3]);
      break;
    }
    case ST_ENUM8: {
      uint8_t v = *(uint8_t*)e->ptr;
      const char* name = "?";
      for (uint8_t i = 0; i < e->enumTableCount; i++) {
        if (e->enumTable[i].value == v) {
          name = e->enumTable[i].name;
          break;
        }
      }
      strncpy(out, name, outLen - 1);
      out[outLen - 1] = '\0';
      break;
    }
  }
  return true;
}

// strtol/strtof plutôt que atoi/atof : ces derniers renvoient 0 sans erreur sur une
// entrée non numérique ("abc" écrasait silencieusement le réglage par 0).
static bool endsClean(const char* end) {
  while (*end == ' ') {
    end++;
  }
  return *end == '\0';
}

static bool parseInt(const char* s, long long lo, long long hi, long long& out, Print* p) {
  char* end;
  errno = 0;
  out = strtoll(s, &end, 10);
  if (end == s || !endsClean(end) || errno == ERANGE) {
    if (p) {
      p->printf("Entier invalide '%s'\n", s);
    }
    return false;
  }
  if (out < lo || out > hi) {
    if (p) {
      p->printf("Hors limites: %lld [%lld,%lld]\n", out, lo, hi);
    }
    return false;
  }
  return true;
}

static bool parseFloat(const char* s, float& out, Print* p) {
  char* end;
  out = strtof(s, &end);
  if (end == s || !endsClean(end) || !std::isfinite(out)) {
    if (p) {
      p->printf("Nombre invalide '%s'\n", s);
    }
    return false;
  }
  return true;
}

static bool parseIp4(const char* s, uint8_t ip[4], Print* p) {
  unsigned v[4];
  int end = 0;
  if (sscanf(s, "%3u.%3u.%3u.%3u%n", &v[0], &v[1], &v[2], &v[3], &end) != 4 || !endsClean(s + end) ||
      v[0] > 255 || v[1] > 255 || v[2] > 255 || v[3] > 255) {
    if (p) {
      p->printf("Adresse invalide '%s' (a.b.c.d)\n", s);
    }
    return false;
  }
  for (uint8_t i = 0; i < 4; i++) {
    ip[i] = (uint8_t)v[i];
  }
  return true;
}

// Mot exact, insensible à la casse, espaces de fin tolérés comme pour les entiers.
static bool isWord(const char* v, const char* w) {
  const size_t n = strlen(w);
  return strncasecmp(v, w, n) == 0 && endsClean(v + n);
}

bool SettingsRegistry::set(const char* key, const char* value) {
  return set(key, value, nullptr);
}

bool SettingsRegistry::set(const char* key, const char* value, Print* out) {
  const SettingEntry* e = find(key);
  if (!e) {
    return false;
  }

  switch (e->type) {
    case ST_STRING:
      strncpy((char*)e->ptr, value, e->maxLen - 1);
      ((char*)e->ptr)[e->maxLen - 1] = '\0';
      break;
    case ST_FLOAT: {
      float fv;
      if (!parseFloat(value, fv, out) || !validate(e, fv, out)) {
        return false;
      }
      *(float*)e->ptr = fv;
      break;
    }
    case ST_INT8: {
      long long iv;
      if (!parseInt(value, -128, 127, iv, out) || !validate(e, (float)iv, out)) {
        return false;
      }
      *(int8_t*)e->ptr = (int8_t)iv;
      break;
    }
    case ST_INT16: {
      long long iv;
      if (!parseInt(value, -32768, 32767, iv, out) || !validate(e, (float)iv, out)) {
        return false;
      }
      *(int16_t*)e->ptr = (int16_t)iv;
      break;
    }
    case ST_UINT8: {
      long long iv;
      if (!parseInt(value, 0, 255, iv, out) || !validate(e, (float)iv, out)) {
        return false;
      }
      *(uint8_t*)e->ptr = (uint8_t)iv;
      break;
    }
    case ST_UINT16: {
      long long iv;
      if (!parseInt(value, 0, 65535, iv, out) || !validate(e, (float)iv, out)) {
        return false;
      }
      *(uint16_t*)e->ptr = (uint16_t)iv;
      break;
    }
    case ST_UINT32: {
      long long uv;
      if (!parseInt(value, 0, 4294967295LL, uv, out) || !validate(e, (float)uv, out)) {
        return false;
      }
      *(uint32_t*)e->ptr = (uint32_t)uv;
      break;
    }
    case ST_BOOL: {
      // une valeur non reconnue ne doit pas passer silencieusement à false
      bool bv;
      if (isWord(value, "true") || isWord(value, "1") || isWord(value, "on")) {
        bv = true;
      } else if (isWord(value, "false") || isWord(value, "0") || isWord(value, "off")) {
        bv = false;
      } else {
        if (out) {
          out->printf("Booléen invalide '%s' (true/false)\n", value);
        }
        return false;
      }
      *(bool*)e->ptr = bv;
      break;
    }
    case ST_IP4:
      return parseIp4(value, (uint8_t*)e->ptr, out);
    case ST_ENUM8: {
      for (uint8_t i = 0; i < e->enumTableCount; i++) {
        if (strcmp(e->enumTable[i].name, value) == 0) {
          *(uint8_t*)e->ptr = e->enumTable[i].value;
          return true;
        }
      }
      if (out) {
        out->printf("Invalide '%s', choix: ", value);
        for (uint8_t i = 0; i < e->enumTableCount; i++) {
          out->printf("%s%s", i == 0 ? "" : "/", e->enumTable[i].name);
        }
        out->printf("\n");
      }
      return false;
    }
  }
  return true;
}

void SettingsRegistry::listAll(Print& out) const {
  char buf[64];
  for (int i = 0; i < _count; i++) {
    get(_entries[i].key, buf, sizeof(buf));
    if (_entries[i].hasRange) {
      out.printf("  %-30s = %-16s [%.4g..%.4g]\n",
        _entries[i].key, buf, _entries[i].min, _entries[i].max);
    } else {
      out.printf("  %-30s = %s\n", _entries[i].key, buf);
    }
  }
}

static size_t valueSize(const SettingEntry* e) {
  switch (e->type) {
    case ST_STRING: return e->maxLen;
    case ST_FLOAT:
    case ST_IP4:
    case ST_UINT32: return 4;
    case ST_INT16:
    case ST_UINT16: return 2;
    default: return 1;
  }
}

bool SettingsRegistry::isDefault(const SettingEntry* e, const Settings& defaults) const {
  const uint8_t* d = (const uint8_t*)&defaults + ((const uint8_t*)e->ptr - (const uint8_t*)_base);
  if (e->type == ST_STRING) return strncmp((const char*)e->ptr, (const char*)d, e->maxLen) == 0;
  return memcmp(e->ptr, d, valueSize(e)) == 0;
}

bool SettingsRegistry::writeText(Print& out) const {
  if (!_base) return false;
  static Settings defaults;  // statique (trop gros pour la pile) : non réentrant, comme SettingsCodec
  getDefaultSettings(defaults);
  bool ok = true;
  char value[96], line[160];
  for (int i = 0; i < _count && ok; i++) {
    const SettingEntry* e = &_entries[i];
    if (isDefault(e, defaults)) continue;
    if (e->type == ST_FLOAT) {
      snprintf(value, sizeof(value), "%.9g", *(const float*)e->ptr);  // relecture exacte (get n'affiche que 4 décimales)
    } else {
      get(e->key, value, sizeof(value));
    }
    const int n = snprintf(line, sizeof(line), "%s %s\n", e->key, value);
    ok = n > 0 && n < (int)sizeof(line) && out.write((const uint8_t*)line, n) == (size_t)n;
  }
  return ok;
}

bool SettingsRegistry::applyLine(char* line) {
  const size_t n = strcspn(line, "\r\n");
  line[n] = '\0';
  char* sp = strchr(line, ' ');
  if (!sp) return false;
  *sp = '\0';
  return set(line, sp + 1);  // la valeur est le reste de la ligne : espaces des chaînes conservés
}
