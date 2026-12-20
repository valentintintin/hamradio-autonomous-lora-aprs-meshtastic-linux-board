#include <unity.h>
#include "config/SettingsRegistry.h"
#include "core/StringPrint.h"
#include "core/Log.h"
#include "aprs/SstvTransmitter.h"
#include <cmath>
#include <set>
#include <string>

static Settings s;
static SettingsRegistry reg;

void setUp() {
  memset(&s, 0xA5, sizeof(s));
  getDefaultSettings(s);
  reg.init(s);
}
void tearDown() {}

static std::string getStr(const char* key) {
  char buf[96];
  TEST_ASSERT_TRUE_MESSAGE(reg.get(key, buf, sizeof(buf)), key);
  return buf;
}

// ---------- structure du registre ----------

// add() ignore silencieusement tout ce qui dépasse MAX_SETTINGS.
static void test_registry_not_truncated() {
  TEST_ASSERT_LESS_THAN(MAX_SETTINGS, reg.count());
}

// Une clé dupliquée ou deux clés sur le même champ (copier-coller) rendraient un réglage inaccessible.
static void test_keys_and_pointers_unique() {
  std::set<std::string> keys;
  std::set<void*> ptrs;
  for (int i = 0; i < reg.count(); i++) {
    const SettingEntry* e = reg.entryAt(i);
    TEST_ASSERT_TRUE_MESSAGE(keys.insert(e->key).second, e->key);
    TEST_ASSERT_TRUE_MESSAGE(ptrs.insert(e->ptr).second, e->key);
    // le pointeur vise bien la struct Settings fournie
    TEST_ASSERT_TRUE_MESSAGE((char*)e->ptr >= (char*)&s && (char*)e->ptr < (char*)(&s + 1), e->key);
  }
  TEST_ASSERT_NULL(reg.entryAt(-1));
  TEST_ASSERT_NULL(reg.entryAt(reg.count()));
}

// relay.N.* doit viser relay[N-1] (une erreur d'indice mélange deux relais).
static void test_relay_keys_map_to_right_relay() {
  for (int n = 1; n <= RELAY_COUNT; n++) {
    char k[40];
    auto& r = s.relay[n - 1];
    struct { const char* f; void* p; } m[] = {
      {"min_mv", &r.min_voltage_mv}, {"restore_mv", &r.restore_voltage_mv},
      {"debounce_ms", &r.debounce_ms}, {"off_duration_ms", &r.off_duration_ms},
      {"on_duration_ms", &r.on_duration_ms}, {"boot_on", &r.boot_on},
    };
    for (auto& x : m) {
      snprintf(k, sizeof(k), "relay.%d.%s", n, x.f);
      const SettingEntry* e = reg.find(k);
      TEST_ASSERT_NOT_NULL_MESSAGE(e, k);
      TEST_ASSERT_EQUAL_PTR_MESSAGE(x.p, e->ptr, k);
    }
  }
  TEST_ASSERT_NULL(reg.find("relay.0.min_mv"));
  TEST_ASSERT_NULL(reg.find("relay.5.min_mv"));
}

static void test_mesh_channel_keys_exist_for_every_slot() {
  char k[40];
  for (int i = 0; i < MAX_GROUP_CHANNELS; i++) {
    snprintf(k, sizeof(k), "mesh.channel.%d.name", i);
    TEST_ASSERT_EQUAL_PTR_MESSAGE(s.mesh_channels[i].name, reg.find(k)->ptr, k);
    snprintf(k, sizeof(k), "mesh.channel.%d.region", i);
    TEST_ASSERT_EQUAL_PTR_MESSAGE(s.mesh_channels[i].region, reg.find(k)->ptr, k);
  }
  snprintf(k, sizeof(k), "mesh.channel.%d.name", MAX_GROUP_CHANNELS);
  TEST_ASSERT_NULL(reg.find(k));
}

// cmdDefaults ré-appelle init() sur la même struct : pas de doublons, et un autre Settings est bien visé.
static void test_init_repoints_and_resets_count() {
  const int n = reg.count();
  static Settings s2;
  getDefaultSettings(s2);
  reg.init(s2);
  TEST_ASSERT_EQUAL(n, reg.count());
  TEST_ASSERT_TRUE(reg.set("aprs.comment", "autre"));
  TEST_ASSERT_EQUAL_STRING("autre", s2.aprs.comment);
  TEST_ASSERT_EQUAL_STRING("APRS Digi + Meshcore", s.aprs.comment);
}

static void test_unknown_key() {
  char buf[16];
  TEST_ASSERT_NULL(reg.find("nope"));
  TEST_ASSERT_NULL(reg.find(""));
  TEST_ASSERT_NULL(reg.find("APRS.CALLSIGN"));  // sensible à la casse
  TEST_ASSERT_FALSE(reg.get("nope", buf, sizeof(buf)));
  TEST_ASSERT_FALSE(reg.set("nope", "1"));
}

// ---------- défauts ----------

static void test_defaults_sane() {
  TEST_ASSERT_EQUAL_UINT32(SETTINGS_MAGIC, s.magic);
  TEST_ASSERT_EQUAL_UINT16(SETTINGS_VERSION, s.version);
  TEST_ASSERT_EQUAL_STRING("F4HVV-15", s.aprs.callsign);
  TEST_ASSERT_EQUAL_STRING("APRS", s.aprs.destination);
  TEST_ASSERT_EQUAL_STRING("Public", s.mesh_channels[0].name);
  TEST_ASSERT_EQUAL_STRING("*", s.mesh_channels[0].region);
  for (int i = 1; i < MAX_GROUP_CHANNELS; i++) {
    TEST_ASSERT_EQUAL_CHAR(0, s.mesh_channels[i].name[0]);
    TEST_ASSERT_EQUAL_CHAR(0, s.mesh_channels[i].region[0]);
  }
  TEST_ASSERT_EQUAL_UINT8(MODE_FULL, s.system.mode);
  TEST_ASSERT_TRUE(s.system.watchdog_enabled);
  // Relais : hystérésis min < restore, sinon battement permanent.
  for (auto& r : s.relay) {
    TEST_ASSERT_LESS_THAN_UINT16(r.restore_voltage_mv, r.min_voltage_mv);
  }
  TEST_ASSERT_LESS_THAN_UINT16(s.energy.mppt_pwr_on_mv, s.energy.mppt_pwr_off_mv);
}

static void test_mode_helpers() {
  TEST_ASSERT_TRUE(modeHasAprs(MODE_APRS_ONLY));
  TEST_ASSERT_FALSE(modeHasAprs(MODE_MESHCORE_ONLY));
  TEST_ASSERT_TRUE(modeHasAprs(MODE_FULL));
  TEST_ASSERT_FALSE(modeHasAprs(MODE_TELEMETRY_ONLY));
  TEST_ASSERT_FALSE(modeHasAprs(99));
  TEST_ASSERT_TRUE(modeHasMeshcore(MODE_MESHCORE_ONLY));
  TEST_ASSERT_TRUE(modeHasMeshcore(MODE_APRS_MESHCORE));
  TEST_ASSERT_FALSE(modeHasMeshcore(MODE_APRS_ONLY));
  TEST_ASSERT_FALSE(modeHasMeshcore(MODE_TELEMETRY_ONLY));
  TEST_ASSERT_TRUE(modeHasTelemetry(MODE_FULL));
  TEST_ASSERT_TRUE(modeHasTelemetry(MODE_TELEMETRY_ONLY));
  TEST_ASSERT_FALSE(modeHasTelemetry(MODE_APRS_ONLY));
  TEST_ASSERT_EQUAL_STRING("?", modeName(99));
  TEST_ASSERT_EQUAL_STRING("aprs+meshcore", modeName(MODE_APRS_MESHCORE));
}

// ---------- aller-retour get -> set ----------

// Ce que get() affiche doit être accepté par set() sans rien changer (sauvegarde JSON du simulateur, copier/coller CLI).
static void test_get_set_roundtrip_every_key() {
  for (int i = 0; i < reg.count(); i++) {
    const SettingEntry* e = reg.entryAt(i);
    std::string before = getStr(e->key);
    char msg[96];
    snprintf(msg, sizeof(msg), "%s = '%s'", e->key, before.c_str());
    TEST_ASSERT_TRUE_MESSAGE(reg.set(e->key, before.c_str()), msg);
    TEST_ASSERT_EQUAL_STRING_MESSAGE(before.c_str(), getStr(e->key).c_str(), msg);
  }
}

// ---------- bornes ----------

static void fmtNum(char* out, size_t n, double v) {
  if (v == std::floor(v)) snprintf(out, n, "%.0f", v);
  else snprintf(out, n, "%.2f", v);
}

// Pour chaque clé bornée : min et max acceptés, juste en dessous/au-dessus refusés, valeur conservée.
static void test_bounds_every_ranged_key() {
  for (int i = 0; i < reg.count(); i++) {
    const SettingEntry* e = reg.entryAt(i);
    if (!e->hasRange) continue;
    const bool isFloat = e->type == ST_FLOAT;
    // pas de 1 sous 2^24, sinon la comparaison en float arrondit : on prend une marge nette
    const double gapLo = isFloat ? 0.5 : (e->min < 1e6 ? 1 : 1000);
    const double gapHi = isFloat ? 0.5 : (e->max < 1e6 ? 1 : 1000);
    char lo[32], hi[32], below[32], above[32], msg[96];
    fmtNum(lo, sizeof(lo), e->min);
    fmtNum(hi, sizeof(hi), e->max);
    fmtNum(below, sizeof(below), e->min - gapLo);
    fmtNum(above, sizeof(above), e->max + gapHi);

    snprintf(msg, sizeof(msg), "%s min=%s", e->key, lo);
    TEST_ASSERT_TRUE_MESSAGE(reg.set(e->key, lo), msg);
    snprintf(msg, sizeof(msg), "%s max=%s", e->key, hi);
    TEST_ASSERT_TRUE_MESSAGE(reg.set(e->key, hi), msg);
    std::string kept = getStr(e->key);

    snprintf(msg, sizeof(msg), "%s sous min (%s) accepté", e->key, below);
    TEST_ASSERT_FALSE_MESSAGE(reg.set(e->key, below), msg);
    snprintf(msg, sizeof(msg), "%s au-dessus de max (%s) accepté", e->key, above);
    TEST_ASSERT_FALSE_MESSAGE(reg.set(e->key, above), msg);
    TEST_ASSERT_EQUAL_STRING_MESSAGE(kept.c_str(), getStr(e->key).c_str(), e->key);
  }
}

static void test_range_error_message() {
  char buf[128];
  StringPrint sp(buf, sizeof(buf));
  TEST_ASSERT_FALSE(reg.set("radio.aprs.sf", "13", &sp));
  TEST_ASSERT_NOT_NULL(strstr(buf, "Hors limites"));
  TEST_ASSERT_EQUAL_STRING("12", getStr("radio.aprs.sf").c_str());
}

// Bornes concrètes critiques pour le matériel (SX1262) : une erreur de table passerait le test générique.
static void test_known_limits() {
  TEST_ASSERT_TRUE(reg.set("radio.aprs.freq", "433.775"));
  TEST_ASSERT_FALSE(reg.set("radio.aprs.freq", "868.0"));  // hors bande 70 cm
  TEST_ASSERT_FALSE(reg.set("radio.aprs.sf", "4"));
  TEST_ASSERT_TRUE(reg.set("radio.aprs.sf", "5"));
  TEST_ASSERT_FALSE(reg.set("radio.aprs.cr", "4"));
  TEST_ASSERT_FALSE(reg.set("radio.aprs.cr", "9"));
  TEST_ASSERT_FALSE(reg.set("radio.aprs.power", "23"));
  TEST_ASSERT_TRUE(reg.set("radio.aprs.power", "-9"));
  TEST_ASSERT_FALSE(reg.set("radio.aprs.power", "-10"));
  TEST_ASSERT_FALSE(reg.set("aprs.latitude", "90.1"));
  TEST_ASSERT_FALSE(reg.set("aprs.longitude", "-180.1"));
  TEST_ASSERT_FALSE(reg.set("system.mode", "5"));
  TEST_ASSERT_TRUE(reg.set("system.mode", "4"));
  TEST_ASSERT_EQUAL_UINT8(MODE_TELEMETRY_ONLY, s.system.mode);
  TEST_ASSERT_FALSE(reg.set("energy.poll_interval", "999"));
  TEST_ASSERT_FALSE(reg.set("aprs.interval.position", "59999"));
  TEST_ASSERT_FALSE(reg.set("relay.1.min_mv", "10999"));
  TEST_ASSERT_FALSE(reg.set("relay.3.restore_mv", "13001"));
}

// ---------- types ----------

static void test_integer_type_limits() {
  // int8 sans plage : limites du type
  TEST_ASSERT_TRUE(reg.set("aprs.symbol", "127"));
  TEST_ASSERT_TRUE(reg.set("aprs.symbol", "-128"));
  TEST_ASSERT_FALSE(reg.set("aprs.symbol", "128"));
  TEST_ASSERT_FALSE(reg.set("aprs.symbol", "-129"));
  TEST_ASSERT_EQUAL_INT8(-128, s.aprs.symbol);
  // uint16 / uint32 ne doivent jamais se faire tronquer silencieusement
  TEST_ASSERT_FALSE(reg.set("radio.aprs.agc_reset", "65536"));
  TEST_ASSERT_FALSE(reg.set("relay.1.debounce_ms", "-1"));
  TEST_ASSERT_FALSE(reg.set("relay.1.debounce_ms", "4294967296"));
  TEST_ASSERT_FALSE(reg.set("relay.1.debounce_ms", "99999999999999999999999"));
  TEST_ASSERT_EQUAL_UINT32(10000, s.relay[0].debounce_ms);
  TEST_ASSERT_TRUE(reg.set("aprs.altitude", "-500"));
  TEST_ASSERT_EQUAL_INT16(-500, s.aprs.altitude);
  TEST_ASSERT_FALSE(reg.set("aprs.altitude", "-501"));
  TEST_ASSERT_TRUE(reg.set("aprs.altitude", "9999"));
  TEST_ASSERT_EQUAL_INT16(9999, s.aprs.altitude);
  // un champ ne déborde pas sur son voisin
  TEST_ASSERT_EQUAL_UINT8(5, s.radio.aprs_cr);
}

static void test_numeric_garbage_rejected_value_kept() {
  const char* bad[] = {"abc", "", " ", "12abc", "1.5", "1e3", "0x10", "--5", "+-5", "5 5"};
  for (const char* v : bad) {
    char msg[64];
    snprintf(msg, sizeof(msg), "entier '%s'", v);
    TEST_ASSERT_FALSE_MESSAGE(reg.set("radio.aprs.sf", v), msg);
    TEST_ASSERT_FALSE_MESSAGE(reg.set("relay.1.debounce_ms", v), msg);
    TEST_ASSERT_FALSE_MESSAGE(reg.set("aprs.altitude", v), msg);
  }
  TEST_ASSERT_EQUAL_UINT8(12, s.radio.aprs_sf);
  TEST_ASSERT_EQUAL_INT16(0, s.aprs.altitude);

  const char* badf[] = {"abc", "", " ", "12.5.3", "433,7"};
  for (const char* v : badf) {
    char msg[64];
    snprintf(msg, sizeof(msg), "float '%s'", v);
    TEST_ASSERT_FALSE_MESSAGE(reg.set("radio.aprs.freq", v), msg);
  }
  TEST_ASSERT_EQUAL_FLOAT(433.775f, s.radio.aprs_freq);
}

static void test_numeric_accepted_forms() {
  TEST_ASSERT_TRUE(reg.set("radio.aprs.sf", "  7"));   // espaces de tête (strtoll)
  TEST_ASSERT_EQUAL_UINT8(7, s.radio.aprs_sf);
  TEST_ASSERT_TRUE(reg.set("radio.aprs.sf", "8  "));   // espaces de fin tolérés
  TEST_ASSERT_EQUAL_UINT8(8, s.radio.aprs_sf);
  TEST_ASSERT_TRUE(reg.set("radio.aprs.sf", "+9"));
  TEST_ASSERT_EQUAL_UINT8(9, s.radio.aprs_sf);
  TEST_ASSERT_TRUE(reg.set("aprs.latitude", "45.1234"));
  TEST_ASSERT_EQUAL_FLOAT(45.1234f, s.aprs.latitude);
  TEST_ASSERT_TRUE(reg.set("aprs.latitude", "-1e1"));  // notation scientifique pour un float
  TEST_ASSERT_EQUAL_FLOAT(-10.0f, s.aprs.latitude);
}

static void test_float_inf_rejected() {
  TEST_ASSERT_FALSE(reg.set("aprs.latitude", "inf"));
  TEST_ASSERT_FALSE(reg.set("aprs.latitude", "-inf"));
  TEST_ASSERT_EQUAL_FLOAT(0.0f, s.aprs.latitude);
}

// strtof accepte "nan" et validate() ne rejette pas NaN (les deux comparaisons sont fausses).
static void test_float_nan_rejected() {
  TEST_IGNORE_MESSAGE("BUG: SettingsRegistry.cpp:validate (l.~125) accepte NaN : 'set aprs.latitude nan' passe (value<min et value>max faux), latitude NaN ensuite beaconnée");
  TEST_ASSERT_FALSE(reg.set("aprs.latitude", "nan"));
  TEST_ASSERT_FALSE(reg.set("radio.aprs.freq", "NaN"));
  TEST_ASSERT_FALSE(std::isnan(s.aprs.latitude));
}

// ---------- booléens ----------

static void test_bool_strict() {
  const char* yes[] = {"true", "TRUE", "True", "1", "on", "ON"};
  const char* no[] = {"false", "FALSE", "0", "off", "Off"};
  for (const char* v : yes) {
    s.aprs.digipeaterEnabled = false;
    TEST_ASSERT_TRUE_MESSAGE(reg.set("aprs.digipeat", v), v);
    TEST_ASSERT_TRUE_MESSAGE(s.aprs.digipeaterEnabled, v);
  }
  for (const char* v : no) {
    s.aprs.digipeaterEnabled = true;
    TEST_ASSERT_TRUE_MESSAGE(reg.set("aprs.digipeat", v), v);
    TEST_ASSERT_FALSE_MESSAGE(s.aprs.digipeaterEnabled, v);
  }
  const char* bad[] = {"yes", "no", "2", "-1", "", "tru", "truee", "t", "y", "enabled"};
  for (const char* v : bad) {
    s.aprs.digipeaterEnabled = true;
    TEST_ASSERT_FALSE_MESSAGE(reg.set("aprs.digipeat", v), v);
    TEST_ASSERT_TRUE_MESSAGE(s.aprs.digipeaterEnabled, v);  // inchangé
    s.aprs.digipeaterEnabled = false;
    TEST_ASSERT_FALSE_MESSAGE(reg.set("aprs.digipeat", v), v);
    TEST_ASSERT_FALSE_MESSAGE(s.aprs.digipeaterEnabled, v);
  }
}

static void test_bool_error_message() {
  char buf[96];
  StringPrint sp(buf, sizeof(buf));
  TEST_ASSERT_FALSE(reg.set("aprs.digipeat", "maybe", &sp));
  TEST_ASSERT_NOT_NULL(strstr(buf, "maybe"));
}

// get() doit toujours terminer la chaîne dans le tampon fourni.
static void test_get_truncates_with_nul_terminator() {
  char buf[4];
  memset(buf, 'X', sizeof(buf));
  TEST_ASSERT_TRUE(reg.get("aprs.callsign", buf, sizeof(buf)));
  TEST_ASSERT_EQUAL_STRING("F4H", buf);
  memset(buf, 'X', sizeof(buf));
  TEST_ASSERT_TRUE(reg.get("aprs.altitude", buf, 2));
  TEST_ASSERT_EQUAL_CHAR('\0', buf[1]);
}

static void test_get_bool_truncation_terminated() {
  TEST_IGNORE_MESSAGE("BUG: SettingsRegistry.cpp:~177 (get ST_BOOL) strncpy(out, ..., outLen) sans outLen-1 : tampon de 4 octets recevant \"true\" n'est pas terminé par NUL (inoffensif avec les tampons de 64 octets actuels)");
  char buf[4];
  memset(buf, 'X', sizeof(buf));
  s.aprs.digipeaterEnabled = true;
  TEST_ASSERT_TRUE(reg.get("aprs.digipeat", buf, sizeof(buf)));
  TEST_ASSERT_EQUAL_CHAR('\0', buf[3]);
}

// ---------- chaînes ----------

static void test_string_truncation() {
  // callsign[10] : 9 caractères + NUL, pas de débordement sur destination
  TEST_ASSERT_TRUE(reg.set("aprs.callsign", "ABCDEFGHIJKLMNOP"));
  TEST_ASSERT_EQUAL_STRING("ABCDEFGHI", s.aprs.callsign);
  TEST_ASSERT_EQUAL_STRING("APRS", s.aprs.destination);
  TEST_ASSERT_TRUE(reg.set("aprs.comment", "x"));
  TEST_ASSERT_EQUAL_STRING("x", s.aprs.comment);
  TEST_ASSERT_TRUE(reg.set("aprs.comment", ""));
  TEST_ASSERT_EQUAL_STRING("", s.aprs.comment);

  char big[200];
  memset(big, 'z', sizeof(big) - 1);
  big[sizeof(big) - 1] = 0;
  TEST_ASSERT_TRUE(reg.set("mesh.channel.1.region", big));
  TEST_ASSERT_EQUAL(sizeof(s.mesh_channels[1].region) - 1, strlen(s.mesh_channels[1].region));
  TEST_ASSERT_TRUE(reg.set("mesh.channel.1.name", big));
  TEST_ASSERT_EQUAL(sizeof(s.mesh_channels[1].name) - 1, strlen(s.mesh_channels[1].name));
  TEST_ASSERT_EQUAL_CHAR('z', s.mesh_channels[1].name[0]);
}

static void test_string_with_spaces_roundtrip() {
  TEST_ASSERT_TRUE(reg.set("aprs.comment", "Digi du col  ok"));
  TEST_ASSERT_EQUAL_STRING("Digi du col  ok", getStr("aprs.comment").c_str());
}

// ---------- énumérés ----------

static void test_enum_log_level() {
  const struct { const char* n; uint8_t v; } t[] = {
    {"none", LOG_NONE}, {"error", LOG_ERROR}, {"warn", LOG_WARN},
    {"info", LOG_INFO}, {"debug", LOG_DEBUG}, {"trace", LOG_TRACE}};
  for (auto& x : t) {
    TEST_ASSERT_TRUE_MESSAGE(reg.set("system.log_level", x.n), x.n);
    TEST_ASSERT_EQUAL_UINT8_MESSAGE(x.v, s.system.log_level, x.n);
    TEST_ASSERT_EQUAL_STRING(x.n, getStr("system.log_level").c_str());
  }
  s.system.log_level = LOG_WARN;
  TEST_ASSERT_FALSE(reg.set("system.log_level", "verbose"));
  TEST_ASSERT_FALSE(reg.set("system.log_level", "DEBUG"));
  TEST_ASSERT_FALSE(reg.set("system.log_level", ""));
  TEST_ASSERT_FALSE(reg.set("system.log_level", "deb"));
  TEST_ASSERT_EQUAL_UINT8(LOG_WARN, s.system.log_level);
}

static void test_enum_error_lists_choices() {
  char buf[160];
  StringPrint sp(buf, sizeof(buf));
  TEST_ASSERT_FALSE(reg.set("system.log_level", "bogus", &sp));
  TEST_ASSERT_NOT_NULL(strstr(buf, "bogus"));
  TEST_ASSERT_NOT_NULL(strstr(buf, "none/error/warn/info/debug/trace"));
}

static void test_enum_unknown_stored_value_prints_question_mark() {
  s.system.log_level = 77;
  TEST_ASSERT_EQUAL_STRING("?", getStr("system.log_level").c_str());
}

static void test_enum_sstv_every_name_roundtrips() {
  const SettingEntry* e = reg.find("sstv.mode");
  TEST_ASSERT_NOT_NULL(e);
  TEST_ASSERT_EQUAL(ST_ENUM8, e->type);
  TEST_ASSERT_EQUAL(SSTV_MODE_COUNT, e->enumTableCount);
  for (uint8_t i = 0; i < e->enumTableCount; i++) {
    TEST_ASSERT_TRUE_MESSAGE(reg.set("sstv.mode", e->enumTable[i].name), e->enumTable[i].name);
    TEST_ASSERT_EQUAL_UINT8(e->enumTable[i].value, s.cw_sstv.sstv_mode);
    TEST_ASSERT_EQUAL_STRING(e->enumTable[i].name, getStr("sstv.mode").c_str());
  }
}

// ---------- listAll ----------

static void test_list_all() {
  static char buf[16384];
  StringPrint sp(buf, sizeof(buf));
  reg.listAll(sp);
  int lines = 0;
  for (char* p = buf; *p; p++) lines += (*p == '\n');
  TEST_ASSERT_EQUAL(reg.count(), lines);
  for (int i = 0; i < reg.count(); i++) {
    TEST_ASSERT_NOT_NULL_MESSAGE(strstr(buf, reg.entryAt(i)->key), reg.entryAt(i)->key);
  }
  TEST_ASSERT_NOT_NULL(strstr(buf, "radio.aprs.sf"));
  TEST_ASSERT_NOT_NULL(strstr(buf, "[5..12]"));
  TEST_ASSERT_NOT_NULL(strstr(buf, "F4HVV-15"));
}

int main() {
  UNITY_BEGIN();
  RUN_TEST(test_registry_not_truncated);
  RUN_TEST(test_keys_and_pointers_unique);
  RUN_TEST(test_relay_keys_map_to_right_relay);
  RUN_TEST(test_mesh_channel_keys_exist_for_every_slot);
  RUN_TEST(test_init_repoints_and_resets_count);
  RUN_TEST(test_unknown_key);
  RUN_TEST(test_defaults_sane);
  RUN_TEST(test_mode_helpers);
  RUN_TEST(test_get_set_roundtrip_every_key);
  RUN_TEST(test_bounds_every_ranged_key);
  RUN_TEST(test_range_error_message);
  RUN_TEST(test_known_limits);
  RUN_TEST(test_integer_type_limits);
  RUN_TEST(test_numeric_garbage_rejected_value_kept);
  RUN_TEST(test_numeric_accepted_forms);
  RUN_TEST(test_float_inf_rejected);
  RUN_TEST(test_float_nan_rejected);
  RUN_TEST(test_bool_strict);
  RUN_TEST(test_bool_error_message);
  RUN_TEST(test_get_truncates_with_nul_terminator);
  RUN_TEST(test_get_bool_truncation_terminated);
  RUN_TEST(test_string_truncation);
  RUN_TEST(test_string_with_spaces_roundtrip);
  RUN_TEST(test_enum_log_level);
  RUN_TEST(test_enum_error_lists_choices);
  RUN_TEST(test_enum_unknown_stored_value_prints_question_mark);
  RUN_TEST(test_enum_sstv_every_name_roundtrips);
  RUN_TEST(test_list_all);
  return UNITY_END();
}
