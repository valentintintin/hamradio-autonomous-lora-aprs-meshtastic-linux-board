#include <unity.h>
#include "radio/aprs/AprsDispatcher.h"
#include "cli/CommandHandler.h"
#include "cli/CliCommand.h"
#include "radio/aprs/AprsEngine.h"
#include "mesh/MeshcoreRepeater.h"
#include "config/SettingsManager.h"
#include "config/SettingsRegistry.h"
#include "core/StringPrint.h"
#include "core/Log.h"
#include "hal/eeprom/TelemetryHistory.h"
#include "hal/eeprom/EventLogHistory.h"
#include "hal/relay/RelayHal.h"
#include "hal/i2c/I2CBus.h"
#include "hal/chargers/MpptChargerHal.h"
#include "SimWorld.h"
#include <cstdlib>
#include <string>
#include <sys/stat.h>

// Globaux définis dans src/main.cpp
extern Settings settings;
extern AprsDispatcher aprs_dispatcher;
extern AprsEngine aprs_engine;
extern MeshcoreRepeater the_mesh;
extern TelemetryData telemetry;
extern SettingsRegistry settings_registry;
extern SettingsManager settings_manager;
extern TelemetryHistory telemetry_history;
extern EventLogHistory event_log_history;
extern M24M01Hal eeprom;
extern RelayHal relay_hal;
extern Tca9555Hal relay_expander;
extern I2CBus i2c_bus;
extern I2CBus i2c_bus1;
extern MpptChargerHal mppt;

static char kDir[] = "/tmp/cli_commands_XXXXXX";  // dossier de données simulé, créé dans main()
static CommandHandler cli;

struct Capture : Print {
  std::string data;
  size_t write(uint8_t c) override { data.push_back((char)c); return 1; }
  bool has(const char* s) const { return data.find(s) != std::string::npos; }
};

static bool exists(const char* rel) { struct stat st; return stat((std::string(kDir) + rel).c_str(), &st) == 0; }

void setUp() {
  std::string cmd = std::string("rm -rf ") + kDir;
  TEST_ASSERT_EQUAL(0, system(cmd.c_str()));
  setenv("SIM_DATA_DIR", kDir, 1);
  getDefaultSettings(settings);
  settings_registry.init(settings);
  g_log_level = LOG_INFO;
  auto& w = SimWorld::instance();
  w.tca9555_present = true;
  w.mppt_present = true;
  i2c_bus.begin();  // crée le mutex du bus
  i2c_bus1.begin();  // bus du TCA9555 (relais)
  eeprom.begin();   // recrée les dossiers EEPROM du simulateur effacés ci-dessus
}
void tearDown() {}

// Exécute et renvoie la réponse ; `ret` reçoit la valeur de retour.
static std::string run(const char* in, bool local = true, bool* ret = nullptr) {
  Capture c;
  bool r = cli.execute(in, c, local);
  if (ret) *ret = r;
  return c.data;
}
static bool handled(const char* in, bool local = true) {
  bool r;
  run(in, local, &r);
  return r;
}

static void initHistories() {
  TEST_ASSERT_TRUE(eeprom.begin());
  TEST_ASSERT_TRUE(telemetry_history.begin());
  TEST_ASSERT_TRUE(event_log_history.begin());
  telemetry_history.clear();
  event_log_history.clear();
  telemetry_history.setEnabled(true);
  event_log_history.setEnabled(true);
}

static void addTelemetry(float mv) {
  TelemetryData t{};
  t.battery_mppt = {mv, -100.0f};
  t.solar_mppt = {18000.0f, 300.0f};
  t.weather_inside.base = {20.0f, 40.0f};
  t.weather_outside.base = {5.0f, 70.0f};
  t.weather_outside.is_valid = true;
  TEST_ASSERT_TRUE(telemetry_history.record(t));
}

// ---------- dispatch général ----------

static void test_unknown_commands_not_handled() {
  TEST_ASSERT_FALSE(handled(""));
  TEST_ASSERT_FALSE(handled("   "));
  TEST_ASSERT_FALSE(handled("foo"));
  TEST_ASSERT_FALSE(handled("GET aprs.callsign"));  // sensible à la casse
  TEST_ASSERT_FALSE(handled("get"));                // sans espace ni clé
  TEST_ASSERT_FALSE(handled("set"));
  TEST_ASSERT_FALSE(handled("liste"));
  TEST_ASSERT_FALSE(handled("list now"));
  TEST_ASSERT_FALSE(handled("save now"));
  TEST_ASSERT_FALSE(handled("reboot now"));
  TEST_ASSERT_FALSE(handled("relay"));
  TEST_ASSERT_FALSE(handled("clockdate"));
  // pas d'effet de bord sur un mauvais appel
  TEST_ASSERT_EQUAL_STRING("F4HVV-15", settings.aprs.callsign);
}

static void test_leading_spaces_are_ignored() {
  TEST_ASSERT_TRUE(handled("   get aprs.callsign"));
  TEST_ASSERT_EQUAL_STRING("aprs.callsign = F4HVV-15\n", run("   get aprs.callsign").c_str());
}

// Une commande "history" collée à d'autres lettres ne doit pas être prise pour "history".
static void test_prefix_commands_do_not_match_longer_words() {
  TEST_ASSERT_FALSE(handled("historyfoo"));
  TEST_ASSERT_FALSE(handled("eventlogxyz"));
}

// Largeur refusée par la puce : la radio resterait sourde. Refusée avant d'être écrite, rien n'est demandé à la tâche aprs.
static void test_set_lora_bandwidth_only_supported_values() {
  settings.radio.aprs_bw = 125.0f;
  aprs_dispatcher.takeReconfigRequest();
  TEST_ASSERT_NOT_NULL(strstr(run("set radio.aprs.bw 100").c_str(), "Largeur LoRa invalide"));
  TEST_ASSERT_NOT_NULL(strstr(run("set ota.lora.bw 100").c_str(), "Largeur LoRa invalide"));
  TEST_ASSERT_EQUAL_FLOAT(125.0f, settings.radio.aprs_bw);
  TEST_ASSERT_FALSE(aprs_dispatcher.takeReconfigRequest());

  settings.system.aprs_enabled = true;
  run("set radio.aprs.bw 62.5");
  TEST_ASSERT_EQUAL_FLOAT(62.5f, settings.radio.aprs_bw);
  TEST_ASSERT_TRUE(aprs_dispatcher.takeReconfigRequest());
  settings.radio.aprs_bw = 125.0f;
}

static void test_input_longer_than_buffer_is_truncated_safely() {
  std::string long_cmd = "set aprs.comment ";
  long_cmd.append(500, 'A');
  bool ret;
  std::string out = run(long_cmd.c_str(), true, &ret);
  TEST_ASSERT_TRUE(ret);
  TEST_ASSERT_EQUAL(31, strlen(settings.aprs.comment));  // 32 octets - NUL, pas de débordement
  TEST_ASSERT_EQUAL_STRING("APRS", settings.aprs.destination);
}

static void test_char_buffer_overload_and_truncation() {
  char buf[200];
  TEST_ASSERT_TRUE(cli.execute("get aprs.callsign", buf, sizeof(buf)));
  TEST_ASSERT_EQUAL_STRING("aprs.callsign = F4HVV-15\n", buf);

  char small[12];
  memset(small, 'X', sizeof(small));
  TEST_ASSERT_TRUE(cli.execute("list", small, sizeof(small), true));
  TEST_ASSERT_EQUAL(11, strlen(small));  // tronqué, terminé, sans débordement
  char tight[16];
  memset(tight, 0x7E, sizeof(tight));
  TEST_ASSERT_TRUE(cli.execute("get aprs.callsign", tight, 8));
  TEST_ASSERT_EQUAL_STRING("aprs.ca", tight);
  TEST_ASSERT_EQUAL_HEX8(0x7E, tight[8]);
}

// ---------- get ----------

static void test_get() {
  TEST_ASSERT_EQUAL_STRING("radio.aprs.sf = 12\n", run("get radio.aprs.sf").c_str());
  TEST_ASSERT_EQUAL_STRING("aprs.enabled = true\n", run("get aprs.enabled").c_str());
  TEST_ASSERT_EQUAL_STRING("system.log_level = info\n", run("get system.log_level").c_str());
  TEST_ASSERT_EQUAL_STRING("radio.aprs.freq = 433.7750\n", run("get radio.aprs.freq").c_str());
  TEST_ASSERT_EQUAL_STRING("Inconnue: nope\n", run("get nope").c_str());
  TEST_ASSERT_TRUE(handled("get nope"));  // commande reconnue même si la clé est inconnue
  TEST_ASSERT_EQUAL_STRING("Inconnue: \n", run("get ").c_str());
}

// ---------- set ----------

static void test_set_valid_replies_and_changes() {
  TEST_ASSERT_EQUAL_STRING("radio.aprs.sf=9 (non sauvé)\n", run("set radio.aprs.sf 9", true).c_str());
  TEST_ASSERT_EQUAL_UINT8(9, settings.radio.aprs_sf);
  TEST_ASSERT_EQUAL_STRING("aprs.digipeat=false (non sauvé)\n", run("set aprs.digipeat off").c_str());
  TEST_ASSERT_FALSE(settings.aprs.digipeaterEnabled);
}

static void test_set_spacing_and_values_with_spaces() {
  TEST_ASSERT_TRUE(handled("set    aprs.comment    Col du Test  v2"));
  TEST_ASSERT_EQUAL_STRING("Col du Test  v2", settings.aprs.comment);  // espaces internes conservés
  run("set aprs.callsign F1ABC-7");
  TEST_ASSERT_EQUAL_STRING("F1ABC-7", settings.aprs.callsign);
}

static void test_set_missing_value_usage() {
  TEST_ASSERT_EQUAL_STRING("Usage: set <key> <value>\n", run("set radio.aprs.sf").c_str());
  TEST_ASSERT_TRUE(handled("set radio.aprs.sf"));
  TEST_ASSERT_EQUAL_UINT8(12, settings.radio.aprs_sf);
  TEST_ASSERT_EQUAL_STRING("Usage: set <key> <value>\n", run("set ").c_str());
}

static void test_set_unknown_key() {
  std::string out = run("set nope 5");
  TEST_ASSERT_EQUAL_STRING("Inconnue: nope\n", out.c_str());
}

static void test_set_invalid_value_reports_reason_and_keeps_value() {
  std::string out = run("set radio.aprs.sf 99");
  TEST_ASSERT_TRUE(out.find("Hors limites") != std::string::npos);
  TEST_ASSERT_TRUE(out.find("Inconnue") == std::string::npos);
  TEST_ASSERT_TRUE(out.find("non sauvé") == std::string::npos);
  TEST_ASSERT_EQUAL_UINT8(12, settings.radio.aprs_sf);

  out = run("set radio.aprs.sf abc");
  TEST_ASSERT_TRUE(out.find("Entier invalide") != std::string::npos);
  out = run("set aprs.digipeat maybe");
  TEST_ASSERT_TRUE(out.find("Booléen invalide") != std::string::npos);
  TEST_ASSERT_TRUE(settings.aprs.digipeaterEnabled);
  out = run("set system.log_level loud");
  TEST_ASSERT_TRUE(out.find("choix") != std::string::npos);
  TEST_ASSERT_EQUAL(LOG_INFO, g_log_level);
}

static void test_set_log_level_applies_immediately() {
  std::string out = run("set system.log_level debug");
  TEST_ASSERT_TRUE(out.find("Log: debug") != std::string::npos);
  TEST_ASSERT_EQUAL(LOG_DEBUG, g_log_level);
  TEST_ASSERT_EQUAL_UINT8(LOG_DEBUG, settings.system.log_level);
  run("set system.log_level none");
  TEST_ASSERT_EQUAL(LOG_NONE, g_log_level);
}

static void test_set_radio_enable_requires_reboot_message() {
  std::string out = run("set aprs.enabled false");
  TEST_ASSERT_TRUE(out.find("Reboot requis") != std::string::npos);
  TEST_ASSERT_FALSE(settings.system.aprs_enabled);
  out = run("set mesh.enabled maybe");
  TEST_ASSERT_TRUE(out.find("Reboot requis") == std::string::npos);
  TEST_ASSERT_TRUE(settings.system.mesh_enabled);
}

static void test_set_history_enable_flags_propagate() {
  initHistories();
  run("set system.telemetry_log.enabled false");
  TEST_ASSERT_FALSE(telemetry_history.isEnabled());
  TEST_ASSERT_TRUE(event_log_history.isEnabled());
  run("set system.event_log.enabled off");
  TEST_ASSERT_FALSE(event_log_history.isEnabled());
  run("set system.telemetry_log.enabled true");
  run("set system.event_log.enabled 1");
  TEST_ASSERT_TRUE(telemetry_history.isEnabled());
  TEST_ASSERT_TRUE(event_log_history.isEnabled());
  // valeur invalide : l'état de l'historique ne bouge pas
  run("set system.telemetry_log.enabled nope");
  TEST_ASSERT_TRUE(telemetry_history.isEnabled());
}

// Seul test qui initialise `mppt` (global, sans reset possible) : avant begin(), l'écriture échoue.
static void test_set_mppt_thresholds() {
  std::string out = run("set energy.mppt_pwr_on_mv 12600");
  TEST_ASSERT_EQUAL_UINT16(12600, settings.energy.mppt_pwr_on_mv);  // gardé en config même si la puce est absente
  TEST_ASSERT_TRUE(out.find("MPPT: non détecté/échec") != std::string::npos);

  // valeur refusée : on ne touche pas à la puce, donc pas de message MPPT
  out = run("set energy.mppt_pwr_on_mv 99999");
  TEST_ASSERT_TRUE(out.find("MPPT:") == std::string::npos);
  TEST_ASSERT_TRUE(out.find("Hors limites") != std::string::npos);
  TEST_ASSERT_EQUAL_UINT16(12600, settings.energy.mppt_pwr_on_mv);

  // 0 = réglage usine conservé : accepté, la puce n'est pas sollicitée
  out = run("set energy.mppt_pwr_on_mv 0");
  TEST_ASSERT_EQUAL_UINT16(0, settings.energy.mppt_pwr_on_mv);
  TEST_ASSERT_TRUE(out.find("MPPT:") == std::string::npos);
  out = run("set energy.mppt_pwr_on_mv 5000");
  TEST_ASSERT_TRUE(out.find("Hors limites") != std::string::npos);
  run("set energy.mppt_pwr_on_mv 12600");

  i2c_bus.begin();

  i2c_bus1.begin();  // bus du TCA9555 (relais)
  TEST_ASSERT_TRUE(mppt.begin());
  out = run("set energy.mppt_pwr_off_mv 11800");
  TEST_ASSERT_EQUAL_UINT16(11800, settings.energy.mppt_pwr_off_mv);
  TEST_ASSERT_TRUE(out.find("MPPT:") == std::string::npos);
  uint16_t mv = 0;
  TEST_ASSERT_TRUE(mppt.getPowerOffThreshold(mv));
  TEST_ASSERT_EQUAL_UINT16(11800, mv);  // la valeur est bien poussée à la puce

  // écriture acquittée mais pas appliquée : erreur, et le réglage reprend la valeur du chargeur
  run("set energy.mppt_pwr_on_mv 12600");
  SimWorld::instance().mppt_ignore_config = true;
  out = run("set energy.mppt_pwr_off_mv 12000");
  TEST_ASSERT_TRUE(out.find("MPPT: erreur, le chargeur garde 11800 mV") != std::string::npos);
  TEST_ASSERT_EQUAL_UINT16(11800, settings.energy.mppt_pwr_off_mv);
  out = run("set energy.mppt_pwr_on_mv 12900");
  TEST_ASSERT_TRUE(out.find("MPPT: erreur, le chargeur garde 12600 mV") != std::string::npos);
  TEST_ASSERT_EQUAL_UINT16(12600, settings.energy.mppt_pwr_on_mv);
  SimWorld::instance().mppt_ignore_config = false;
}

// Radios désactivées : aucun rechargement radio ne doit être tenté.
static void test_set_radio_and_mesh_keys_with_radios_disabled() {
  run("set aprs.enabled false");
  run("set mesh.enabled false");
  std::string out = run("set radio.aprs.sf 8");
  TEST_ASSERT_EQUAL_STRING("radio.aprs.sf=8 (non sauvé)\n", out.c_str());
  out = run("set mesh.channel.1.name Secours");
  TEST_ASSERT_EQUAL_STRING("mesh.channel.1.name=Secours (non sauvé)\n", out.c_str());
  TEST_ASSERT_EQUAL_STRING("Secours", settings.mesh_channels[1].name);
}

static void test_set_radio_key_with_aprs_enabled_reconfigures() {
  std::string out = run("set radio.aprs.freq 433.9");
  TEST_ASSERT_TRUE(out.find("radio.aprs.freq=433.9000 (non sauvé)") != std::string::npos);
  TEST_ASSERT_EQUAL_FLOAT(433.9f, settings.radio.aprs_freq);
  TEST_ASSERT_TRUE(out.find("échec") == std::string::npos);
  TEST_ASSERT_TRUE(out.find("occupée") == std::string::npos);
}

// ---------- list / save / defaults ----------

static void test_list_local_vs_remote() {
  std::string local = run("list", true);
  std::string remote = run("list", false);
  TEST_ASSERT_TRUE(local.find("--- Configuration ---") != std::string::npos);
  TEST_ASSERT_TRUE(remote.find("--- Configuration ---") == std::string::npos);
  TEST_ASSERT_TRUE(local.find("aprs.callsign") != std::string::npos);
  TEST_ASSERT_TRUE(local.find("relay.4.boot_on") != std::string::npos);
  TEST_ASSERT_TRUE(local.size() > remote.size());
}

static void test_save_persists_and_reports() {
  run("set radio.aprs.sf 7");
  TEST_ASSERT_EQUAL_STRING("Sauvegardé\n", run("save").c_str());
  TEST_ASSERT_TRUE(exists("/littlefs/settings.txt"));
  Settings loaded{};
  SettingsManager m(&eeprom);
  m.load(loaded);
  TEST_ASSERT_EQUAL_UINT8(7, loaded.radio.aprs_sf);
}

static void test_save_reports_error_when_storage_fails() {
  // dossier de données remplacé par un fichier : LittleFS ne peut plus rien écrire
  std::string cmd = std::string("rm -rf ") + kDir + " && touch " + kDir;
  TEST_ASSERT_EQUAL(0, system(cmd.c_str()));
  TEST_ASSERT_EQUAL_STRING("Erreur save\n", run("save").c_str());
  cmd = std::string("rm -f ") + kDir;
  TEST_ASSERT_EQUAL(0, system(cmd.c_str()));
}

static void test_defaults_resets_and_repoints_registry() {
  run("set radio.aprs.sf 7");
  run("set aprs.callsign F1ABC");
  TEST_ASSERT_EQUAL_STRING("Défauts chargés (non sauvé)\n", run("defaults").c_str());
  TEST_ASSERT_EQUAL_UINT8(12, settings.radio.aprs_sf);
  TEST_ASSERT_EQUAL_STRING("F4HVV-15", settings.aprs.callsign);
  // le registre vise toujours la struct globale
  run("set radio.aprs.sf 6");
  TEST_ASSERT_EQUAL_UINT8(6, settings.radio.aprs_sf);
  // et "defaults" ne sauvegarde pas
  TEST_ASSERT_FALSE(exists("/littlefs/settings.txt"));
}

// ---------- infos ----------

static void test_info_commands() {
  std::string o = run("uptime");
  TEST_ASSERT_EQUAL_INT(0, strncmp(o.c_str(), "Uptime: ", 8));
  TEST_ASSERT_TRUE(o.find(" s\n") != std::string::npos);
  TEST_ASSERT_EQUAL_INT(0, strncmp(run("freemem").c_str(), "Heap: ", 6));
  std::string v = run("version");
  TEST_ASSERT_TRUE(v.find(" | ") != std::string::npos);
  TEST_ASSERT_TRUE(v.find("\nUp ") != std::string::npos);
  TEST_ASSERT_TRUE(v.find("Heap ") != std::string::npos);
}

static void test_json_telemetry() {
  telemetry = TelemetryData{};
  telemetry.battery_mppt = {13200.0f, -150.0f};
  telemetry.weather_inside.pressure_hpa = NAN;  // mesure absente : null, pas "nan"
  std::string o = run("json");
  TEST_ASSERT_EQUAL('{', o[0]);
  TEST_ASSERT_EQUAL_STRING("}\n", o.c_str() + o.size() - 2);
  TEST_ASSERT_TRUE(o.find("\"battery_mppt\":{\"mv\":13200.00,\"ma\":-150.00}") != std::string::npos);
  TEST_ASSERT_TRUE(o.find("\"pressure_hpa\":null") != std::string::npos);
  TEST_ASSERT_TRUE(o.find("\"outside\":null") != std::string::npos);
  TEST_ASSERT_TRUE(o.find("nan") == std::string::npos);
  TEST_ASSERT_TRUE(o.find("\"relays\":[") != std::string::npos);
  telemetry.weather_outside.is_valid = true;
  TEST_ASSERT_TRUE(run("json").find("\"outside\":{\"temp_c\"") != std::string::npos);
  TEST_ASSERT_EQUAL_STRING("Série uniquement\n", run("json", false).c_str());
}

static void test_json_system_state() {
  telemetry = TelemetryData{};
  initHistories();
  event_log_history.log(EVENT_RELAY_MANUAL_SET, 1, 1);
  addTelemetry(13000.0f);
  g_log_level = LOG_NONE;  // les lignes filtrées sont comptées quand même
  const uint32_t before = g_log_count[LOG_ERROR];
  LOG_E("TEST", "compteur");
  std::string o = run("json");
  char expect[40];
  snprintf(expect, sizeof(expect), "\"logs\":{\"error\":%lu,", (unsigned long)(before + 1));
  TEST_ASSERT_TRUE(o.find(expect) != std::string::npos);
  TEST_ASSERT_TRUE(o.find("\"events\":{\"count\":1,") != std::string::npos);
  TEST_ASSERT_TRUE(o.find("\"history\":{\"count\":1,") != std::string::npos);
  TEST_ASSERT_TRUE(o.find("\"aprs\":{\"tx\":") != std::string::npos);
  TEST_ASSERT_TRUE(o.find("\"mesh\":{\"tx_flood\":") != std::string::npos);
  TEST_ASSERT_TRUE(o.find("\"wdt_reboots\":") != std::string::npos);
  // stations entendues : une avec position, une sans
  std::string f1 = std::string("<\xFF\x01") + "F4AAA>APRS:!4903.50N/07201.75W-test";
  std::string f2 = std::string("<\xFF\x01") + "F4BBB>APRS,WIDE1-1*:>ok";
  aprs_engine.onAprsPacketReceived((const uint8_t*)f1.data(), (uint8_t)f1.size(), -80.f, 7.f);
  aprs_engine.onAprsPacketReceived((const uint8_t*)f2.data(), (uint8_t)f2.size(), -80.f, 7.f);
  o = run("json");
  TEST_ASSERT_TRUE(o.find("{\"call\":\"F4AAA\",\"age_s\":0,\"direct_age_s\":0,\"hours\":[1,0,0,0,0,0,0,0],\"lat\":49.0583,\"lon\":-72.0292}") != std::string::npos);
  TEST_ASSERT_TRUE(o.find("{\"call\":\"F4BBB\",\"age_s\":0,\"direct_age_s\":null,\"hours\":[1,0,0,0,0,0,0,0],\"lat\":null,\"lon\":null}") != std::string::npos);
  // planchers de bruit : 433 lu en direct, 868 via l'instantané de la tâche mesh (change seulement à publishStats)
  aprs_radio_driver.setNoiseFloor(-101);
  mesh_radio_driver.setNoiseFloor(-107);
  the_mesh.publishStats();
  mesh_radio_driver.setNoiseFloor(-90);
  o = run("json");
  TEST_ASSERT_TRUE(o.find("\"aprs\":{") != std::string::npos && o.find("\"noise_floor\":-101") != std::string::npos);
  TEST_ASSERT_TRUE(o.find("\"noise_floor\":-107") != std::string::npos);
  TEST_ASSERT_TRUE(o.find("\"noise_floor\":-90") == std::string::npos);
  the_mesh.publishStats();
  TEST_ASSERT_TRUE(run("json").find("\"noise_floor\":-90") != std::string::npos);
  // voisins MeshCore : un avec position, un sans, nom hostile
  const uint8_t k1[4] = {0xA1, 0xB2, 0xC3, 0xD4};
  const uint8_t k2[4] = {0x01, 0x02, 0x03, 0x04};
  the_mesh.rememberNeighbour(k1, "Mont-Blanc", true, 45832100, 6864900, -5.25f);
  the_mesh.rememberNeighbour(k2, "a\"b\\c\xC3\xA9", false, 0, 0, 7.0f);
  o = run("json");
  TEST_ASSERT_TRUE(o.find("{\"id\":\"a1b2c3d4\",\"name\":\"Mont-Blanc\",\"snr\":-5.25,\"age_s\":0,\"lat\":45.8321,\"lon\":6.8649}") != std::string::npos);
  TEST_ASSERT_TRUE(o.find("{\"id\":\"01020304\",\"name\":\"a?b?c??\",\"snr\":7.00,\"age_s\":0,\"lat\":null,\"lon\":null}") != std::string::npos);
  // une nouvelle écoute met à jour la case, sans doublon
  the_mesh.rememberNeighbour(k1, "Mont-Blanc", true, 45832100, 6864900, 3.0f);
  o = run("json");
  TEST_ASSERT_TRUE(o.find("\"snr\":3.00") != std::string::npos);
  TEST_ASSERT_TRUE(o.find("\"snr\":-5.25") == std::string::npos);
  // radio désactivée : null
  settings.system.aprs_enabled = false;
  settings.system.mesh_enabled = false;
  o = run("json");
  TEST_ASSERT_TRUE(o.find("\"aprs\":null") != std::string::npos);
  TEST_ASSERT_TRUE(o.find("\"mesh\":null") != std::string::npos);
}

static void test_help_only_local() {
  TEST_ASSERT_TRUE(run("help", true).find("Commandes:") != std::string::npos);
  bool ret;
  std::string remote = run("help", false, &ret);
  TEST_ASSERT_TRUE(ret);
  TEST_ASSERT_EQUAL_STRING("", remote.c_str());  // économie d'airtime
  // chaque commande gérée figure dans l'aide
  std::string h = run("help", true);
  const char* cmds[] = {"get", "set", "clockdate", "list", "save", "version", "uptime", "freemem", "json",
                        "beacon", "wx", "send aprs", "history", "eventlog", "relay", "img", "defaults", "reboot", "dfu"};
  for (const char* c : cmds) {
    TEST_ASSERT_TRUE_MESSAGE(h.find(c) != std::string::npos, c);
  }
}

// ---------- clockdate ----------

static void test_clockdate_sets_rtc() {
  std::string o = run("clockdate 20/12/26 13:45:10");
  TEST_ASSERT_EQUAL_STRING("RTC: 20/12/2026 13:45:10 UTC\n", o.c_str());
  // 2026-12-20 13:45:10 UTC
  const uint32_t expected = 1797774310;
  uint32_t now = rtc_clock.getCurrentTime();
  TEST_ASSERT_TRUE_MESSAGE(now >= expected && now < expected + 5, "RTC non réglée à la date demandée");
  // année sur 4 chiffres acceptée
  o = run("clockdate 01/02/2027 00:00:00");
  TEST_ASSERT_EQUAL_STRING("RTC: 01/02/2027 00:00:00 UTC\n", o.c_str());
}

static void test_clockdate_missing_fields_usage() {
  const char* bad[] = {"clockdate 20/12/26", "clockdate abc", "clockdate 20/12/26 13:45", "clockdate 20-12-26 13:45:10", "clockdate  "};
  rtc_clock.setCurrentTime(1700000000);
  for (const char* b : bad) {
    std::string o = run(b);
    TEST_ASSERT_EQUAL_STRING_MESSAGE("Usage: clockdate JJ/MM/AA HH:MM:SS\n", o.c_str(), b);
  }
  TEST_ASSERT_TRUE(rtc_clock.getCurrentTime() < 1700000100);  // horloge intacte
}

// Un mois 13 ou une heure 25 ne doit pas fausser l'horloge : toutes les dates des logs et paquets en dépendent.
static void test_clockdate_rejects_out_of_range() {
  rtc_clock.setCurrentTime(1700000000);
  std::string o = run("clockdate 45/13/26 25:61:61");
  TEST_ASSERT_TRUE(o.find("Usage") != std::string::npos);
  TEST_ASSERT_TRUE(rtc_clock.getCurrentTime() < 1700000100);
  // 29/02 : bissextile seulement en 2028, pas en 2027
  TEST_ASSERT_TRUE(run("clockdate 29/02/27 10:00:00").find("Usage") != std::string::npos);
  TEST_ASSERT_TRUE(run("clockdate 31/04/27 10:00:00").find("Usage") != std::string::npos);
  TEST_ASSERT_TRUE(run("clockdate 29/02/28 10:00:00").find("RTC:") != std::string::npos);
}

// ---------- history / eventlog ----------

static void test_history_local() {
  initHistories();
  addTelemetry(12100);
  addTelemetry(12200);
  addTelemetry(12300);

  std::string last = run("history");  // sans argument : le dernier, avec en-tête
  TEST_ASSERT_TRUE(last.find("date,bat_mV") != std::string::npos);
  TEST_ASSERT_TRUE(last.find(",12300,") != std::string::npos);
  TEST_ASSERT_TRUE(last.find(",12200,") == std::string::npos);

  std::string two = run("history 2");
  TEST_ASSERT_TRUE(two.find(",12200,") != std::string::npos);
  TEST_ASSERT_TRUE(two.find(",12300,") != std::string::npos);
  TEST_ASSERT_TRUE(two.find(",12100,") == std::string::npos);

  std::string many = run("history 50");  // plus que disponible : tout
  TEST_ASSERT_TRUE(many.find(",12100,") != std::string::npos);
  TEST_ASSERT_TRUE(many.find("3/") != std::string::npos);

  // argument non numérique : retombe sur le dernier
  std::string junk = run("history abc");
  TEST_ASSERT_TRUE(junk.find(",12300,") != std::string::npos);
  TEST_ASSERT_TRUE(junk.find(",12200,") == std::string::npos);
}

static void test_history_remote_restrictions() {
  initHistories();
  addTelemetry(12100);
  addTelemetry(12200);
  std::string r = run("history", false);
  TEST_ASSERT_TRUE(r.find(",12200,") != std::string::npos);
  TEST_ASSERT_TRUE(r.find("date,bat_mV") == std::string::npos);  // pas d'en-tête sur la radio
  TEST_ASSERT_TRUE(r.find("---") == std::string::npos);
  TEST_ASSERT_EQUAL_STRING("Distant: dernier seul\n", run("history 5", false).c_str());
  TEST_ASSERT_EQUAL_STRING("Distant: dernier seul\n", run("history 0", false).c_str());
  TEST_ASSERT_EQUAL_STRING("Série uniquement\n", run("history dump", false).c_str());
  TEST_ASSERT_EQUAL_STRING("Série uniquement\n", run("history dump 3", false).c_str());
  // la réponse radio tient dans son tampon
  char buf[CLI_RADIO_REPLY_MAX_LEN];
  TEST_ASSERT_TRUE(cli.execute("history", buf, sizeof(buf), false));
  TEST_ASSERT_TRUE(strlen(buf) > 20);
}

static void test_history_dump_binary_local() {
  initHistories();
  addTelemetry(12100);
  addTelemetry(12200);
  addTelemetry(12300);
  Capture c;
  TEST_ASSERT_TRUE(cli.execute("history dump", c, true));
  TEST_ASSERT_EQUAL(sizeof(EepromDumpHeader) + 3 * sizeof(TelemetryRecord), c.data.size());
  EepromDumpHeader h;
  memcpy(&h, c.data.data(), sizeof(h));
  TEST_ASSERT_EQUAL_UINT32(TELEMETRY_HISTORY_MAGIC, h.magic);
  TEST_ASSERT_EQUAL_UINT16(3, h.count);

  Capture two;
  cli.execute("history dump 2", two, true);
  memcpy(&h, two.data.data(), sizeof(h));
  TEST_ASSERT_EQUAL_UINT16(2, h.count);
  TelemetryRecord first;
  memcpy(&first, two.data.data() + sizeof(h), sizeof(first));
  TEST_ASSERT_EQUAL_INT16(12200, first.battery.voltage_mv);

  Capture junk;  // "dump x" : argument non numérique = tout
  cli.execute("history dump x", junk, true);
  memcpy(&h, junk.data.data(), sizeof(h));
  TEST_ASSERT_EQUAL_UINT16(3, h.count);
}

static void test_history_clear() {
  initHistories();
  addTelemetry(12100);
  TEST_ASSERT_EQUAL_STRING("Historique effacé\n", run("history clear", true).c_str());
  TEST_ASSERT_EQUAL_UINT16(0, telemetry_history.getCount());
  addTelemetry(12500);
  TEST_ASSERT_EQUAL_STRING("Historique effacé\n", run("history clear", false).c_str());  // autorisé à distance
  TEST_ASSERT_EQUAL_UINT16(0, telemetry_history.getCount());
}

// Écriture EEPROM impossible : la réponse le dit et rien n'est perdu.
static void test_history_clear_failure() {
  initHistories();
  addTelemetry(12100);
  event_log_history.log(EVENT_RADIO_REINIT, 2);
  TEST_ASSERT_EQUAL(0, system((std::string("rm -rf ") + kDir + "/eeprom").c_str()));
  TEST_ASSERT_EQUAL_STRING("Historique : échec de l'effacement\n", run("history clear").c_str());
  TEST_ASSERT_EQUAL_UINT16(1, telemetry_history.getCount());
  TEST_ASSERT_EQUAL_STRING("Eventlog : échec de l'effacement\n", run("eventlog clear").c_str());
  TEST_ASSERT_EQUAL_UINT16(1, event_log_history.getCount());
}

static void test_eventlog_commands() {
  initHistories();
  event_log_history.log(EVENT_RADIO_REINIT, 2);
  event_log_history.log(EVENT_WATCHDOG_REBOOT, 1);
  event_log_history.log(EVENT_I2C_DEAD_REBOOT, 600);

  std::string last = run("eventlog");
  TEST_ASSERT_TRUE(last.find("I2C_DEAD_REBOOT,600") != std::string::npos);
  TEST_ASSERT_TRUE(last.find("WDT_REBOOT") == std::string::npos);
  TEST_ASSERT_TRUE(last.find("date,code") != std::string::npos);

  std::string all = run("eventlog 10");
  TEST_ASSERT_TRUE(all.find("RADIO_REINIT") != std::string::npos);
  TEST_ASSERT_TRUE(all.find("WDT_REBOOT") != std::string::npos);

  std::string remote = run("eventlog", false);
  TEST_ASSERT_TRUE(remote.find("I2C_DEAD_REBOOT") != std::string::npos);
  TEST_ASSERT_TRUE(remote.find("date,code") == std::string::npos);
  TEST_ASSERT_EQUAL_STRING("Distant: dernier seul\n", run("eventlog 2", false).c_str());
  TEST_ASSERT_EQUAL_STRING("Série uniquement\n", run("eventlog dump", false).c_str());

  Capture bin;
  cli.execute("eventlog dump 2", bin, true);
  EepromDumpHeader h;
  memcpy(&h, bin.data.data(), sizeof(h));
  TEST_ASSERT_EQUAL_UINT32(EVENT_LOG_MAGIC, h.magic);
  TEST_ASSERT_EQUAL_UINT16(2, h.count);
  TEST_ASSERT_EQUAL(sizeof(h) + 2 * sizeof(EventLogRecord), bin.data.size());

  TEST_ASSERT_EQUAL_STRING("Eventlog effacé\n", run("eventlog clear").c_str());
  TEST_ASSERT_EQUAL_UINT16(0, event_log_history.getCount());
}

// ---------- relay ----------

static void initRelays() {
  i2c_bus.begin();
  i2c_bus1.begin();  // bus du TCA9555 (relais)
  SimWorld::instance().tca9555_present = true;
  TEST_ASSERT_TRUE(relay_hal.begin());
}

static void test_relay_usage_errors() {
  initHistories();
  initRelays();
  const char* bad[] = {"relay 0 on", "relay 5 on", "relay -1 on", "relay x on", "relay 1", "relay 1 maybe", "relay 1 ON", "relay  "};
  const uint16_t before = event_log_history.getCount();
  for (const char* b : bad) {
    bool ret;
    std::string o = run(b, true, &ret);
    TEST_ASSERT_TRUE_MESSAGE(ret, b);
    TEST_ASSERT_NOT_NULL_MESSAGE(strstr(o.c_str(), "Usage: relay"), b);
  }
  TEST_ASSERT_EQUAL_UINT16(before, event_log_history.getCount());  // aucune action, aucun événement
}

static void test_relay_usage_message_ends_with_newline() {
  initHistories();
  initRelays();
  std::string o = run("relay 9 on");
  TEST_ASSERT_TRUE(!o.empty() && o.back() == '\n');
}

static void test_relay_on_off_auto() {
  initHistories();
  initRelays();
  TEST_ASSERT_EQUAL_STRING("Relais 2=OFF (manuel)\n", run("relay 2 off").c_str());
  TEST_ASSERT_FALSE(relay_hal.getState(1));
  TEST_ASSERT_EQUAL_STRING("Relais 2=ON (manuel)\n", run("relay 2 on").c_str());
  TEST_ASSERT_TRUE(relay_hal.getState(1));

  // événements journalisés avec le numéro 1..4 et l'état
  EventLogRecord r;
  TEST_ASSERT_EQUAL_UINT16(2, event_log_history.getCount());
  TEST_ASSERT_TRUE(event_log_history.readRecord(0, r));
  TEST_ASSERT_EQUAL_UINT16(EVENT_RELAY_MANUAL_SET, r.code);
  TEST_ASSERT_EQUAL_INT32(2, r.data0);
  TEST_ASSERT_EQUAL_INT32(0, r.data1);
  TEST_ASSERT_TRUE(event_log_history.readRecord(1, r));
  TEST_ASSERT_EQUAL_INT32(1, r.data1);

  TEST_ASSERT_EQUAL_STRING("Relais 2=auto\n", run("relay 2 auto").c_str());
  TEST_ASSERT_TRUE(relay_hal.getState(1));  // "auto" ne bascule pas le relais
  TEST_ASSERT_TRUE(event_log_history.readRecord(2, r));
  TEST_ASSERT_EQUAL_UINT16(EVENT_RELAY_MANUAL_CLEARED, r.code);
  TEST_ASSERT_EQUAL_INT32(2, r.data0);
}

static void test_relay_auto_keeps_low_voltage_cut() {
  initHistories();
  initRelays();
  TEST_ASSERT_TRUE(relay_hal.setState(0, false, 0, true));  // coupé par sous-tension
  run("relay 1 auto");
  TEST_ASSERT_FALSE(relay_hal.getState(0));
  TEST_ASSERT_TRUE_MESSAGE(relays[0].isLowVoltageCut(), "le retour de la tension ne le rallumerait plus");

  // Éteint à la main puis auto : toujours pas de rallumage par la tension
  run("relay 1 off");
  run("relay 1 auto");
  TEST_ASSERT_FALSE(relays[0].isLowVoltageCut());
}

static void test_relay_manual_timeout_zero_means_no_expiry() {
  initHistories();
  initRelays();
  settings.energy.relay_manual_timeout_ms = 0;
  run("relay 1 off");
  TEST_ASSERT_TRUE(relays[0].isManualOverride());
  settings.energy.relay_manual_timeout_ms = 60000;
  run("relay 2 off");
  TEST_ASSERT_TRUE(relays[1].isManualOverride());
}

static void test_relay_bounds_1_and_4() {
  initHistories();
  initRelays();
  TEST_ASSERT_EQUAL_STRING("Relais 1=OFF (manuel)\n", run("relay 1 off").c_str());
  TEST_ASSERT_EQUAL_STRING("Relais 4=OFF (manuel)\n", run("relay 4 off").c_str());
  TEST_ASSERT_FALSE(relay_hal.getState(0));
  TEST_ASSERT_FALSE(relay_hal.getState(3));
  TEST_ASSERT_TRUE(relay_hal.getState(1));  // les autres ne bougent pas
  TEST_ASSERT_TRUE(relay_hal.getState(2));
  run("relay 1 on");
  run("relay 4 on");
}

static void test_relay_expander_failure_reports_error_and_logs_nothing() {
  initHistories();
  initRelays();
  const bool before = relay_hal.getState(2);
  SimWorld::instance().tca9555_present = false;
  std::string o = run("relay 3 off");
  SimWorld::instance().tca9555_present = true;
  TEST_ASSERT_TRUE(o.find("échec") != std::string::npos);
  TEST_ASSERT_TRUE(o.find("(manuel)") == std::string::npos);
  TEST_ASSERT_EQUAL(before, relay_hal.getState(2));
  TEST_ASSERT_EQUAL_UINT16(0, event_log_history.getCount());
}

static void test_relay_auto_with_expander_failure() {
  initHistories();
  initRelays();
  SimWorld::instance().tca9555_present = false;
  std::string o = run("relay 1 auto");
  SimWorld::instance().tca9555_present = true;
  TEST_ASSERT_TRUE(o.find("=auto") == std::string::npos);
  TEST_ASSERT_EQUAL_UINT16(0, event_log_history.getCount());
}

static void test_aprs_send_commands_reply() {
  std::string o = run("send aprs hello");
  TEST_ASSERT_TRUE_MESSAGE(o == "Envoyé\n" || o == "Échec envoi\n", o.c_str());
  o = run("beacon");
  TEST_ASSERT_TRUE_MESSAGE(o == "Position envoyée\n" || o == "Échec envoi position\n", o.c_str());
  o = run("wx");
  TEST_ASSERT_TRUE_MESSAGE(o == "Météo envoyée\n" || o == "Échec envoi météo\n", o.c_str());
  TEST_ASSERT_FALSE(handled("send"));
  TEST_ASSERT_FALSE(handled("send aprs"));  // sans contenu
}

// APRS désactivé : aucune commande radio 433 ne doit prétendre avoir agi.
static void test_aprs_commands_refused_when_disabled() {
  run("set aprs.enabled false");
  const char* off = "Radio 433 désactivée (aprs.enabled=false)\n";
  TEST_ASSERT_EQUAL_STRING(off, run("beacon").c_str());
  TEST_ASSERT_EQUAL_STRING(off, run("wx").c_str());
  TEST_ASSERT_EQUAL_STRING(off, run("send aprs hello").c_str());
}

// Une commande reçue par radio (isLocal=false) ne doit jamais mettre la carte en bootloader.
static void test_dfu_refused_from_radio() {
  bool ret = false;
  std::string o = run("dfu", false, &ret);
  TEST_ASSERT_TRUE(ret);
  TEST_ASSERT_EQUAL_STRING("dfu refusée hors USB\n", o.c_str());
}

// ---------- img ----------

static void writeRom(size_t n) {
  std::string cmd = std::string("mkdir -p ") + kDir + "/littlefs";
  TEST_ASSERT_EQUAL(0, system(cmd.c_str()));
  FILE* f = fopen((std::string(kDir) + "/littlefs/img.webp").c_str(), "wb");
  std::string data(n, 'x');
  fwrite(data.data(), 1, n, f);
  fclose(f);
}

static void test_img_defaults() {
  TEST_ASSERT_EQUAL_STRING("img.speed = 100\n", run("get img.speed").substr(0, 16).c_str());
  TEST_ASSERT_TRUE(run("get img.power").find("img.power = 10") == 0);
}

static void test_img_info_without_rom() {
  TEST_ASSERT_EQUAL_STRING("Pas d'image en ROM\n", run("img info", false).c_str());
}

static void test_img_info_with_rom() {
  writeRom(100000);
  // 399 paquets + doublon : 400 x (2040/100 + 4) ms = 9,6 s
  TEST_ASSERT_EQUAL_STRING("ROM 100000 o, 399 paquets, 100 kbit/s : ~9 s\n", run("img info", false).c_str());
}

// Pas de tâche image dans les tests (radio 433 inactive) : l'émission est refusée proprement, à distance comme en local.
static void test_img_send_refused_without_image_task() {
  writeRom(1000);
  TEST_ASSERT_EQUAL_STRING("Radio 433 désactivée\n", run("img send", false).c_str());
}

static void test_img_rm_refused_from_radio() {
  writeRom(1000);
  TEST_ASSERT_EQUAL_STRING("img rm refusée hors USB\n", run("img rm", false).c_str());
  TEST_ASSERT_TRUE(exists("/littlefs/img.webp"));
}

static void test_img_rm_local() {
  writeRom(1000);
  TEST_ASSERT_EQUAL_STRING("Image supprimée\n", run("img rm").c_str());
  TEST_ASSERT_FALSE(exists("/littlefs/img.webp"));
  TEST_ASSERT_EQUAL_STRING("Rien à supprimer ou émission en cours\n", run("img rm").c_str());
}

// En-tête (taille, CRC32) puis les octets du fichier ; un message texte par radio ne peut pas les porter.
static void test_img_get() {
  FILE* f;
  writeRom(1);  // crée le dossier
  f = fopen((std::string(kDir) + "/littlefs/img.webp").c_str(), "wb");
  fwrite("123456789", 1, 9, f);
  fclose(f);
  TEST_ASSERT_EQUAL_STRING("IMG 9 cbf43926\n123456789", run("img get").c_str());
  TEST_ASSERT_EQUAL_STRING("img get : USB ou réseau seulement\n", run("img get", false).c_str());
  writeRom(1000);
  TEST_ASSERT_EQUAL_size_t(1000, run("img get").size() - run("img get").find('\n') - 1);
  run("img rm");  // « occupé » a bien été rendu
  TEST_ASSERT_EQUAL_STRING("Pas d'image en ROM\n", run("img get").c_str());
}

static void test_img_usage() {
  TEST_ASSERT_TRUE(run("img zzz", true).find("put <taille>") != std::string::npos);
  TEST_ASSERT_TRUE(run("img zzz", false).find("put") == std::string::npos);  // put/stream : USB seulement
  TEST_ASSERT_TRUE(run("img", true).find("img info") == 0);  // sans argument : l'aide, pas « commande inconnue »
}

// ---------- ota (réception radio) ----------
static void test_ota_radio_commands() {
  TEST_ASSERT_TRUE(run("get ota.freq").find("ota.freq = 434.0") == 0);
  TEST_ASSERT_TRUE(run("get ota.fsk.speed").find("ota.fsk.speed = 100") == 0);
  TEST_ASSERT_TRUE(run("get ota.lora.sf").find("ota.lora.sf = 5") == 0);
  // pas de tâche image dans ce binaire : refus propre, à distance comme en local
  TEST_ASSERT_EQUAL_STRING("Radio 433 désactivée\n", run("ota fsk", false).c_str());
  TEST_ASSERT_EQUAL_STRING("Radio 433 désactivée\n", run("ota lora").c_str());
  TEST_ASSERT_EQUAL_STRING("Aucune trame OTA reçue\n", run("ota stat", false).c_str());
  TEST_ASSERT_TRUE(run("ota fsk 100").find("ota <taille>") == 0);  // les paramètres passent par set
  TEST_ASSERT_EQUAL_STRING("ota fsk | lora | stat\n", run("ota zzz", false).c_str());
}

static void test_eth_commands_when_disabled() {
  TEST_ASSERT_TRUE(run("eth stat", false).find("désactivé") != std::string::npos);
  TEST_ASSERT_TRUE(run("eth off", false).find("désactivé") != std::string::npos);
  TEST_ASSERT_TRUE(run("set eth.enabled true", true).find("Reboot requis") != std::string::npos);
}

// Ce que l'USB seul peut faire reste refusé par telnet et HTTP, espaces en tête compris.
static void test_remote_refuses_usb_only_commands() {
  for (const char* cmd : {"dfu", "  dfu", "dfu ", "img rm"}) {
    Capture c;
    cliRunRemote(cmd, c);
    TEST_ASSERT_TRUE_MESSAGE(c.has("refusée hors USB"), cmd);
  }
  Capture c;
  cliRunRemote("foo", c);
  TEST_ASSERT_TRUE(c.has("Commande inconnue: foo"));
  Capture json;
  cliRunRemote("json", json);
  TEST_ASSERT_TRUE(json.has("{\"uptime_s\":"));
}

int main() {
  if (!mkdtemp(kDir)) return 2;
  UNITY_BEGIN();
  RUN_TEST(test_unknown_commands_not_handled);
  RUN_TEST(test_leading_spaces_are_ignored);
  RUN_TEST(test_prefix_commands_do_not_match_longer_words);
  RUN_TEST(test_input_longer_than_buffer_is_truncated_safely);
  RUN_TEST(test_char_buffer_overload_and_truncation);
  RUN_TEST(test_get);
  RUN_TEST(test_set_valid_replies_and_changes);
  RUN_TEST(test_set_spacing_and_values_with_spaces);
  RUN_TEST(test_set_missing_value_usage);
  RUN_TEST(test_set_unknown_key);
  RUN_TEST(test_set_invalid_value_reports_reason_and_keeps_value);
  RUN_TEST(test_set_log_level_applies_immediately);
  RUN_TEST(test_set_radio_enable_requires_reboot_message);
  RUN_TEST(test_set_history_enable_flags_propagate);
  RUN_TEST(test_set_mppt_thresholds);
  RUN_TEST(test_set_radio_and_mesh_keys_with_radios_disabled);
  RUN_TEST(test_set_radio_key_with_aprs_enabled_reconfigures);
  RUN_TEST(test_list_local_vs_remote);
  RUN_TEST(test_save_persists_and_reports);
  RUN_TEST(test_save_reports_error_when_storage_fails);
  RUN_TEST(test_defaults_resets_and_repoints_registry);
  RUN_TEST(test_info_commands);
  RUN_TEST(test_json_telemetry);
  RUN_TEST(test_ota_radio_commands);
  RUN_TEST(test_json_system_state);
  RUN_TEST(test_help_only_local);
  RUN_TEST(test_clockdate_sets_rtc);
  RUN_TEST(test_clockdate_missing_fields_usage);
  RUN_TEST(test_clockdate_rejects_out_of_range);
  RUN_TEST(test_history_local);
  RUN_TEST(test_history_remote_restrictions);
  RUN_TEST(test_history_dump_binary_local);
  RUN_TEST(test_history_clear);
  RUN_TEST(test_history_clear_failure);
  RUN_TEST(test_eventlog_commands);
  RUN_TEST(test_relay_usage_errors);
  RUN_TEST(test_relay_usage_message_ends_with_newline);
  RUN_TEST(test_relay_on_off_auto);
  RUN_TEST(test_relay_auto_keeps_low_voltage_cut);
  RUN_TEST(test_relay_manual_timeout_zero_means_no_expiry);
  RUN_TEST(test_relay_bounds_1_and_4);
  RUN_TEST(test_relay_expander_failure_reports_error_and_logs_nothing);
  RUN_TEST(test_relay_auto_with_expander_failure);
  RUN_TEST(test_aprs_commands_refused_when_disabled);
  RUN_TEST(test_dfu_refused_from_radio);
  RUN_TEST(test_aprs_send_commands_reply);
  RUN_TEST(test_img_defaults);
  RUN_TEST(test_img_info_without_rom);
  RUN_TEST(test_img_info_with_rom);
  RUN_TEST(test_img_send_refused_without_image_task);
  RUN_TEST(test_img_rm_refused_from_radio);
  RUN_TEST(test_img_rm_local);
  RUN_TEST(test_img_get);
  RUN_TEST(test_img_usage);
  RUN_TEST(test_set_lora_bandwidth_only_supported_values);
  RUN_TEST(test_eth_commands_when_disabled);
  RUN_TEST(test_remote_refuses_usb_only_commands);
  int r = UNITY_END();
  std::string cmd = std::string("rm -rf ") + kDir;
  if (system(cmd.c_str()) != 0) return 2;
  return r;
}
