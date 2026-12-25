#include <unity.h>
#include <string.h>
#include <stdio.h>
#include <stdlib.h>
#include <string>
#include <LittleFS.h>
#include <crc32.h>
#include <helpers/CommonCLI.h>
#include "hal/eeprom/MeshcoreBackup.h"
#include "hal/eeprom/TelemetryHistory.h"
#include "hal/eeprom/EventLogHistory.h"
#include "hal/i2c/I2CBus.h"
#include "mesh/MeshcoreRepeater.h"

extern M24M01Hal eeprom;
extern I2CBus i2c_bus;
extern MeshcoreBackup meshcore_backup;
extern MeshcoreRepeater the_mesh;

static const char* ID = "/identity/_main.id";
static const char* PREFS = "/prefs.json";
static const char* REGIONS = "/regions2";

void setUp() {
  char dir[] = "/tmp/mcbackup_XXXXXX";
  setenv("SIM_DATA_DIR", mkdtemp(dir), 1);
  LittleFS.begin();
  i2c_bus.begin();
  eeprom.begin();
}
void tearDown() {}

static void put(const char* path, const std::string& content) {
  if (strcmp(path, ID) == 0) LittleFS.mkdir("/identity");
  File f = LittleFS.open(path, "w");
  f.write((const uint8_t*)content.data(), content.size());
  f.close();
}
static std::string get(const char* path) {
  File f = LittleFS.open(path, "r");
  if (!f) return "<absent>";
  std::string s(f.size(), 0);
  f.read((uint8_t*)&s[0], s.size());
  f.close();
  return s;
}
static std::string identity() {
  std::string s(96, 0);
  for (int i = 0; i < 96; i++) s[i] = (char)(i * 7 + 3);
  return s;
}
// Format réel de RegionMap::save : 10 octets d'en-tête puis des entrées de 36 octets + 128 de zéros.
static std::string regions(int n) {
  std::string s(10, 0);
  s[3] = 1;
  for (int i = 0; i < n; i++) {
    std::string e(36, 0);
    e[0] = (char)(i + 1);
    snprintf(&e[4], 31, "region%d", i);
    s += e + std::string(128, 0);
  }
  return s;
}
static const std::string kPrefs = "{name:\"Montagne\",radio:{freq:869.4,sf:8}}";

static void fillAll() {
  put(ID, identity());
  put(PREFS, kPrefs);
  put(REGIONS, regions(3));
}

// Taille maximale de prefs.json : tous les champs au maximum, chaînes entièrement échappées.
static void test_prefs_max_size_fits_block() {
  struct Counter : Stream {
    size_t n = 0;
    size_t write(uint8_t) override { n++; return 1; }
    size_t write(const uint8_t*, size_t l) override { n += l; return l; }
    int available() override { return 0; }
    int read() override { return -1; }
    int peek() override { return -1; }
  } c;
  static NodePrefs p;
  memset(p.node_name, '"', 31); p.node_name[31] = 0;
  memset(p.password, '"', 15); p.password[15] = 0;
  memset(p.guest_password, '"', 15); p.guest_password[15] = 0;
  memset(p.ro_password, '"', 15); p.ro_password[15] = 0;
  memset(p.owner_info, '"', 119); p.owner_info[119] = 0;
  p.node_lat = -180.123456; p.node_lon = -180.123456;
  p.airtime_factor = p.freq = p.rx_delay_base = p.tx_delay_factor = p.direct_tx_delay_factor = p.bw = p.adc_multiplier = -99999.9999f;
  p.tx_power_dbm = -128; p.disable_fwd = p.advert_interval = p.flood_advert_interval = 255;
  p.guard = 0xFFFFFFFF; p.sf = p.cr = p.allow_read_only = p.multi_acks = p.flood_max = p.flood_max_unscoped = p.flood_max_advert = 255;
  p.interference_threshold = p.agc_reset_interval = p.bridge_enabled = 255; p.bridge_delay = 65535; p.bridge_pkt_src = 255;
  p.bridge_baud = 0xFFFFFFFF; p.bridge_channel = 255; p.powersaving_enabled = p.gps_enabled = 255;
  p.gps_interval = p.gps_period = 0xFFFFFFFF; p.gps_fence = p.gps_first_fix = -2147483647; p.gps_guard = p.advert_loc_policy = 255;
  p.rx_boosted_gain = p.radio_fem_rxgain = p.radio_fem_txgain = p.path_hash_mode = p.loop_detect = p.cad_enabled = 255;
  // bloc "custom" : 128 caractères de paires d'un caractère (le pire pour le surcoût de sérialisation)
  for (char k = 'A'; k <= 'z'; k++) {  // jusqu'à ce que les 128 caractères soient pleins
    char key[2] = {k, 0}, val[2] = {'"', 0};
    p.getCustom()->setByKey(key, val);
  }
  TEST_ASSERT_TRUE(p.saveSerial(c));
  printf("prefs.json max mesuré : %u octets (bloc %d)\n", (unsigned)c.n, MC_BACKUP_PREFS_MAX);
  TEST_ASSERT_LESS_OR_EQUAL_UINT32(MC_BACKUP_PREFS_MAX, c.n);
}

static void test_regions_max_entries_fit_block() {
  put(REGIONS, regions(MAX_REGION_ENTRIES));
  TEST_ASSERT_EQUAL(1, meshcore_backup.sync(LittleFS));  // seul le fichier régions existe
  LittleFS.remove(REGIONS);
  TEST_ASSERT_EQUAL(1, meshcore_backup.restoreMissing(LittleFS));
  TEST_ASSERT_TRUE(get(REGIONS) == regions(MAX_REGION_ENTRIES));
}

// Aller-retour : LittleFS reformaté -> mêmes octets d'identité, de prefs et de régions.
static void test_roundtrip_after_littlefs_wipe() {
  fillAll();
  TEST_ASSERT_EQUAL(3, meshcore_backup.sync(LittleFS));
  LittleFS.remove(ID);
  LittleFS.remove(PREFS);
  LittleFS.remove(REGIONS);
  TEST_ASSERT_EQUAL(3, meshcore_backup.restoreMissing(LittleFS));
  TEST_ASSERT_TRUE(get(ID) == identity());
  TEST_ASSERT_TRUE(get(PREFS) == kPrefs);
  TEST_ASSERT_TRUE(get(REGIONS) == regions(3));
}

// Le fichier présent dans LittleFS fait foi : la copie ne l'écrase jamais.
static void test_littlefs_file_wins_over_eeprom() {
  fillAll();
  meshcore_backup.sync(LittleFS);
  put(PREFS, "{name:\"Nouveau\"}");
  LittleFS.remove(ID);
  TEST_ASSERT_EQUAL(1, meshcore_backup.restoreMissing(LittleFS));
  TEST_ASSERT_TRUE(get(PREFS) == "{name:\"Nouveau\"}");
  TEST_ASSERT_TRUE(get(ID) == identity());
}

// CRC invalide : le bloc abîmé est ignoré, les autres sont restaurés.
// Calcul des anciens firmwares : les CRC déjà écrits en EEPROM (réglages et copie MeshCore) doivent rester valables.
static uint32_t oldBackupCrc32(const uint8_t* data, size_t len) {
  uint32_t crc = 0xFFFFFFFF;
  for (size_t i = 0; i < len; i++) {
    crc ^= data[i];
    for (int k = 0; k < 8; k++) {
      crc = (crc >> 1) ^ (0xEDB88320 & (0 - (crc & 1)));
    }
  }
  return ~crc;
}

static void test_crc_same_as_older_firmwares() {
  uint8_t data[300];
  for (size_t i = 0; i < sizeof(data); i++) data[i] = (uint8_t)(i * 37 + (i >> 3));
  for (size_t len = 0; len <= sizeof(data); len++) {
    TEST_ASSERT_EQUAL_HEX32(oldBackupCrc32(data, len), crc32_ieee(0, data, len));
  }
  TEST_ASSERT_EQUAL_HEX32(0xCBF43926, crc32_ieee(0, (const uint8_t*)"123456789", 9));  // valeur connue du CRC-32
}

static void test_invalid_crc_is_ignored() {
  fillAll();
  meshcore_backup.sync(LittleFS);
  uint8_t b;
  const uint32_t at = MESHCORE_BACKUP_ADDR + kMcBackupBlockOffset[MC_BLOCK_PREFS] + 5;
  TEST_ASSERT_TRUE(eeprom.read(at, &b, 1));
  b ^= 0x01;
  TEST_ASSERT_TRUE(eeprom.write(at, &b, 1));
  LittleFS.remove(ID);
  LittleFS.remove(PREFS);
  LittleFS.remove(REGIONS);
  TEST_ASSERT_EQUAL(2, meshcore_backup.restoreMissing(LittleFS));
  TEST_ASSERT_EQUAL_STRING("<absent>", get(PREFS).c_str());
  TEST_ASSERT_TRUE(get(ID) == identity());
}

// Rien n'est restauré d'une EEPROM vierge (0xFF) ni d'une copie invalidée.
static void test_blank_or_invalidated_eeprom_restores_nothing() {
  TEST_ASSERT_EQUAL(0, meshcore_backup.restoreMissing(LittleFS));
  fillAll();
  meshcore_backup.sync(LittleFS);
  TEST_ASSERT_TRUE(meshcore_backup.invalidate());
  LittleFS.remove(ID);
  TEST_ASSERT_EQUAL(0, meshcore_backup.restoreMissing(LittleFS));
  TEST_ASSERT_EQUAL_STRING("<absent>", get(ID).c_str());
}

// Usure : une copie identique n'écrit rien, un seul fichier modifié ne réécrit que son bloc.
static void test_no_rewrite_when_unchanged() {
  fillAll();
  TEST_ASSERT_EQUAL(3, meshcore_backup.sync(LittleFS));
  TEST_ASSERT_EQUAL(0, meshcore_backup.sync(LittleFS));
  put(PREFS, "{name:\"Autre\"}");
  TEST_ASSERT_EQUAL(1, meshcore_backup.sync(LittleFS));
  TEST_ASSERT_EQUAL(0, meshcore_backup.sync(LittleFS));
}

// Fichier absent ou illisible : la copie existante est conservée.
static void test_missing_or_bad_file_keeps_existing_copy() {
  fillAll();
  meshcore_backup.sync(LittleFS);
  LittleFS.remove(PREFS);
  put(REGIONS, std::string(77, 'x'));  // taille incompatible avec le format
  TEST_ASSERT_EQUAL(0, meshcore_backup.sync(LittleFS));
  LittleFS.remove(REGIONS);
  TEST_ASSERT_EQUAL(2, meshcore_backup.restoreMissing(LittleFS));
  TEST_ASSERT_TRUE(get(PREFS) == kPrefs);
  TEST_ASSERT_TRUE(get(REGIONS) == regions(3));
}

// Chevauchements : réglages < copie MeshCore < historique < journal ; chacun garde ses données.
static void test_layout_has_no_overlap_and_zones_are_independent() {
  TEST_ASSERT_LESS_OR_EQUAL_UINT32(MESHCORE_BACKUP_ADDR, sizeof(Settings));
  TEST_ASSERT_EQUAL_UINT32(MESHCORE_BACKUP_ADDR + MESHCORE_BACKUP_BYTES, TELEMETRY_HISTORY_ADDR);
  TEST_ASSERT_LESS_THAN_UINT32(EVENT_LOG_ADDR, TELEMETRY_HISTORY_ADDR);
  TelemetryHistory h(eeprom);
  EventLogHistory log(eeprom);
  TEST_ASSERT_TRUE(h.begin());
  TEST_ASSERT_TRUE(log.begin());
  TelemetryData t{};
  t.battery_mppt = {12345.0f, 1.0f};
  for (int i = 0; i < 5; i++) TEST_ASSERT_TRUE(h.record(t));
  TEST_ASSERT_TRUE(log.log(EVENT_MESHCORE_RESTORED, 3));
  put(ID, identity());
  put(PREFS, std::string(MC_BACKUP_PREFS_MAX, 'p'));  // blocs au maximum
  put(REGIONS, regions(MAX_REGION_ENTRIES));
  TEST_ASSERT_EQUAL(3, meshcore_backup.sync(LittleFS));
  TelemetryHistory h2(eeprom);
  EventLogHistory log2(eeprom);
  TEST_ASSERT_TRUE(h2.begin());
  TEST_ASSERT_TRUE(log2.begin());
  TEST_ASSERT_EQUAL_UINT16(5, h2.getCount());
  TEST_ASSERT_EQUAL_UINT16(1, log2.getCount());
  TelemetryRecord r;
  TEST_ASSERT_TRUE(h2.readRecord(4, r));
  TEST_ASSERT_EQUAL_INT16(12345, r.battery.voltage_mv);
  // et la copie MeshCore est intacte après l'historique
  LittleFS.remove(ID);
  TEST_ASSERT_EQUAL(1, meshcore_backup.restoreMissing(LittleFS));
}

// Zone d'historique rétrécie : l'ancien en-tête (adresse 1024, 5166 records) ne doit rien corrompre,
// l'historique repart proprement à zéro.
static void test_old_telemetry_layout_resets_cleanly() {
  EepromRingHeader old{TELEMETRY_HISTORY_MAGIC, TELEMETRY_HISTORY_VERSION, 7, 100, 5166};
  TEST_ASSERT_TRUE(eeprom.write(1024, (const uint8_t*)&old, sizeof(old)));
  TelemetryHistory h(eeprom);
  TEST_ASSERT_TRUE(h.begin());
  TEST_ASSERT_EQUAL_UINT16(0, h.getCount());
  TEST_ASSERT_EQUAL_UINT16((EVENT_LOG_ADDR - TELEMETRY_HISTORY_ADDR - sizeof(EepromRingHeader)) / sizeof(TelemetryRecord),
                           h.getMaxRecords());
  TelemetryData t{};
  TEST_ASSERT_TRUE(h.record(t));
  TEST_ASSERT_EQUAL_UINT16(1, h.getCount());
}

// Points d'enregistrement MeshCore : la copie suit savePrefs()/saveRegions()/saveIdentity() sans autre action.
static void test_meshcore_save_hooks_update_eeprom() {
  the_mesh.begin(&LittleFS);
  the_mesh.getNodePrefs()->node_name[0] = 'Z';
  the_mesh.getNodePrefs()->node_name[1] = 0;
  the_mesh.savePrefs();
  std::string prefs = get(PREFS);
  TEST_ASSERT_NOT_NULL(strstr(prefs.c_str(), "name:\"Z\""));
  LittleFS.remove(PREFS);
  TEST_ASSERT_EQUAL(1, meshcore_backup.restoreMissing(LittleFS));
  TEST_ASSERT_TRUE(get(PREFS) == prefs);

  mesh::LocalIdentity id;
  uint8_t seed[PRV_KEY_SIZE];
  for (int i = 0; i < PRV_KEY_SIZE; i++) seed[i] = (uint8_t)(i + 1);
  id.readFrom(seed, PRV_KEY_SIZE);
  LittleFS.mkdir("/identity");  // créé par IdentityStore::begin() au boot
  the_mesh.saveIdentity(id);
  std::string idfile = get(ID);
  LittleFS.remove(ID);
  TEST_ASSERT_EQUAL(1, meshcore_backup.restoreMissing(LittleFS));
  TEST_ASSERT_TRUE(get(ID) == idfile);

  the_mesh.saveRegions();  // sans régions définies : ne doit rien casser
}

// `erase` volontaire : la copie est effacée, sinon l'identité renaîtrait au boot suivant.
static void test_erase_invalidates_backup() {
  the_mesh.begin(&LittleFS);
  fillAll();
  meshcore_backup.sync(LittleFS);
  TEST_ASSERT_TRUE(the_mesh.formatFileSystem());
  LittleFS.remove(ID);
  TEST_ASSERT_EQUAL(0, meshcore_backup.restoreMissing(LittleFS));
}

int main() {
  UNITY_BEGIN();
  RUN_TEST(test_prefs_max_size_fits_block);
  RUN_TEST(test_regions_max_entries_fit_block);
  RUN_TEST(test_roundtrip_after_littlefs_wipe);
  RUN_TEST(test_littlefs_file_wins_over_eeprom);
  RUN_TEST(test_crc_same_as_older_firmwares);
  RUN_TEST(test_invalid_crc_is_ignored);
  RUN_TEST(test_blank_or_invalidated_eeprom_restores_nothing);
  RUN_TEST(test_no_rewrite_when_unchanged);
  RUN_TEST(test_missing_or_bad_file_keeps_existing_copy);
  RUN_TEST(test_layout_has_no_overlap_and_zones_are_independent);
  RUN_TEST(test_old_telemetry_layout_resets_cleanly);
  RUN_TEST(test_meshcore_save_hooks_update_eeprom);
  RUN_TEST(test_erase_invalidates_backup);
  return UNITY_END();
}
