#include <unity.h>
#include "config/SettingsManager.h"
#include "config/SettingsRegistry.h"
#include "hal/i2c/I2CBus.h"
#include <cstdlib>
#include <string>
#include <sys/stat.h>
#include <unistd.h>

extern I2CBus i2c_bus;

static char kDir[] = "/tmp/cfg_manager_XXXXXX";  // dossier de données simulé, créé dans main()
static M24M01Hal* eep;
static Settings s;

static std::string path(const char* rel) { return std::string(kDir) + rel; }
static bool exists(const char* rel) { struct stat st; return stat(path(rel).c_str(), &st) == 0; }
static void writeFile(const char* rel, const char* content) {
  FILE* f = fopen(path(rel).c_str(), "wb");
  TEST_ASSERT_NOT_NULL(f);
  fputs(content, f);
  fclose(f);
}

void setUp() {
  std::string cmd = std::string("rm -rf ") + kDir;
  TEST_ASSERT_EQUAL(0, system(cmd.c_str()));
  setenv("SIM_DATA_DIR", kDir, 1);
  eep = new M24M01Hal(i2c_bus);
  TEST_ASSERT_TRUE(eep->begin());
  memset(&s, 0, sizeof(s));
}
void tearDown() { delete eep; eep = nullptr; }

static Settings modified() {
  Settings m;
  getDefaultSettings(m);
  strncpy(m.aprs.callsign, "F1ABC-7", sizeof(m.aprs.callsign));
  m.radio.aprs_sf = 9;
  m.relay[2].min_voltage_mv = 11800;
  m.system.mesh_enabled = false;
  return m;
}

static void expectModified(const Settings& r) {
  TEST_ASSERT_EQUAL_STRING("F1ABC-7", r.aprs.callsign);
  TEST_ASSERT_EQUAL_UINT8(9, r.radio.aprs_sf);
  TEST_ASSERT_EQUAL_UINT16(11800, r.relay[2].min_voltage_mv);
  TEST_ASSERT_FALSE(r.system.mesh_enabled);
}

static void test_first_boot_loads_defaults_and_persists_both() {
  SettingsManager m(eep);
  m.load(s);
  TEST_ASSERT_EQUAL_STRING("F4HVV-15", s.aprs.callsign);
  TEST_ASSERT_TRUE(exists("/littlefs/settings.txt"));
  TEST_ASSERT_TRUE(exists("/eeprom/settings.bin"));
}

static void test_save_then_load_roundtrip() {
  SettingsManager m(eep);
  Settings src = modified();
  TEST_ASSERT_TRUE(m.save(src));
  m.load(s);
  expectModified(s);
}

// LittleFS prioritaire sur l'EEPROM, et l'EEPROM est remise à jour avec cette copie.
static void test_littlefs_wins_and_refreshes_eeprom() {
  SettingsManager m(eep);
  Settings old;
  getDefaultSettings(old);
  TEST_ASSERT_TRUE(m.save(old));          // les deux au défaut
  SettingsManager noEeprom(nullptr);
  Settings src = modified();
  TEST_ASSERT_TRUE(noEeprom.save(src));   // LittleFS seul : EEPROM obsolète

  m.load(s);
  expectModified(s);

  SettingsManager fromEeprom(eep);        // supprime LittleFS : relit l'EEPROM
  TEST_ASSERT_EQUAL(0, remove(path("/littlefs/settings.txt").c_str()));
  Settings r;
  fromEeprom.load(r);
  expectModified(r);
}

// LittleFS perdu (flash corrompue / reformatée) : récupération depuis l'EEPROM et recréation du fichier.
static void test_eeprom_fallback_recreates_littlefs() {
  SettingsManager m(eep);
  Settings src = modified();
  TEST_ASSERT_TRUE(m.save(src));
  TEST_ASSERT_EQUAL(0, remove(path("/littlefs/settings.txt").c_str()));
  m.load(s);
  expectModified(s);
  TEST_ASSERT_TRUE(exists("/littlefs/settings.txt"));
}

static void test_corrupt_littlefs_falls_back_to_eeprom() {
  SettingsManager m(eep);
  Settings src = modified();
  TEST_ASSERT_TRUE(m.save(src));
  writeFile("/littlefs/settings.txt", "{ pas du texte de réglages");
  m.load(s);
  expectModified(s);
}

// Copie EEPROM altérée (un octet du texte) et LittleFS perdu : le CRC la rejette, défauts plutôt que réglages faux.
static void test_eeprom_crc_mismatch_rejected() {
  SettingsManager m(eep);
  Settings src = modified();
  TEST_ASSERT_TRUE(m.save(src));
  TEST_ASSERT_EQUAL(0, remove(path("/littlefs/settings.txt").c_str()));
  FILE* f = fopen(path("/eeprom/settings.bin").c_str(), "r+b");
  TEST_ASSERT_NOT_NULL(f);
  fseek(f, sizeof(SettingsEepromHeader) + 2, SEEK_SET);
  fputc('#', f);
  fclose(f);
  m.load(s);
  TEST_ASSERT_EQUAL_STRING("F4HVV-15", s.aprs.callsign);
  TEST_ASSERT_EQUAL_UINT8(12, s.radio.aprs_sf);
}

static void test_both_corrupt_gives_defaults() {
  SettingsManager m(eep);
  Settings src = modified();
  TEST_ASSERT_TRUE(m.save(src));
  writeFile("/littlefs/settings.txt", "\x01\x02garbage");
  writeFile("/eeprom/settings.bin", "[[[");
  m.load(s);
  TEST_ASSERT_EQUAL_STRING("F4HVV-15", s.aprs.callsign);
  TEST_ASSERT_EQUAL_UINT8(12, s.radio.aprs_sf);
  // et les défauts réparent les deux stockages
  Settings r;
  SettingsManager again(eep);
  again.load(r);
  TEST_ASSERT_EQUAL_STRING("F4HVV-15", r.aprs.callsign);
}

static void test_without_eeprom() {
  SettingsManager m(nullptr);
  Settings src = modified();
  TEST_ASSERT_TRUE(m.save(src));
  TEST_ASSERT_FALSE(exists("/eeprom/settings.bin"));
  m.load(s);
  expectModified(s);
}

static void test_uninitialized_eeprom_is_ignored() {
  M24M01Hal cold(i2c_bus);  // begin() jamais appelé
  SettingsManager m(&cold);
  Settings src = modified();
  TEST_ASSERT_TRUE(m.save(src));  // ne doit pas échouer à cause de l'EEPROM absente
  TEST_ASSERT_FALSE(exists("/eeprom/settings.bin"));
  m.load(s);
  expectModified(s);
}

static void test_setEeprom_late_binding() {
  SettingsManager m;
  Settings src = modified();
  TEST_ASSERT_TRUE(m.save(src));
  TEST_ASSERT_FALSE(exists("/eeprom/settings.bin"));
  m.setEeprom(eep);
  TEST_ASSERT_TRUE(m.save(src));
  TEST_ASSERT_TRUE(exists("/eeprom/settings.bin"));
}

// Usure EEPROM : un chargement avec une copie identique ne réécrit pas.
static void test_identical_eeprom_not_rewritten() {
  SettingsManager m(eep);
  Settings src = modified();
  TEST_ASSERT_TRUE(m.save(src));
  struct stat before, after;
  TEST_ASSERT_EQUAL(0, stat(path("/eeprom/settings.bin").c_str(), &before));
  usleep(20000);
  m.load(s);
  TEST_ASSERT_TRUE(m.save(s));
  TEST_ASSERT_EQUAL(0, stat(path("/eeprom/settings.bin").c_str(), &after));
  TEST_ASSERT_EQUAL(before.st_mtim.tv_sec, after.st_mtim.tv_sec);
  TEST_ASSERT_EQUAL(before.st_mtim.tv_nsec, after.st_mtim.tv_nsec);

  // mais une vraie modification est bien écrite
  Settings changed = modified();
  changed.radio.aprs_sf = 11;
  TEST_ASSERT_TRUE(m.save(changed));
  TEST_ASSERT_EQUAL(0, stat(path("/eeprom/settings.bin").c_str(), &after));
  TEST_ASSERT_TRUE(after.st_mtim.tv_sec != before.st_mtim.tv_sec || after.st_mtim.tv_nsec != before.st_mtim.tv_nsec);
}

// Tout réglage accepté par le registre survit à un aller-retour de sauvegarde.
static void test_every_registry_key_survives_save_load() {
  Settings src = modified();
  SettingsRegistry reg;
  reg.init(src);
  TEST_ASSERT_TRUE(reg.set("aprs.comment", "Col du Test"));
  TEST_ASSERT_TRUE(reg.set("aprs.latitude", "45.1234"));
  TEST_ASSERT_TRUE(reg.set("aprs.longitude", "-6.5"));
  TEST_ASSERT_TRUE(reg.set("system.log_level", "trace"));
  TEST_ASSERT_TRUE(reg.set("relay.4.boot_on", "false"));
  TEST_ASSERT_TRUE(reg.set("mesh.channel.2.name", "Secours"));
  TEST_ASSERT_TRUE(reg.set("energy.relay_manual_timeout_ms", "0"));
  SettingsManager m(eep);
  TEST_ASSERT_TRUE(m.save(src));
  m.load(s);
  SettingsRegistry reg2;
  reg2.init(s);
  char a[96], b[96];
  for (int i = 0; i < reg.count(); i++) {
    reg.get(reg.entryAt(i)->key, a, sizeof(a));
    TEST_ASSERT_TRUE(reg2.get(reg.entryAt(i)->key, b, sizeof(b)));
    TEST_ASSERT_EQUAL_STRING_MESSAGE(a, b, reg.entryAt(i)->key);
  }
}

int main() {
  if (!mkdtemp(kDir)) return 2;
  UNITY_BEGIN();
  RUN_TEST(test_first_boot_loads_defaults_and_persists_both);
  RUN_TEST(test_save_then_load_roundtrip);
  RUN_TEST(test_littlefs_wins_and_refreshes_eeprom);
  RUN_TEST(test_eeprom_fallback_recreates_littlefs);
  RUN_TEST(test_corrupt_littlefs_falls_back_to_eeprom);
  RUN_TEST(test_eeprom_crc_mismatch_rejected);
  RUN_TEST(test_both_corrupt_gives_defaults);
  RUN_TEST(test_without_eeprom);
  RUN_TEST(test_uninitialized_eeprom_is_ignored);
  RUN_TEST(test_setEeprom_late_binding);
  RUN_TEST(test_identical_eeprom_not_rewritten);
  RUN_TEST(test_every_registry_key_survives_save_load);
  int r = UNITY_END();
  std::string cmd = std::string("rm -rf ") + kDir;
  if (system(cmd.c_str()) != 0) return 2;
  return r;
}
