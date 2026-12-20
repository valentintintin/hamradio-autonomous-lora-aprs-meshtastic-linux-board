#include <unity.h>
#include "hal/eeprom/EepromRing.h"
#include "hal/eeprom/EventLogHistory.h"
#include "hal/eeprom/TelemetryHistory.h"
#include "hal/i2c/I2CBus.h"
#include "config/SettingsRegistry.h"
#include <cstdlib>
#include <string>

extern I2CBus i2c_bus;

static char kDir[] = "/tmp/eeprom_ring_XXXXXX";  // dossier de données simulé, créé dans main()

// Capture brute (binaire ou texte).
struct Capture : Print {
  std::string data;
  size_t write(uint8_t c) override { data.push_back((char)c); return 1; }
};

// Petit anneau de 5 slots dans la zone du journal d'événements (le simulateur
// range les fichiers par adresse) : permet de tester le rebouclage en quelques écritures.
static constexpr uint16_t kSlots = 5;
static constexpr uint32_t kSmallEnd = EVENT_LOG_ADDR + sizeof(EepromRingHeader) + kSlots * sizeof(EventLogRecord);

class SmallRing : public EepromRing<EventLogRecord> {
public:
  explicit SmallRing(M24M01Hal& e, uint32_t end = kSmallEnd, uint16_t version = EVENT_LOG_VERSION)
    : EepromRing(e, EVENT_LOG_ADDR, end, EVENT_LOG_MAGIC, version, "test") {}
  bool add(uint32_t tag) { return append(rec(tag)); }
  static EventLogRecord rec(uint32_t tag) {
    EventLogRecord r{};
    r.timestamp = 1000 + tag;
    r.code = (uint16_t)tag;
    r.data0 = (int32_t)tag * 10;
    r.data1 = -(int32_t)tag;
    r.data2 = 2147483647;
    r.data3 = (int32_t)(-2147483647 - 1);
    r.data4 = 7;
    return r;
  }
  void range(uint16_t n, uint16_t& s, uint16_t& c) const { lastRange(n, s, c); }
};

static M24M01Hal* eep;

void setUp() {
  std::string cmd = std::string("rm -rf ") + kDir;
  TEST_ASSERT_EQUAL(0, system(cmd.c_str()));
  setenv("SIM_DATA_DIR", kDir, 1);
  eep = new M24M01Hal(i2c_bus);
  TEST_ASSERT_TRUE(eep->begin());
}
void tearDown() { delete eep; }

static void expectTag(SmallRing& r, uint16_t index, uint32_t tag) {
  EventLogRecord got{};
  char msg[64];
  snprintf(msg, sizeof(msg), "index %u attendu tag %u", index, (unsigned)tag);
  TEST_ASSERT_TRUE_MESSAGE(r.readRecord(index, got), msg);
  EventLogRecord want = SmallRing::rec(tag);
  TEST_ASSERT_EQUAL_MEMORY_MESSAGE(&want, &got, sizeof(got), msg);
}

static void writeHeader(uint32_t magic, uint16_t version, uint16_t widx, uint16_t count, uint16_t maxr) {
  EepromRingHeader h{magic, version, widx, count, maxr};
  TEST_ASSERT_TRUE(eep->write(EVENT_LOG_ADDR, (const uint8_t*)&h, sizeof(h)));
}

// ---------- structure / plan mémoire ----------

// native_sim/sim/M24M01HalSim.cpp recopie ces constantes en dur : le simulateur se désynchroniserait en silence.
static void test_layout_constants() {
  TEST_ASSERT_EQUAL(12, sizeof(EepromRingHeader));
  TEST_ASSERT_EQUAL(22, sizeof(TelemetryRecord));
  TEST_ASSERT_EQUAL(26, sizeof(EventLogRecord));
  TEST_ASSERT_EQUAL(8, sizeof(EepromDumpHeader));
  TEST_ASSERT_EQUAL_UINT32(1024, MESHCORE_BACKUP_ADDR);
  TEST_ASSERT_EQUAL_UINT32(3584, TELEMETRY_HISTORY_ADDR);  // juste après la copie MeshCore (2560 octets)
  TEST_ASSERT_EQUAL_UINT32(114688, EVENT_LOG_ADDR);
  TEST_ASSERT_EQUAL_UINT32(131072, M24M01_SIZE_BYTES);
  // télémétrie et journal ne se chevauchent pas, et ne mordent pas sur Settings
  TEST_ASSERT_EQUAL_UINT32(M24M01_SIZE_BYTES - TELEMETRY_HISTORY_RESERVED_TAIL_BYTES, EVENT_LOG_ADDR);
  TEST_ASSERT_TRUE(TELEMETRY_HISTORY_ADDR >= sizeof(Settings));
}

// Codes d'événements déjà écrits en EEPROM : ne jamais renuméroter.
static void test_event_codes_stable_and_named() {
  TEST_ASSERT_EQUAL(0, EVENT_NONE);
  TEST_ASSERT_EQUAL(1, EVENT_WATCHDOG_REBOOT);
  TEST_ASSERT_EQUAL(2, EVENT_WATCHDOG_TOO_MANY_REBOOTS);
  TEST_ASSERT_EQUAL(3, EVENT_MPPT_SHUTDOWN_ALERT);
  TEST_ASSERT_EQUAL(4, EVENT_LOW_VOLTAGE_CUTOFF);
  TEST_ASSERT_EQUAL(5, EVENT_LOW_VOLTAGE_RESTORE);
  TEST_ASSERT_EQUAL(6, EVENT_RELAY_MANUAL_SET);
  TEST_ASSERT_EQUAL(7, EVENT_RELAY_MANUAL_CLEARED);
  TEST_ASSERT_EQUAL(8, EVENT_RADIO_RX_RESTARTED);
  TEST_ASSERT_EQUAL(9, EVENT_RADIO_REINIT);
  TEST_ASSERT_EQUAL(10, EVENT_RADIO_DEAD_REBOOT);
  TEST_ASSERT_EQUAL(11, EVENT_I2C_DEAD_REBOOT);
  TEST_ASSERT_EQUAL(12, EVENT_MESHCORE_RESTORED);
  // chaque code connu a un nom propre, distinct
  for (int a = EVENT_WATCHDOG_REBOOT; a <= EVENT_MESHCORE_RESTORED; a++) {
    TEST_ASSERT_TRUE_MESSAGE(strcmp(eventCodeName(a), "?") != 0, "code sans nom");
    for (int b = a + 1; b <= EVENT_MESHCORE_RESTORED; b++) {
      TEST_ASSERT_TRUE(strcmp(eventCodeName(a), eventCodeName(b)) != 0);
    }
  }
  TEST_ASSERT_EQUAL_STRING("?", eventCodeName(EVENT_NONE));
  TEST_ASSERT_EQUAL_STRING("?", eventCodeName(EVENT_MESHCORE_RESTORED + 1));
  TEST_ASSERT_EQUAL_STRING("?", eventCodeName(65535));
}

// ---------- begin ----------

static void test_begin_blank_eeprom_initialises() {
  SmallRing r(*eep);
  TEST_ASSERT_FALSE(r.isInitialized());
  TEST_ASSERT_TRUE(r.begin());
  TEST_ASSERT_TRUE(r.isInitialized());
  TEST_ASSERT_EQUAL_UINT16(kSlots, r.getMaxRecords());
  TEST_ASSERT_EQUAL_UINT16(0, r.getCount());
  EventLogRecord x;
  TEST_ASSERT_FALSE(r.readRecord(0, x));
}

static void test_begin_requires_initialised_eeprom() {
  M24M01Hal cold(i2c_bus);
  SmallRing r(cold);
  TEST_ASSERT_FALSE(r.begin());
  TEST_ASSERT_FALSE(r.isInitialized());
  TEST_ASSERT_FALSE(r.add(1));
}

static void test_begin_region_too_small() {
  SmallRing r(*eep, EVENT_LOG_ADDR + sizeof(EepromRingHeader) + sizeof(EventLogRecord) - 1);
  TEST_ASSERT_FALSE(r.begin());
  TEST_ASSERT_FALSE(r.isInitialized());
}

static void test_not_initialised_rejects_everything() {
  SmallRing r(*eep);
  EventLogRecord x;
  TEST_ASSERT_FALSE(r.add(1));
  TEST_ASSERT_FALSE(r.readRecord(0, x));
  TEST_ASSERT_EQUAL_UINT16(0, r.getCount());
}

// ---------- écriture / lecture ----------

static void test_append_and_read_in_order() {
  SmallRing r(*eep);
  TEST_ASSERT_TRUE(r.begin());
  for (uint32_t t = 1; t <= 3; t++) TEST_ASSERT_TRUE(r.add(t));
  TEST_ASSERT_EQUAL_UINT16(3, r.getCount());
  for (uint16_t i = 0; i < 3; i++) expectTag(r, i, i + 1);  // 0 = le plus ancien
  EventLogRecord x;
  TEST_ASSERT_FALSE(r.readRecord(3, x));
  TEST_ASSERT_FALSE(r.readRecord(65535, x));
}

static void test_exactly_full_then_wrap() {
  SmallRing r(*eep);
  TEST_ASSERT_TRUE(r.begin());
  for (uint32_t t = 1; t <= kSlots; t++) TEST_ASSERT_TRUE(r.add(t));
  TEST_ASSERT_EQUAL_UINT16(kSlots, r.getCount());
  for (uint16_t i = 0; i < kSlots; i++) expectTag(r, i, i + 1);

  TEST_ASSERT_TRUE(r.add(6));  // écrase le plus ancien
  TEST_ASSERT_EQUAL_UINT16(kSlots, r.getCount());
  for (uint16_t i = 0; i < kSlots; i++) expectTag(r, i, i + 2);
}

static void test_many_wraps_keep_chronological_window() {
  SmallRing r(*eep);
  TEST_ASSERT_TRUE(r.begin());
  const uint32_t total = kSlots * 3 + 2;  // 17
  for (uint32_t t = 1; t <= total; t++) {
    TEST_ASSERT_TRUE(r.add(t));
    const uint16_t expectCount = t < kSlots ? t : kSlots;
    TEST_ASSERT_EQUAL_UINT16(expectCount, r.getCount());
    // fenêtre glissante : toujours les expectCount derniers, dans l'ordre
    for (uint16_t i = 0; i < expectCount; i++) expectTag(r, i, t - expectCount + 1 + i);
  }
}

// Reboot : un nouvel objet relit l'en-tête et continue au bon endroit.
static void test_persistence_across_reboot_mid_wrap() {
  {
    SmallRing r(*eep);
    TEST_ASSERT_TRUE(r.begin());
    for (uint32_t t = 1; t <= 8; t++) TEST_ASSERT_TRUE(r.add(t));
  }
  SmallRing r2(*eep);
  TEST_ASSERT_TRUE(r2.begin());
  TEST_ASSERT_EQUAL_UINT16(kSlots, r2.getCount());
  for (uint16_t i = 0; i < kSlots; i++) expectTag(r2, i, 4 + i);
  TEST_ASSERT_TRUE(r2.add(9));
  for (uint16_t i = 0; i < kSlots; i++) expectTag(r2, i, 5 + i);
  SmallRing r3(*eep);
  TEST_ASSERT_TRUE(r3.begin());
  for (uint16_t i = 0; i < kSlots; i++) expectTag(r3, i, 5 + i);
}

static void test_persistence_partial_fill() {
  {
    SmallRing r(*eep);
    TEST_ASSERT_TRUE(r.begin());
    TEST_ASSERT_TRUE(r.add(1));
    TEST_ASSERT_TRUE(r.add(2));
  }
  SmallRing r2(*eep);
  TEST_ASSERT_TRUE(r2.begin());
  TEST_ASSERT_EQUAL_UINT16(2, r2.getCount());
  TEST_ASSERT_TRUE(r2.add(3));
  expectTag(r2, 0, 1);
  expectTag(r2, 2, 3);
}

// ---------- clear / enable ----------

static void test_clear() {
  SmallRing r(*eep);
  TEST_ASSERT_TRUE(r.begin());
  for (uint32_t t = 1; t <= 7; t++) TEST_ASSERT_TRUE(r.add(t));
  TEST_ASSERT_TRUE(r.clear());
  TEST_ASSERT_EQUAL_UINT16(0, r.getCount());
  EventLogRecord x;
  TEST_ASSERT_FALSE(r.readRecord(0, x));
  TEST_ASSERT_TRUE(r.add(100));
  TEST_ASSERT_EQUAL_UINT16(1, r.getCount());
  expectTag(r, 0, 100);

  SmallRing r2(*eep);  // l'effacement survit au reboot
  TEST_ASSERT_TRUE(r2.begin());
  TEST_ASSERT_EQUAL_UINT16(1, r2.getCount());
  expectTag(r2, 0, 100);
  TEST_ASSERT_TRUE(r2.clear());
  SmallRing r3(*eep);
  TEST_ASSERT_TRUE(r3.begin());
  TEST_ASSERT_EQUAL_UINT16(0, r3.getCount());
}

static void test_disabled_does_not_write() {
  SmallRing r(*eep);
  TEST_ASSERT_TRUE(r.begin());
  TEST_ASSERT_TRUE(r.isEnabled());
  r.setEnabled(false);
  TEST_ASSERT_FALSE(r.isEnabled());
  TEST_ASSERT_FALSE(r.add(1));
  TEST_ASSERT_EQUAL_UINT16(0, r.getCount());
  r.setEnabled(true);
  TEST_ASSERT_TRUE(r.add(2));
  TEST_ASSERT_EQUAL_UINT16(1, r.getCount());
  expectTag(r, 0, 2);
}

// La lecture reste possible quand l'écriture est désactivée.
static void test_disabled_still_readable() {
  SmallRing r(*eep);
  TEST_ASSERT_TRUE(r.begin());
  TEST_ASSERT_TRUE(r.add(1));
  r.setEnabled(false);
  expectTag(r, 0, 1);
}

// Écriture EEPROM en échec (bus mort, dossier disparu côté simulateur) : rien n'est compté.
static void test_write_failure_does_not_advance() {
  SmallRing r(*eep);
  TEST_ASSERT_TRUE(r.begin());
  TEST_ASSERT_TRUE(r.add(1));
  std::string cmd = std::string("rm -rf ") + kDir;
  TEST_ASSERT_EQUAL(0, system(cmd.c_str()));
  TEST_ASSERT_FALSE(r.add(2));
  TEST_ASSERT_EQUAL_UINT16(1, r.getCount());
  // une fois le bus revenu, l'écriture reprend sur le même slot sans trou
  eep->begin();
  TEST_ASSERT_TRUE(r.add(3));
  TEST_ASSERT_EQUAL_UINT16(2, r.getCount());
  expectTag(r, 1, 3);
}

// ---------- en-têtes corrompus ----------

static void test_header_wrong_magic_reinitialises() {
  writeHeader(0xDEADBEEF, EVENT_LOG_VERSION, 3, 4, kSlots);
  SmallRing r(*eep);
  TEST_ASSERT_TRUE(r.begin());
  TEST_ASSERT_EQUAL_UINT16(0, r.getCount());
  TEST_ASSERT_TRUE(r.add(1));
  expectTag(r, 0, 1);
}

static void test_header_wrong_version_reinitialises() {
  SmallRing old(*eep, kSmallEnd, 1);
  TEST_ASSERT_TRUE(old.begin());
  TEST_ASSERT_TRUE(old.add(1));
  SmallRing upgraded(*eep, kSmallEnd, 2);
  TEST_ASSERT_TRUE(upgraded.begin());
  TEST_ASSERT_EQUAL_UINT16(0, upgraded.getCount());
}

// La taille de l'anneau a changé (autre plan mémoire) : les anciens index n'ont plus de sens.
static void test_header_max_records_mismatch_reinitialises() {
  SmallRing big(*eep, EVENT_LOG_ADDR + sizeof(EepromRingHeader) + 8 * sizeof(EventLogRecord));
  TEST_ASSERT_TRUE(big.begin());
  for (uint32_t t = 1; t <= 6; t++) TEST_ASSERT_TRUE(big.add(t));
  SmallRing small(*eep);
  TEST_ASSERT_TRUE(small.begin());
  TEST_ASSERT_EQUAL_UINT16(0, small.getCount());
  TEST_ASSERT_TRUE(small.add(1));
  expectTag(small, 0, 1);
}

static void test_header_count_too_large_is_clamped() {
  SmallRing seed(*eep);
  TEST_ASSERT_TRUE(seed.begin());
  for (uint32_t t = 1; t <= kSlots; t++) TEST_ASSERT_TRUE(seed.add(t));  // index d'écriture = 0
  writeHeader(EVENT_LOG_MAGIC, EVENT_LOG_VERSION, 0, 60000, kSlots);
  SmallRing r(*eep);
  TEST_ASSERT_TRUE(r.begin());
  TEST_ASSERT_EQUAL_UINT16(kSlots, r.getCount());
  EventLogRecord x;
  TEST_ASSERT_FALSE(r.readRecord(kSlots, x));
  for (uint16_t i = 0; i < kSlots; i++) TEST_ASSERT_TRUE(r.readRecord(i, x));
}

static void test_header_write_index_out_of_range_is_wrapped() {
  SmallRing seed(*eep);
  TEST_ASSERT_TRUE(seed.begin());
  for (uint32_t t = 1; t <= kSlots; t++) TEST_ASSERT_TRUE(seed.add(t));
  writeHeader(EVENT_LOG_MAGIC, EVENT_LOG_VERSION, 12, 2, kSlots);  // 12 % 5 = 2 -> dernier = slot 1
  SmallRing r(*eep);
  TEST_ASSERT_TRUE(r.begin());
  TEST_ASSERT_EQUAL_UINT16(2, r.getCount());
  // aucune lecture hors de la zone de l'anneau, quel que soit l'index
  EventLogRecord x;
  TEST_ASSERT_TRUE(r.readRecord(0, x));
  TEST_ASSERT_TRUE(r.readRecord(1, x));
  TEST_ASSERT_TRUE(r.add(50));  // écrit slot 2, pas hors zone
  TEST_ASSERT_EQUAL_UINT16(3, r.getCount());
  expectTag(r, 2, 50);
}

static void test_header_all_ff_blank_eeprom_is_fresh() {
  // EEPROM vierge réelle : 0xFF partout
  EepromRingHeader blank;
  memset(&blank, 0xFF, sizeof(blank));
  TEST_ASSERT_TRUE(eep->write(EVENT_LOG_ADDR, (const uint8_t*)&blank, sizeof(blank)));
  SmallRing r(*eep);
  TEST_ASSERT_TRUE(r.begin());
  TEST_ASSERT_EQUAL_UINT16(0, r.getCount());
}

// ---------- lastRange / dumps ----------

static void test_last_range() {
  SmallRing r(*eep);
  TEST_ASSERT_TRUE(r.begin());
  for (uint32_t t = 1; t <= 4; t++) TEST_ASSERT_TRUE(r.add(t));
  uint16_t s, n;
  r.range(0, s, n);  TEST_ASSERT_EQUAL(0, s); TEST_ASSERT_EQUAL(4, n);   // 0 = tout
  r.range(1, s, n);  TEST_ASSERT_EQUAL(3, s); TEST_ASSERT_EQUAL(1, n);
  r.range(3, s, n);  TEST_ASSERT_EQUAL(1, s); TEST_ASSERT_EQUAL(3, n);
  r.range(4, s, n);  TEST_ASSERT_EQUAL(0, s); TEST_ASSERT_EQUAL(4, n);
  r.range(99, s, n); TEST_ASSERT_EQUAL(0, s); TEST_ASSERT_EQUAL(4, n);   // plus que disponible
}

static void test_dump_binary() {
  SmallRing r(*eep);
  TEST_ASSERT_TRUE(r.begin());
  for (uint32_t t = 1; t <= 7; t++) TEST_ASSERT_TRUE(r.add(t));  // fenêtre 3..7, rebouclé

  Capture all;
  r.dumpBinary(all);
  TEST_ASSERT_EQUAL(sizeof(EepromDumpHeader) + kSlots * sizeof(EventLogRecord), all.data.size());
  EepromDumpHeader h;
  memcpy(&h, all.data.data(), sizeof(h));
  TEST_ASSERT_EQUAL_UINT32(EVENT_LOG_MAGIC, h.magic);
  TEST_ASSERT_EQUAL_UINT16(sizeof(EventLogRecord), h.record_size);
  TEST_ASSERT_EQUAL_UINT16(kSlots, h.count);
  for (uint16_t i = 0; i < kSlots; i++) {
    EventLogRecord got, want = SmallRing::rec(3 + i);
    memcpy(&got, all.data.data() + sizeof(h) + i * sizeof(got), sizeof(got));
    TEST_ASSERT_EQUAL_MEMORY(&want, &got, sizeof(got));
  }

  Capture last2;
  r.dumpBinary(last2, 2);
  memcpy(&h, last2.data.data(), sizeof(h));
  TEST_ASSERT_EQUAL_UINT16(2, h.count);
  TEST_ASSERT_EQUAL(sizeof(h) + 2 * sizeof(EventLogRecord), last2.data.size());
  EventLogRecord got, want = SmallRing::rec(6);
  memcpy(&got, last2.data.data() + sizeof(h), sizeof(got));
  TEST_ASSERT_EQUAL_MEMORY(&want, &got, sizeof(got));

  Capture none;  // vide : en-tête seul, count = 0
  TEST_ASSERT_TRUE(r.clear());
  r.dumpBinary(none);
  TEST_ASSERT_EQUAL(sizeof(h), none.data.size());
  memcpy(&h, none.data.data(), sizeof(h));
  TEST_ASSERT_EQUAL_UINT16(0, h.count);
}

// ---------- EventLogHistory ----------

static void test_event_log_full_size_and_fields() {
  EventLogHistory log(*eep);
  TEST_ASSERT_TRUE(log.begin());
  TEST_ASSERT_EQUAL_UINT16((EVENT_LOG_RESERVED_BYTES - sizeof(EepromRingHeader)) / sizeof(EventLogRecord), log.getMaxRecords());

  rtc_clock.setCurrentTime(1700000000);
  TEST_ASSERT_TRUE(log.log(EVENT_LOW_VOLTAGE_CUTOFF, 2, 11650, -5, 6, 7));
  TEST_ASSERT_TRUE(log.log(EVENT_WATCHDOG_REBOOT));
  EventLogRecord a, b;
  TEST_ASSERT_TRUE(log.readRecord(0, a));
  TEST_ASSERT_TRUE(log.readRecord(1, b));
  TEST_ASSERT_EQUAL_UINT16(EVENT_LOW_VOLTAGE_CUTOFF, a.code);
  TEST_ASSERT_EQUAL_INT32(2, a.data0);
  TEST_ASSERT_EQUAL_INT32(11650, a.data1);
  TEST_ASSERT_EQUAL_INT32(-5, a.data2);
  TEST_ASSERT_EQUAL_INT32(6, a.data3);
  TEST_ASSERT_EQUAL_INT32(7, a.data4);
  TEST_ASSERT_TRUE(a.timestamp >= 1700000000 && a.timestamp < 1700000100);
  TEST_ASSERT_EQUAL_UINT16(EVENT_WATCHDOG_REBOOT, b.code);
  TEST_ASSERT_EQUAL_INT32(0, b.data0);
  TEST_ASSERT_TRUE(b.timestamp >= a.timestamp);

  EventLogHistory again(*eep);  // persistance
  TEST_ASSERT_TRUE(again.begin());
  TEST_ASSERT_EQUAL_UINT16(2, again.getCount());
}

static void test_event_log_wraps_at_capacity() {
  EventLogHistory log(*eep);
  TEST_ASSERT_TRUE(log.begin());
  const uint16_t cap = log.getMaxRecords();
  for (uint32_t i = 0; i < (uint32_t)cap + 5; i++) {
    TEST_ASSERT_TRUE(log.log(EVENT_RELAY_MANUAL_SET, (int32_t)i));
  }
  TEST_ASSERT_EQUAL_UINT16(cap, log.getCount());
  EventLogRecord r;
  TEST_ASSERT_TRUE(log.readRecord(0, r));
  TEST_ASSERT_EQUAL_INT32(5, r.data0);                 // les 5 plus anciens ont été écrasés
  TEST_ASSERT_TRUE(log.readRecord(cap - 1, r));
  TEST_ASSERT_EQUAL_INT32(cap + 4, r.data0);
  TEST_ASSERT_FALSE(log.readRecord(cap, r));

  // l'anneau du journal ne déborde pas sur la fin de l'EEPROM : l'adresse max reste < 128 Ko
  TEST_ASSERT_TRUE(EVENT_LOG_ADDR + sizeof(EepromRingHeader) + (uint32_t)cap * sizeof(EventLogRecord) <= M24M01_SIZE_BYTES);
}

static void test_event_log_dump_text() {
  EventLogHistory log(*eep);
  TEST_ASSERT_TRUE(log.begin());
  TEST_ASSERT_TRUE(log.log(EVENT_RADIO_REINIT, 2, 0, 0, 0, 0));
  TEST_ASSERT_TRUE(log.log(EVENT_I2C_DEAD_REBOOT, 600, -1, 0, 0, 0));

  Capture c;
  log.dump(c);
  TEST_ASSERT_NOT_NULL(strstr(c.data.c_str(), "--- Historique: 2/629 records ---\n"));
  TEST_ASSERT_NOT_NULL(strstr(c.data.c_str(), "date,code,data0,data1,data2,data3,data4\n"));
  TEST_ASSERT_NOT_NULL(strstr(c.data.c_str(), ",RADIO_REINIT,2,0,0,0,0\n"));
  TEST_ASSERT_NOT_NULL(strstr(c.data.c_str(), ",I2C_DEAD_REBOOT,600,-1,0,0,0\n"));

  Capture last;  // dernier seul, sans en-tête (réponse radio distante)
  log.dump(last, 1, false);
  TEST_ASSERT_NULL(strstr(last.data.c_str(), "---"));
  TEST_ASSERT_NULL(strstr(last.data.c_str(), "RADIO_REINIT"));
  TEST_ASSERT_NOT_NULL(strstr(last.data.c_str(), "I2C_DEAD_REBOOT"));
  int lines = 0;
  for (char ch : last.data) lines += (ch == '\n');
  TEST_ASSERT_EQUAL(1, lines);

  // code inconnu (journal d'une version plus récente) : affiché '?', pas de plantage
  TEST_ASSERT_TRUE(log.log(999, 1));
  Capture unk;
  log.dump(unk, 1, false);
  TEST_ASSERT_NOT_NULL(strstr(unk.data.c_str(), ",?,1,"));
}

// ---------- TelemetryHistory ----------

static TelemetryData sample(float bat_mv, float temp_in, float hum_in, float temp_out) {
  TelemetryData t{};
  t.battery_mppt = {bat_mv, -250.0f};
  t.solar_mppt = {18200.0f, 410.0f};
  t.weather_inside.base = {temp_in, hum_in};
  t.weather_outside.base = {temp_out, 55.0f};
  t.weather_outside.is_valid = true;
  return t;
}

static void test_telemetry_capacity_and_record_conversion() {
  TelemetryHistory h(*eep);
  TEST_ASSERT_TRUE(h.begin());
  TEST_ASSERT_EQUAL_UINT16((EVENT_LOG_ADDR - TELEMETRY_HISTORY_ADDR - sizeof(EepromRingHeader)) / sizeof(TelemetryRecord),
                           h.getMaxRecords());
  rtc_clock.setCurrentTime(1700000000);
  TEST_ASSERT_TRUE(h.record(sample(12800.0f, 21.5f, 48.0f, -12.34f)));
  TelemetryRecord r;
  TEST_ASSERT_TRUE(h.readRecord(0, r));
  TEST_ASSERT_EQUAL_INT16(12800, r.battery.voltage_mv);
  TEST_ASSERT_EQUAL_INT16(-250, r.battery.current_ma);
  TEST_ASSERT_EQUAL_INT16(18200, r.solar.voltage_mv);
  TEST_ASSERT_EQUAL_INT16(410, r.solar.current_ma);
  TEST_ASSERT_EQUAL_INT16(215, r.weather_inside.temperature_c10);
  TEST_ASSERT_EQUAL_UINT8(48, r.weather_inside.humidity);
  TEST_ASSERT_EQUAL_INT16(-123, r.weather_outside.temperature_c10);  // négatif conservé
  TEST_ASSERT_EQUAL_UINT8(55, r.weather_outside.humidity);
  TEST_ASSERT_TRUE(r.timestamp >= 1700000000 && r.timestamp < 1700000100);
}

// Station extérieure muette : sentinelle explicite, pas un 0,0 °C / 0 % qui ressemblerait à une mesure.
static void test_telemetry_outside_invalid_records_sentinel() {
  TelemetryHistory h(*eep);
  TEST_ASSERT_TRUE(h.begin());
  TelemetryData t = sample(12800.0f, 21.5f, 48.0f, 12.0f);
  t.weather_outside.is_valid = false;
  TEST_ASSERT_TRUE(h.record(t));
  TelemetryRecord r;
  TEST_ASSERT_TRUE(h.readRecord(0, r));
  TEST_ASSERT_EQUAL_INT16(INT16_MIN, r.weather_outside.temperature_c10);
  TEST_ASSERT_EQUAL_UINT8(0xFF, r.weather_outside.humidity);
  TEST_ASSERT_EQUAL_INT16(215, r.weather_inside.temperature_c10);  // l'intérieur reste enregistré
  Capture c;
  h.dump(c, 0, false);
  TEST_ASSERT_NOT_NULL(strstr(c.data.c_str(), ",21.5,48,,,"));  // champs vides dans le CSV
}

// Les deux anneaux partagent l'EEPROM : écrire dans l'un ne corrompt pas l'autre.
static void test_telemetry_and_event_log_are_independent() {
  TelemetryHistory h(*eep);
  EventLogHistory log(*eep);
  TEST_ASSERT_TRUE(h.begin());
  TEST_ASSERT_TRUE(log.begin());
  for (int i = 0; i < 20; i++) TEST_ASSERT_TRUE(h.record(sample(12000.0f + i, 20.0f, 50.0f, 5.0f)));
  for (int i = 0; i < 10; i++) TEST_ASSERT_TRUE(log.log(EVENT_RELAY_MANUAL_SET, i));
  TEST_ASSERT_EQUAL_UINT16(20, h.getCount());
  TEST_ASSERT_EQUAL_UINT16(10, log.getCount());
  TelemetryRecord t;
  EventLogRecord e;
  TEST_ASSERT_TRUE(h.readRecord(19, t));
  TEST_ASSERT_EQUAL_INT16(12019, t.battery.voltage_mv);
  TEST_ASSERT_TRUE(log.readRecord(9, e));
  TEST_ASSERT_EQUAL_INT32(9, e.data0);

  TEST_ASSERT_TRUE(h.clear());
  TEST_ASSERT_EQUAL_UINT16(10, log.getCount());
  EventLogHistory log2(*eep);
  TEST_ASSERT_TRUE(log2.begin());
  TEST_ASSERT_EQUAL_UINT16(10, log2.getCount());
}

static void test_telemetry_dump_text_and_binary() {
  TelemetryHistory h(*eep);
  TEST_ASSERT_TRUE(h.begin());
  TEST_ASSERT_TRUE(h.record(sample(12800.0f, 21.5f, 48.0f, -12.3f)));
  TEST_ASSERT_TRUE(h.record(sample(12700.0f, 22.0f, 47.0f, -12.0f)));

  Capture c;
  h.dump(c);
  TEST_ASSERT_NOT_NULL(strstr(c.data.c_str(), "date,bat_mV,bat_mA,sol_mV,sol_mA,temp_in,hum_in,temp_out,hum_out,uptime\n"));
  TEST_ASSERT_NOT_NULL(strstr(c.data.c_str(), ",12800,-250,18200,410,21.5,48,-12.3,55,"));
  TEST_ASSERT_NOT_NULL(strstr(c.data.c_str(), ",12700,-250,18200,410,22.0,47,-12.0,55,"));

  Capture one;
  h.dump(one, 1, false);
  TEST_ASSERT_NULL(strstr(one.data.c_str(), "12800"));
  TEST_ASSERT_NOT_NULL(strstr(one.data.c_str(), "12700"));

  Capture bin;
  h.dumpBinary(bin);
  TEST_ASSERT_EQUAL(sizeof(EepromDumpHeader) + 2 * sizeof(TelemetryRecord), bin.data.size());
  EepromDumpHeader hd;
  memcpy(&hd, bin.data.data(), sizeof(hd));
  TEST_ASSERT_EQUAL_UINT32(TELEMETRY_HISTORY_MAGIC, hd.magic);
  TEST_ASSERT_EQUAL_UINT16(22, hd.record_size);
  TEST_ASSERT_EQUAL_UINT16(2, hd.count);
}

// Rebouclage de l'historique pleine taille (~5400 slots).
static void test_telemetry_full_ring_wraps() {
  TelemetryHistory h(*eep);
  TEST_ASSERT_TRUE(h.begin());
  const uint16_t cap = h.getMaxRecords();
  for (uint32_t i = 0; i < (uint32_t)cap + 3; i++) {
    TEST_ASSERT_TRUE(h.record(sample(10000.0f + (i % 20000), 20.0f, 50.0f, 5.0f)));
  }
  TEST_ASSERT_EQUAL_UINT16(cap, h.getCount());
  TelemetryRecord r;
  TEST_ASSERT_TRUE(h.readRecord(0, r));
  TEST_ASSERT_EQUAL_INT16(10003, r.battery.voltage_mv);
  TEST_ASSERT_TRUE(h.readRecord(cap - 1, r));
  TEST_ASSERT_EQUAL_INT16((int16_t)(10000 + ((cap + 2) % 20000)), r.battery.voltage_mv);

  TelemetryHistory again(*eep);
  TEST_ASSERT_TRUE(again.begin());
  TEST_ASSERT_EQUAL_UINT16(cap, again.getCount());
  TEST_ASSERT_TRUE(again.readRecord(0, r));
  TEST_ASSERT_EQUAL_INT16(10003, r.battery.voltage_mv);
}

int main() {
  if (!mkdtemp(kDir)) return 2;
  UNITY_BEGIN();
  RUN_TEST(test_layout_constants);
  RUN_TEST(test_event_codes_stable_and_named);
  RUN_TEST(test_begin_blank_eeprom_initialises);
  RUN_TEST(test_begin_requires_initialised_eeprom);
  RUN_TEST(test_begin_region_too_small);
  RUN_TEST(test_not_initialised_rejects_everything);
  RUN_TEST(test_append_and_read_in_order);
  RUN_TEST(test_exactly_full_then_wrap);
  RUN_TEST(test_many_wraps_keep_chronological_window);
  RUN_TEST(test_persistence_across_reboot_mid_wrap);
  RUN_TEST(test_persistence_partial_fill);
  RUN_TEST(test_clear);
  RUN_TEST(test_disabled_does_not_write);
  RUN_TEST(test_disabled_still_readable);
  RUN_TEST(test_write_failure_does_not_advance);
  RUN_TEST(test_header_wrong_magic_reinitialises);
  RUN_TEST(test_header_wrong_version_reinitialises);
  RUN_TEST(test_header_max_records_mismatch_reinitialises);
  RUN_TEST(test_header_count_too_large_is_clamped);
  RUN_TEST(test_header_write_index_out_of_range_is_wrapped);
  RUN_TEST(test_header_all_ff_blank_eeprom_is_fresh);
  RUN_TEST(test_last_range);
  RUN_TEST(test_dump_binary);
  RUN_TEST(test_event_log_full_size_and_fields);
  RUN_TEST(test_event_log_wraps_at_capacity);
  RUN_TEST(test_event_log_dump_text);
  RUN_TEST(test_telemetry_capacity_and_record_conversion);
  RUN_TEST(test_telemetry_outside_invalid_records_sentinel);
  RUN_TEST(test_telemetry_and_event_log_are_independent);
  RUN_TEST(test_telemetry_dump_text_and_binary);
  RUN_TEST(test_telemetry_full_ring_wraps);
  int r = UNITY_END();
  std::string cmd = std::string("rm -rf ") + kDir;
  if (system(cmd.c_str()) != 0) return 2;
  return r;
}
