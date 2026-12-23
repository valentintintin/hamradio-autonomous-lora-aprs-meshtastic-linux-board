#include <unity.h>
#include <math.h>
#include <string.h>
#include <FineOffsetWH65B.h>

void setUp() {}
void tearDown() {}

// CRC-8 poly 0x31 init 0 sur 15 octets, checksum = somme des 16 premiers.
static void seal(uint8_t* b) {
  uint8_t crc = 0;
  for (int i = 0; i < 15; i++) {
    crc ^= b[i];
    for (int j = 0; j < 8; j++) crc = (crc & 0x80) ? (uint8_t)((crc << 1) ^ 0x31) : (uint8_t)(crc << 1);
  }
  b[15] = crc;
  uint8_t sum = 0;
  for (int i = 0; i < 16; i++) sum += b[i];
  b[16] = sum;
}

// Trame "toutes valeurs absentes" valide.
static void blank(uint8_t* b) {
  memset(b, 0, WH65B_PAYLOAD_LEN);
  b[0] = 0x24;
  b[1] = 0x5A;
  b[2] = 0xFF; b[3] = 0x80 | 0x10 | 0x07;  // dir 0x1FF, vent 0x1FF, temp 0x7FF
  b[4] = 0xFF;
  b[5] = 0xFF;
  b[6] = 0xFF;
  b[7] = 0xFF;
  b[10] = b[11] = 0xFF;
  b[12] = b[13] = b[14] = 0xFF;
  seal(b);
}

static void test_valid_all_missing() {
  uint8_t b[WH65B_PAYLOAD_LEN];
  blank(b);
  WH65BData d = FineOffsetWH65B::decode(b);
  TEST_ASSERT_TRUE(d.crc_ok);
  TEST_ASSERT_EQUAL(0x5A, d.id);
  TEST_ASSERT_EQUAL(-1, d.wind_dir_deg);
  TEST_ASSERT_TRUE(isnan(d.temperature_C));
  TEST_ASSERT_EQUAL(-1, d.humidity);
  TEST_ASSERT_TRUE(isnan(d.wind_avg_m_s));
  TEST_ASSERT_TRUE(isnan(d.wind_max_m_s));
  TEST_ASSERT_EQUAL(-1, d.uv);
  TEST_ASSERT_EQUAL(0, d.uvi);
  TEST_ASSERT_TRUE(isnan(d.light_lux));
}

static void test_bad_family() {
  uint8_t b[WH65B_PAYLOAD_LEN];
  blank(b);
  b[0] = 0x25;
  seal(b);  // CRC/checksum cohérents : seul le code famille est faux
  TEST_ASSERT_FALSE(FineOffsetWH65B::decode(b).crc_ok);
}

static void test_bad_crc_and_checksum() {
  uint8_t b[WH65B_PAYLOAD_LEN];
  blank(b);
  b[5] ^= 0x01;  // un bit de donnée change : CRC et somme faux
  TEST_ASSERT_FALSE(FineOffsetWH65B::decode(b).crc_ok);

  blank(b);
  b[15] ^= 0x01;
  b[16] ^= 0x01;  // somme restée cohérente avec b[15] modifié, CRC faux
  TEST_ASSERT_FALSE(FineOffsetWH65B::decode(b).crc_ok);

  blank(b);
  b[16] ^= 0x01;  // CRC bon, somme fausse
  TEST_ASSERT_FALSE(FineOffsetWH65B::decode(b).crc_ok);
}

static void test_temperature_and_battery() {
  uint8_t b[WH65B_PAYLOAD_LEN];
  blank(b);
  // 20.0 C -> raw 600 = 0x258 ; batterie faible (bit 0x08)
  b[3] = 0x80 | 0x10 | 0x08 | 0x02;
  b[4] = 0x58;
  seal(b);
  WH65BData d = FineOffsetWH65B::decode(b);
  TEST_ASSERT_TRUE(d.crc_ok);
  TEST_ASSERT_FALSE(d.battery_ok);
  TEST_ASSERT_FLOAT_WITHIN(0.01f, 20.0f, d.temperature_C);

  // -10.0 C -> raw 300 = 0x12C ; batterie OK
  b[3] = 0x80 | 0x10 | 0x01;
  b[4] = 0x2C;
  seal(b);
  d = FineOffsetWH65B::decode(b);
  TEST_ASSERT_TRUE(d.battery_ok);
  TEST_ASSERT_FLOAT_WITHIN(0.01f, -10.0f, d.temperature_C);

  // raw 0 -> -40.0 C (minimum)
  b[3] = 0x80 | 0x10;
  b[4] = 0x00;
  seal(b);
  TEST_ASSERT_FLOAT_WITHIN(0.01f, -40.0f, FineOffsetWH65B::decode(b).temperature_C);
}

static void test_humidity_and_wind_dir() {
  uint8_t b[WH65B_PAYLOAD_LEN];
  blank(b);
  b[5] = 87;
  b[2] = 0x2D; b[3] = 0x10 | 0x07;  // dir 45 (bit 8 = 0), temp haute 7 -> 0x7FF absent
  seal(b);
  WH65BData d = FineOffsetWH65B::decode(b);
  TEST_ASSERT_EQUAL(87, d.humidity);
  TEST_ASSERT_EQUAL(45, d.wind_dir_deg);

  b[2] = 0x2D; b[3] = 0x80 | 0x10 | 0x07;  // bit 8 de la direction : 0x12D = 301
  seal(b);
  TEST_ASSERT_EQUAL(301, FineOffsetWH65B::decode(b).wind_dir_deg);

  b[2] = 0x00; b[3] = 0x10 | 0x07;  // 0 degré (nord) est valide, pas "absent"
  seal(b);
  TEST_ASSERT_EQUAL(0, FineOffsetWH65B::decode(b).wind_dir_deg);
}

static void test_wind_speed() {
  uint8_t b[WH65B_PAYLOAD_LEN];
  blank(b);
  b[3] = 0x07; b[6] = 80; b[7] = 20;  // moyenne raw 80 (bit 8 = 0), rafale raw 20
  seal(b);
  WH65BData d = FineOffsetWH65B::decode(b);
  TEST_ASSERT_FLOAT_WITHIN(0.001f, 80 * 0.125f * 0.51f, d.wind_avg_m_s);
  TEST_ASSERT_FLOAT_WITHIN(0.001f, 20 * 0.51f, d.wind_max_m_s);

  b[3] = 0x10 | 0x07; b[6] = 0x00;  // moyenne raw 0x100 : bit 8 vient de b[3]
  seal(b);
  TEST_ASSERT_FLOAT_WITHIN(0.001f, 256 * 0.125f * 0.51f, FineOffsetWH65B::decode(b).wind_avg_m_s);

  b[3] = 0x07; b[6] = 0x00; b[7] = 0x00;  // calme plat : 0, pas "absent"
  seal(b);
  d = FineOffsetWH65B::decode(b);
  TEST_ASSERT_EQUAL_FLOAT(0.0f, d.wind_avg_m_s);
  TEST_ASSERT_EQUAL_FLOAT(0.0f, d.wind_max_m_s);
}

static void test_rain() {
  uint8_t b[WH65B_PAYLOAD_LEN];
  blank(b);
  b[8] = 0x01; b[9] = 0x00;  // 256 basculements
  seal(b);
  TEST_ASSERT_FLOAT_WITHIN(0.001f, 256 * 0.254f, FineOffsetWH65B::decode(b).rainfall_mm);
  b[8] = 0xFF; b[9] = 0xFF;  // compteur plein (65535) : valeur, pas "absent"
  seal(b);
  TEST_ASSERT_FLOAT_WITHIN(0.01f, 65535 * 0.254f, FineOffsetWH65B::decode(b).rainfall_mm);
}

static void test_uv_index_boundaries() {
  uint8_t b[WH65B_PAYLOAD_LEN];
  blank(b);
  struct { int raw, uvi; } cases[] = {
    {0, 0}, {432, 0}, {433, 1}, {851, 1}, {852, 2}, {5029, 12}, {5030, 13}, {0xFFFE, 13},
  };
  for (auto& c : cases) {
    b[10] = c.raw >> 8; b[11] = c.raw & 0xFF;
    seal(b);
    WH65BData d = FineOffsetWH65B::decode(b);
    TEST_ASSERT_EQUAL_MESSAGE(c.raw, d.uv, "uv brut");
    TEST_ASSERT_EQUAL_MESSAGE(c.uvi, d.uvi, "uvi");
  }
}

static void test_light() {
  uint8_t b[WH65B_PAYLOAD_LEN];
  blank(b);
  b[12] = 0x01; b[13] = 0x86; b[14] = 0xA0;  // 100000 -> 10000.0 lux
  seal(b);
  TEST_ASSERT_FLOAT_WITHIN(0.5f, 10000.0f, FineOffsetWH65B::decode(b).light_lux);
  b[12] = b[13] = b[14] = 0;  // nuit : 0 lux valide
  seal(b);
  TEST_ASSERT_EQUAL_FLOAT(0.0f, FineOffsetWH65B::decode(b).light_lux);
}

// Trame captée au SDR sur la station réelle : elle fige le format (synchro 2D D4 retirée).
static void test_real_station_frame() {
  const uint8_t b[WH65B_PAYLOAD_LEN] = {0x24, 0x9A, 0xDE, 0x02, 0x52, 0x38, 0x00, 0x00, 0x00,
                                        0x00, 0x00, 0x01, 0x00, 0x00, 0x00, 0x6F, 0x98};
  WH65BData d = FineOffsetWH65B::decode(b);
  TEST_ASSERT_TRUE(d.crc_ok);
  TEST_ASSERT_EQUAL(0x9A, d.id);
  TEST_ASSERT_FLOAT_WITHIN(0.05f, 19.4f, d.temperature_C);
  TEST_ASSERT_EQUAL(56, d.humidity);
  TEST_ASSERT_EQUAL(222, d.wind_dir_deg);
}

int main() {
  UNITY_BEGIN();
  RUN_TEST(test_valid_all_missing);
  RUN_TEST(test_bad_family);
  RUN_TEST(test_bad_crc_and_checksum);
  RUN_TEST(test_temperature_and_battery);
  RUN_TEST(test_humidity_and_wind_dir);
  RUN_TEST(test_wind_speed);
  RUN_TEST(test_rain);
  RUN_TEST(test_uv_index_boundaries);
  RUN_TEST(test_light);
  RUN_TEST(test_real_station_frame);
  return UNITY_END();
}
