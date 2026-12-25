#include <unity.h>
#include <string.h>
#include <string>
#include <stdlib.h>
#include <unistd.h>
#include "tasks/tasks.h"
#include "hal/Telemetry.h"
#include "config/Settings.h"
#include "SimWorld.h"
#include "radio/aprs/AprsDispatcher.h"
#include <FineOffsetWH65B.h>

extern TelemetryData telemetry;
extern Settings settings;
extern AprsDispatcher aprs_dispatcher;

void setUp() {}
void tearDown() {}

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

// Trame valide : tempRaw = (T + 40) * 10.
static void frame(uint8_t* b, int tempRaw, int hum) {
  memset(b, 0, WH65B_PAYLOAD_LEN);
  b[0] = 0x24; b[1] = 0x42;
  b[2] = 90;                                   // direction 90
  b[3] = 0x10 | ((tempRaw >> 8) & 7);          // bit 8 vitesse moyenne = 1 -> raw 256+b[6]
  b[4] = tempRaw & 0xFF;
  b[5] = hum;
  b[6] = 8;                                    // vent moyen raw 264
  b[7] = 10;                                   // rafale raw 10
  b[8] = 0; b[9] = 100;                        // pluie 100 basculements
  b[10] = 0x01; b[11] = 0xF4;                  // UV raw 500 -> UVI 1
  b[12] = 0; b[13] = 0x03; b[14] = 0xE8;       // 1000 -> 100.0 lux
  seal(b);
}

static void push(const uint8_t* b) {
  auto& w = SimWorld::instance();
  std::lock_guard<std::mutex> l(w.mutex);
  RxQueueEntry e;
  e.data.assign(b, b + WH65B_PAYLOAD_LEN);
  w.fsk_rx_queue.push_back(std::move(e));
}

static bool waitValid(unsigned long ms) {
  unsigned long t0 = millis();
  while (millis() - t0 < ms) {
    if (telemetry.weather_outside.is_valid) return true;
    delay(20);
  }
  return false;
}

static size_t fskTxCount() {
  auto& w = SimWorld::instance();
  std::lock_guard<std::mutex> l(w.mutex);
  size_t n = 0;
  for (auto& e : w.fsk_log) if (e.tx) n++;
  return n;
}

static bool started = false;
static bool slowGate() {
  if (!started) {
    settings.weather.wh65b_enabled = true;
    settings.weather.wh65b_rx_timeout_ms = 300;
    settings.weather.wh65b_interval_ms = 200;
    settings.weather.resend_enabled = false;
    settings.weather.resend_delay_ms = 10;
    settings.weather.resend_power_dbm = 5;
    xTaskCreate(taskAprsLoop, "aprs", 0, nullptr, 1, nullptr);
    started = true;
  }
  return true;
}

static void test_valid_frame_fills_telemetry() {
  if (!slowGate()) return;
  uint8_t b[WH65B_PAYLOAD_LEN];
  frame(b, 600, 55);  // 20.0 C
  push(b);
  TEST_ASSERT_TRUE_MESSAGE(waitValid(5000), "trame non prise en compte");
  TEST_ASSERT_EQUAL(90, telemetry.weather_outside.wind_dir_deg);
  TEST_ASSERT_FLOAT_WITHIN(0.01f, 264 * 0.125f * 0.51f, telemetry.weather_outside.wind_avg_ms);
  TEST_ASSERT_FLOAT_WITHIN(0.01f, 10 * 0.51f, telemetry.weather_outside.wind_max_ms);
  TEST_ASSERT_FLOAT_WITHIN(0.01f, 100 * 0.254f, telemetry.weather_outside.rain_mm);
  TEST_ASSERT_FLOAT_WITHIN(0.1f, 100.0f, telemetry.weather_outside.light_lux);
  TEST_ASSERT_EQUAL(1, telemetry.weather_outside.uv_index);
}

// AprsEventHandler::fillWeatherData lit weather_outside.base.* : si la tâche ne les
// renseigne pas, l'APRS annonce 32 F / 0 % dès que la station est valide.
static void test_valid_frame_stores_temperature_and_humidity() {
  if (!slowGate()) return;
  TEST_ASSERT_FLOAT_WITHIN(0.01f, 20.0f, telemetry.weather_outside.base.temperature_c);
  TEST_ASSERT_FLOAT_WITHIN(0.01f, 55.0f, telemetry.weather_outside.base.humidity);
}

static void test_bad_crc_and_out_of_range_rejected() {
  if (!slowGate()) return;
  telemetry.weather_outside = {};
  uint8_t b[WH65B_PAYLOAD_LEN];
  frame(b, 600, 55);
  b[15] ^= 0xFF;  // CRC faux
  push(b);
  frame(b, 1150, 55);  // 75 C : hors limites (>= 70)
  push(b);
  frame(b, 2047, 55);  // température absente (NaN) : rejetée
  push(b);
  delay(2000);
  TEST_ASSERT_FALSE(telemetry.weather_outside.is_valid);

  frame(b, 1100, 55);  // 70.0 C pile : rejeté (>= 70)
  push(b);
  delay(1000);
  TEST_ASSERT_FALSE(telemetry.weather_outside.is_valid);

  frame(b, 50, 55);    // -35 C : accepté (WH65B mesure jusqu'à -40 C)
  push(b);
  TEST_ASSERT_TRUE(waitValid(3000));
  TEST_ASSERT_FLOAT_WITHIN(0.01f, -35.0f, telemetry.weather_outside.base.temperature_c);
}

static void test_relay_only_valid_frames_when_enabled() {
  if (!slowGate()) return;
  settings.weather.resend_enabled = true;
  size_t before = fskTxCount();
  uint8_t b[WH65B_PAYLOAD_LEN];
  frame(b, 600, 55);
  b[15] ^= 0x01;
  push(b);  // CRC faux : pas de relais
  delay(1500);
  TEST_ASSERT_EQUAL(before, fskTxCount());

  frame(b, 600, 55);
  push(b);
  delay(1500);
  TEST_ASSERT_EQUAL(before + 1, fskTxCount());
  {
    auto& w = SimWorld::instance();
    std::lock_guard<std::mutex> l(w.mutex);
    TEST_ASSERT_EQUAL_UINT8_ARRAY(b, w.fsk_log.back().data.data(), WH65B_PAYLOAD_LEN);
  }

  settings.weather.resend_enabled = false;
  delay(500);
  before = fskTxCount();
  push(b);
  delay(1500);
  TEST_ASSERT_EQUAL(before, fskTxCount());
}

static bool aprsSent(const char* text) {
  auto& w = SimWorld::instance();
  std::lock_guard<std::mutex> l(w.mutex);
  for (auto& e : w.aprs_log) {
    if (e.tx && std::string(e.data.begin(), e.data.end()) == text) return true;
  }
  return false;
}

// Une seule tâche tient la radio : un paquet demandé pendant l'écoute FSK part après, jamais au milieu.
static void test_aprs_packet_waits_end_of_listen() {
  settings.weather.wh65b_rx_timeout_ms = 1500;
  auto& w = SimWorld::instance();
  for (int i = 0; i < 300 && w.fsk_mode; i++) delay(10);   // fin de l'écoute en cours
  for (int i = 0; i < 300 && !w.fsk_mode; i++) delay(10);  // début de la suivante
  TEST_ASSERT_TRUE(w.fsk_mode);
  TEST_ASSERT_TRUE(aprs_dispatcher.send((const uint8_t*)"attente", 7, AprsPriority::AckMessage));
  delay(500);
  TEST_ASSERT_TRUE(w.fsk_mode);
  TEST_ASSERT_FALSE(aprsSent("attente"));
  bool sent = false;
  for (int i = 0; i < 300 && !sent; i++) { delay(10); sent = aprsSent("attente"); }
  TEST_ASSERT_TRUE(sent);
}

int main() {
  UNITY_BEGIN();
  RUN_TEST(test_valid_frame_fills_telemetry);
  RUN_TEST(test_valid_frame_stores_temperature_and_humidity);
  RUN_TEST(test_bad_crc_and_out_of_range_rejected);
  RUN_TEST(test_relay_only_valid_frames_when_enabled);
  RUN_TEST(test_aprs_packet_waits_end_of_listen);
  int r = UNITY_END();
  fflush(stdout);
  _exit(r);
}
