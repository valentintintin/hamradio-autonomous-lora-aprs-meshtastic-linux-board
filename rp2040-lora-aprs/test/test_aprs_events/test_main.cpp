// AprsEventHandler : routage des messages APRS vers CommandHandler, remplissage
// télémétrie / météo / statut batterie.
#include <unity.h>
#include <string>
#include <vector>
#include <math.h>
#include "radio/aprs/AprsEventHandler.h"
#include "cli/CommandHandler.h"
#include "hal/chargers/ChargeControllerHal.h"
#include "config/Settings.h"
#include "SimWorld.h"

extern Settings settings;
extern TelemetryData telemetry;
extern AprsDispatcher aprs_dispatcher;
extern ChargeControllerHal* active_charger;
extern CommandHandler command_handler;

struct FakeCharger : ChargeControllerHal {
  bool ok = true;
  float soc = 100;
  bool begin() override { return true; }
  bool query(TelemetryData&) override { return true; }
  bool isInitialized() const override { return true; }
  bool getSoc(const TelemetryData&, float& s) const override { if (!ok) return false; s = soc; return true; }
};
static FakeCharger charger;

static AprsEventHandler handler;
static std::vector<std::string> tx_frames;

static void pump(unsigned min_ms) {
  unsigned long start = millis();
  for (;;) {
    aprs_dispatcher.loop();
    delay(1);
    if (aprs_dispatcher.msUntilNextAction(millis()) > 5000 && millis() - start >= min_ms) break;
    if (millis() - start > 3000) break;
  }
  auto& w = SimWorld::instance();
  std::lock_guard<std::mutex> lk(w.mutex);
  for (auto& e : w.aprs_log)
    if (e.tx && e.data.size() > 3) tx_frames.push_back(std::string((const char*)e.data.data() + 3, e.data.size() - 3));
  w.aprs_log.clear();
}

void setUp() {
  settings.aprs = {};
  strcpy(settings.aprs.callsign, "F4ABC-1");
  strcpy(settings.aprs.destination, "APLRT1");
  strcpy(settings.aprs.path, "WIDE1-1");
  telemetry = {};
  active_charger = &charger;
  charger = FakeCharger();
  tx_frames.clear();
  pump(0);
  tx_frames.clear();
}
void tearDown() { active_charger = nullptr; }

static bool has(const std::string& s, const char* sub) { return s.find(sub) != std::string::npos; }

// ---------- onAprsMessageReceived ----------

static void test_command_reply_sent_back_to_sender() {
  handler.onAprsMessageReceived("F4XYZ-7", "uptime");
  pump(0);
  TEST_ASSERT_EQUAL(1, tx_frames.size());
  TEST_ASSERT_TRUE(has(tx_frames[0], "::F4XYZ-7  :Uptime:"));
}

static void test_leading_spaces_are_ignored() {
  handler.onAprsMessageReceived("F4XYZ", "   uptime");
  pump(0);
  TEST_ASSERT_EQUAL(1, tx_frames.size());
  TEST_ASSERT_TRUE(has(tx_frames[0], ":Uptime:"));
}

// Sans réponse : deux stations automatiques se répondraient sans fin.
static void test_unknown_command_gets_no_reply() {
  const char* const messages[] = {"frobnicate now", "Unknown: frobnicate now", "", "     "};
  for (const char* m : messages) {
    handler.onAprsMessageReceived("F4XYZ", m);
  }
  pump(300);
  TEST_ASSERT_EQUAL(0, tx_frames.size());
}

// Message plus long que le buffer interne (128) : pas de débordement, commande coupée.
static void test_huge_message_does_not_overflow() {
  std::string huge = "get " + std::string(190, 'b');
  handler.onAprsMessageReceived("F4XYZ", huge.c_str());
  pump(0);
  TEST_ASSERT_EQUAL(1, tx_frames.size());
}

// Commande reconnue mais sans réponse distante (help) : rien n'est émis.
static void test_recognized_command_with_empty_reply_sends_nothing() {
  handler.onAprsMessageReceived("F4XYZ", "help");
  pump(300);
  TEST_ASSERT_EQUAL(0, tx_frames.size());
}

static void test_reply_length_bounded() {
  handler.onAprsMessageReceived("F4XYZ", "get system.log_level");   // réponse "clé = valeur"
  pump(0);
  TEST_ASSERT_EQUAL(1, tx_frames.size());
  TEST_ASSERT_TRUE(tx_frames[0].size() < 200);
}

// Un message APRS ne doit pas contenir de saut de ligne (cmdGet/println en ajoutent).
static void test_reply_has_no_newline_in_aprs_frame() {
  handler.onAprsMessageReceived("F4XYZ", "get system.log_level");
  pump(0);
  TEST_ASSERT_EQUAL(1, tx_frames.size());
  TEST_ASSERT_TRUE_MESSAGE(tx_frames[0].find('\n') == std::string::npos && tx_frames[0].find('\r') == std::string::npos,
                           "reponse APRS avec saut de ligne");
}

// « version » tient sur plusieurs lignes et finit par l'état du slot : rien ne doit manquer à distance.
static void test_version_reply_whole_and_on_one_line() {
  static char full[256];
  command_handler.execute("version", full, sizeof(full));
  TEST_ASSERT_TRUE_MESSAGE(strlen(full) + 1 < CLI_RADIO_REPLY_MAX_LEN, "version ne tient plus dans une reponse radio");
  handler.onAprsMessageReceived("F4XYZ", "version");
  pump(0);
  TEST_ASSERT_EQUAL(1, tx_frames.size());
  TEST_ASSERT_TRUE(tx_frames[0].find('\n') == std::string::npos);
  TEST_ASSERT_TRUE(tx_frames[0].find("Heap") != std::string::npos);
}

// ---------- fillTelemetryData ----------

static void test_telemetry_channels() {
  telemetry.battery_mppt = {12800, -180};
  telemetry.solar_mppt = {18250, 350};
  telemetry.weather_inside.base.humidity = 47;
  aprs::Telemetry t;
  handler.fillTelemetryData(t);
  TEST_ASSERT_EQUAL_STRING("BattV", t.analog[0].name);
  TEST_ASSERT_EQUAL_STRING("V", t.analog[0].unit);
  TEST_ASSERT_FLOAT_WITHIN(0.001, 12.8, (float)(t.analog[0].value));
  TEST_ASSERT_FLOAT_WITHIN(0.001, 18.25, (float)(t.analog[1].value));
  TEST_ASSERT_FLOAT_WITHIN(0.001, -180, (float)(t.analog[2].value));
  TEST_ASSERT_FLOAT_WITHIN(0.001, 350, (float)(t.analog[3].value));
  TEST_ASSERT_EQUAL_STRING("HumP", t.analog[4].name);
  TEST_ASSERT_FLOAT_WITHIN(0.001, 47, (float)(t.analog[4].value));
  TEST_ASSERT_EQUAL_STRING("WiFi", t.boolean[0].name);
  TEST_ASSERT_EQUAL_STRING("Cam", t.boolean[1].name);
  TEST_ASSERT_EQUAL_STRING("Pi", t.boolean[2].name);
  TEST_ASSERT_EQUAL_STRING("LoRa APRS Meshcore Cam", t.projectName);
}

static void test_telemetry_encodes_through_engine() {
  telemetry.battery_mppt = {12800, 0};
  aprs::Telemetry t;
  handler.fillTelemetryData(t);
  char buf[256]; size_t n = 0;
  TEST_ASSERT_EQUAL((int)aprs::Result::Ok,
    (int)aprs::encodeTelemetryData("F4ABC-1", "APLRT1", "WIDE1-1", t, nullptr, buf, sizeof(buf), &n));
  TEST_ASSERT_TRUE(n > 0 && n < 120);
}

// ---------- fillWeatherData ----------

static void test_weather_inside_gives_pressure_only() {
  telemetry.weather_inside.base.temperature_c = 20.0f;
  telemetry.weather_inside.base.humidity = 55.0f;
  telemetry.weather_inside.pressure_hpa = 1013.6f;
  telemetry.weather_outside.is_valid = false;
  aprs::Weather w;
  handler.fillWeatherData(w);
  TEST_ASSERT_FALSE(w.useTemperature);  // mesures du boîtier : jamais publiées comme météo
  TEST_ASSERT_FALSE(w.useHumidity);
  TEST_ASSERT_TRUE(w.usePressure);
  TEST_ASSERT_EQUAL(1014, w.pressure);     // arrondi, hPa entiers
  TEST_ASSERT_FALSE(w.useWindSpeed);
  TEST_ASSERT_FALSE(w.useWindDirection);
  TEST_ASSERT_FALSE(w.useGustSpeed);
  TEST_ASSERT_FALSE(w.useRain24Hour);
}

static void test_weather_without_any_sensor() {
  aprs::Weather w;
  handler.fillWeatherData(w);
  TEST_ASSERT_FALSE(w.useTemperature);
  TEST_ASSERT_FALSE(w.useHumidity);
  TEST_ASSERT_FALSE(w.usePressure);
}

static void test_weather_station_without_bme() {
  telemetry.weather_outside.is_valid = true;
  telemetry.weather_outside.base.temperature_c = 10.0f;
  telemetry.weather_outside.base.humidity = 60.0f;
  aprs::Weather w;
  handler.fillWeatherData(w);
  TEST_ASSERT_TRUE(w.useTemperature);
  TEST_ASSERT_EQUAL(50, w.temperatureFahrenheit);
  TEST_ASSERT_TRUE(w.useHumidity);
  TEST_ASSERT_EQUAL(60, w.humidity);
  TEST_ASSERT_FALSE(w.usePressure);
}

static void test_weather_negative_temperature() {
  telemetry.weather_outside.is_valid = true;
  telemetry.weather_outside.base.temperature_c = -10.0f;
  aprs::Weather w;
  handler.fillWeatherData(w);
  TEST_ASSERT_EQUAL(14, w.temperatureFahrenheit);

  telemetry.weather_outside.base.temperature_c = -20.5f;  // -4,9 °F : arrondi, pas tronqué
  handler.fillWeatherData(w);
  TEST_ASSERT_EQUAL(-5, w.temperatureFahrenheit);
}

static void test_weather_outside_overrides_and_converts_units() {
  telemetry.weather_inside.base.temperature_c = 20.0f;
  telemetry.weather_inside.base.humidity = 50.0f;
  telemetry.weather_inside.pressure_hpa = 1000.0f;
  telemetry.weather_outside.is_valid = true;
  telemetry.weather_outside.base.temperature_c = -5.0f;
  telemetry.weather_outside.base.humidity = 80.0f;
  telemetry.weather_outside.wind_dir_deg = 270;
  telemetry.weather_outside.wind_avg_ms = 10.0f;
  telemetry.weather_outside.wind_max_ms = 20.0f;
  telemetry.weather_outside.rain_mm = 900.0f;    // compteur total : jamais envoyé
  telemetry.weather_outside.rain_24h_mm = 25.4f; // 1 pouce
  aprs::Weather w;
  handler.fillWeatherData(w);
  TEST_ASSERT_EQUAL(23, w.temperatureFahrenheit);   // extérieur prioritaire
  TEST_ASSERT_EQUAL(80, w.humidity);
  TEST_ASSERT_EQUAL(1000, w.pressure);              // pression : seule la station intérieure en a une
  TEST_ASSERT_TRUE(w.useWindDirection);
  TEST_ASSERT_EQUAL(270, w.windDirectionDegrees);
  TEST_ASSERT_EQUAL(22, w.windSpeedMph);            // 10 m/s = 22,37 mph
  TEST_ASSERT_EQUAL(44, w.gustSpeedMph);
  TEST_ASSERT_TRUE(w.useRain24Hour);
  TEST_ASSERT_EQUAL(100, w.rain24HourHundredthsOfAnInch);

  telemetry.weather_outside.rain_24h_mm = 300.0f;   // plus que les 3 chiffres du champ
  handler.fillWeatherData(w);
  TEST_ASSERT_EQUAL(999, w.rain24HourHundredthsOfAnInch);
  telemetry.weather_outside.rain_24h_mm = -1.0f;    // moins de 24 h de mesures
  handler.fillWeatherData(w);
  TEST_ASSERT_FALSE(w.useRain24Hour);
}

// La station transmet -1 quand elle n'a pas la mesure : envoyé tel quel, il deviendrait 65535 degrés et 100 %.
static void test_weather_missing_wind_dir_and_humidity_not_sent() {
  telemetry.weather_outside.is_valid = true;
  telemetry.weather_outside.base.humidity = -1.0f;
  telemetry.weather_outside.wind_dir_deg = -1;
  aprs::Weather w;
  handler.fillWeatherData(w);
  TEST_ASSERT_FALSE(w.useHumidity);
  TEST_ASSERT_FALSE(w.useWindDirection);
  TEST_ASSERT_TRUE(w.useTemperature);
}

// ---------- fillStatusText ----------

static std::string status() {
  char buf[16];
  handler.fillStatusText(buf, sizeof(buf));
  return buf;
}

static void test_status_unknown_without_charger_or_soc() {
  active_charger = nullptr;
  TEST_ASSERT_EQUAL_STRING("UNK", status().c_str());
  active_charger = &charger;
  charger.ok = false;
  TEST_ASSERT_EQUAL_STRING("UNK", status().c_str());
}

// Le niveau est mémorisé (static) : séquence unique du plus haut au plus bas et retour.
static void test_status_levels_with_hysteresis() {
  auto at = [](float soc) { charger.soc = soc; return status(); };
  TEST_ASSERT_EQUAL_STRING("OK", at(100).c_str());
  TEST_ASSERT_EQUAL_STRING("OK", at(30).c_str());     // seuil LOW = strictement < 30
  TEST_ASSERT_EQUAL_STRING("LOW", at(29.9f).c_str());
  TEST_ASSERT_EQUAL_STRING("LOW", at(33).c_str());    // hystérésis : pas de retour OK avant 35
  TEST_ASSERT_EQUAL_STRING("OK", at(35).c_str());
  TEST_ASSERT_EQUAL_STRING("CRIT", at(10).c_str());   // saut direct OK -> CRIT
  TEST_ASSERT_EQUAL_STRING("CRIT", at(19).c_str());   // < 15+5 : reste CRIT
  TEST_ASSERT_EQUAL_STRING("LOW", at(25).c_str());    // sort de CRIT mais pas encore OK
  TEST_ASSERT_EQUAL_STRING("OK", at(80).c_str());
  TEST_ASSERT_EQUAL_STRING("CRIT", at(0).c_str());
  TEST_ASSERT_EQUAL_STRING("OK", at(100).c_str());    // CRIT -> OK direct (recharge rapide)
}

static void test_status_unk_does_not_reset_level() {
  charger.soc = 5;
  TEST_ASSERT_EQUAL_STRING("CRIT", status().c_str());
  charger.ok = false;
  TEST_ASSERT_EQUAL_STRING("UNK", status().c_str());
  charger.ok = true;
  charger.soc = 17;                                   // hystérésis conservée
  TEST_ASSERT_EQUAL_STRING("CRIT", status().c_str());
  charger.soc = 100;
  TEST_ASSERT_EQUAL_STRING("OK", status().c_str());
}

static void test_status_small_buffer_is_safe() {
  charger.soc = 100;
  char buf[3] = {'x', 'x', 'x'};
  handler.fillStatusText(buf, 3);
  TEST_ASSERT_EQUAL_STRING("OK", buf);
  char tiny[2];
  handler.fillStatusText(tiny, 2);
  TEST_ASSERT_EQUAL_CHAR('\0', tiny[1]);
}

int main() {
  UNITY_BEGIN();
  RUN_TEST(test_command_reply_sent_back_to_sender);
  RUN_TEST(test_leading_spaces_are_ignored);
  RUN_TEST(test_unknown_command_gets_no_reply);
  RUN_TEST(test_huge_message_does_not_overflow);
  RUN_TEST(test_recognized_command_with_empty_reply_sends_nothing);
  RUN_TEST(test_reply_length_bounded);
  RUN_TEST(test_reply_has_no_newline_in_aprs_frame);
  RUN_TEST(test_version_reply_whole_and_on_one_line);
  RUN_TEST(test_telemetry_channels);
  RUN_TEST(test_telemetry_encodes_through_engine);
  RUN_TEST(test_weather_inside_gives_pressure_only);
  RUN_TEST(test_weather_without_any_sensor);
  RUN_TEST(test_weather_station_without_bme);
  RUN_TEST(test_weather_negative_temperature);
  RUN_TEST(test_weather_outside_overrides_and_converts_units);
  RUN_TEST(test_weather_missing_wind_dir_and_humidity_not_sent);
  RUN_TEST(test_status_unknown_without_charger_or_soc);
  RUN_TEST(test_status_levels_with_hysteresis);
  RUN_TEST(test_status_unk_does_not_reset_level);
  RUN_TEST(test_status_small_buffer_is_safe);
  return UNITY_END();
}
