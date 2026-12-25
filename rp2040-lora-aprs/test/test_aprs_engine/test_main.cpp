// AprsEngine : digipeater, third-party, messages/ACK, queries, balises, statut.
// Chaque test utilise un AprsEngine local (état dédup/anti-flood/statut neuf) ;
// l'émission réelle passe par aprs_dispatcher + SimRadio (journal SimWorld).
#include <unity.h>
#include <string>
#include <vector>
#include "radio/aprs/AprsEngine.h"
#include "radio/aprs/AprsEventCallback.h"
#include "config/Settings.h"
#include "SimWorld.h"

extern Settings settings;
extern AprsDispatcher aprs_dispatcher;

static const char* ME = "F4ABC-1";

struct MockCb : AprsEventCallback {
  std::vector<std::string> frames_from;
  std::vector<std::pair<std::string, std::string>> msgs;
  std::string status;
  int weather_calls = 0, telemetry_calls = 0;
  bool pressure_only = false;
  void onAprsFrameReceived(const aprs::PacketLite& p, float, float) override { frames_from.push_back(p.source); }
  void onAprsMessageReceived(const char* from, const char* m) override { msgs.push_back({from, m}); }
  void fillStatusText(char* buf, size_t len) override { snprintf(buf, len, "%s", status.c_str()); }
  void fillWeatherData(aprs::Weather& w) override {
    weather_calls++;
    if (pressure_only) { w.usePressure = true; w.pressure = 1006; return; }
    w.useTemperature = true; w.temperatureFahrenheit = 68;
    w.useHumidity = true; w.humidity = 55;
  }
  void fillTelemetryData(aprs::Telemetry& t) override {
    telemetry_calls++;
    strcpy(t.analog[0].name, "BattV"); strcpy(t.analog[0].unit, "V"); t.analog[0].value = 12.5;
    strcpy(t.boolean[0].name, "WiFi"); t.boolean[0].value = true;
  }
};

static std::vector<std::string> tx_frames;  // texte APRS des trames émises (sans l'en-tête LoRa)

// Fait tourner le dispatcher jusqu'à file vide (ou `min_ms` écoulées au minimum).
static void pump(unsigned min_ms) {
  unsigned long start = millis();
  for (;;) {
    aprs_dispatcher.loop();
    delay(1);
    bool idle = aprs_dispatcher.msUntilNextAction(millis()) > 5000;
    if (idle && millis() - start >= min_ms) break;
    if (millis() - start > 6000) break;
  }
  auto& w = SimWorld::instance();
  std::lock_guard<std::mutex> lk(w.mutex);
  for (auto& e : w.aprs_log) {
    if (!e.tx || e.data.size() < 3) continue;
    TEST_ASSERT_EQUAL_HEX8('<', e.data[0]);
    TEST_ASSERT_EQUAL_HEX8(0xFF, e.data[1]);
    TEST_ASSERT_EQUAL_HEX8(0x01, e.data[2]);
    tx_frames.push_back(std::string((const char*)e.data.data() + 3, e.data.size() - 3));
  }
  w.aprs_log.clear();
}

static MockCb cb;
static AprsEngine* eng;

void setUp() {
  settings.aprs = {};
  strcpy(settings.aprs.callsign, ME);
  strcpy(settings.aprs.destination, "APLRT1");
  strcpy(settings.aprs.path, "WIDE1-1");
  strcpy(settings.aprs.pathTelemetry, "WIDE1-1");
  settings.aprs.symbol = '#';
  settings.aprs.symbolTable = '/';
  settings.aprs.latitude = 45.5f;
  settings.aprs.longitude = 6.25f;
  settings.aprs.altitude = 1800;
  settings.aprs.digipeaterEnabled = true;
  cb = MockCb();
  tx_frames.clear();
  pump(0);            // vide ce qui reste d'un test précédent
  tx_frames.clear();
  eng = new AprsEngine();
  eng->setEventCallback(&cb);
}
void tearDown() { delete eng; eng = nullptr; }

// Injecte une trame RF (texte APRS) avec l'en-tête LoRa-APRS.
static void rx(const char* text) {
  std::string f = std::string("<\xFF\x01") + text;
  eng->onAprsPacketReceived((const uint8_t*)f.data(), (uint8_t)f.size(), -80.f, 7.f);
}
static void rx_raw(const uint8_t* d, uint8_t len) { eng->onAprsPacketReceived(d, len, -80.f, 7.f); }

static bool has(const std::string& s, const char* sub) { return s.find(sub) != std::string::npos; }

// ---------- Digipeater ----------

static void test_digipeat_wide2_2() {
  rx("F4XYZ>APRS,WIDE2-2:!4500.00N/00600.00E-hello");
  pump(700);
  TEST_ASSERT_EQUAL(1, tx_frames.size());
  TEST_ASSERT_TRUE(has(tx_frames[0], "F4XYZ>APRS,"));
  TEST_ASSERT_TRUE(has(tx_frames[0], "F4ABC-1*"));   // on s'insère, marqué utilisé
  TEST_ASSERT_TRUE(has(tx_frames[0], "WIDE2-1"));    // un saut consommé
  TEST_ASSERT_TRUE(has(tx_frames[0], ":!4500.00N/00600.00E-hello"));
}

static void test_digipeat_wide1_1_consumed() {
  rx("F4XYZ>APRS,WIDE1-1:>status");
  pump(700);
  TEST_ASSERT_EQUAL(1, tx_frames.size());
  TEST_ASSERT_TRUE(has(tx_frames[0], "F4ABC-1*"));
  TEST_ASSERT_FALSE(has(tx_frames[0], "WIDE1-1"));
}

static void test_digipeat_disabled() {
  settings.aprs.digipeaterEnabled = false;
  rx("F4XYZ>APRS,WIDE2-2:>status");
  pump(700);
  TEST_ASSERT_EQUAL(0, tx_frames.size());
}

static void test_digipeat_hops_exhausted() {
  rx("F4XYZ>APRS,WIDE2-0:>status");
  pump(700);
  TEST_ASSERT_EQUAL(0, tx_frames.size());
}

static void test_digipeat_empty_path() {
  rx("F4XYZ>APRS:>status");
  pump(700);
  TEST_ASSERT_EQUAL(0, tx_frames.size());
}

static void test_digipeat_all_hops_used() {
  rx("F4XYZ>APRS,F4AAA*,WIDE2*:>status");
  pump(700);
  TEST_ASSERT_EQUAL(0, tx_frames.size());
}

static void test_digipeat_not_our_alias() {
  rx("F4XYZ>APRS,F4DDD:>status");   // routé via un autre digi nommément
  pump(700);
  TEST_ASSERT_EQUAL(0, tx_frames.size());
}

static void test_digipeat_explicit_our_callsign() {
  rx("F4XYZ>APRS,F4ABC-1:>status");
  pump(700);
  TEST_ASSERT_EQUAL(1, tx_frames.size());
  TEST_ASSERT_TRUE(has(tx_frames[0], "F4ABC-1*"));
}

static void test_digipeat_duplicate_dropped() {
  rx("F4XYZ>APRS,WIDE2-2:>same");
  rx("F4XYZ>APRS,WIDE2-2:>same");
  pump(700);
  TEST_ASSERT_EQUAL(1, tx_frames.size());
}

// Même trame reçue une 2e fois par un autre chemin (path différent) : toujours un doublon.
static void test_digipeat_duplicate_ignores_path() {
  rx("F4XYZ>APRS,WIDE2-2:>same");
  rx("F4XYZ>APRS,F4AAA*,WIDE2-1:>same");
  pump(700);
  TEST_ASSERT_EQUAL(1, tx_frames.size());
}

static void test_digipeat_different_content_not_duplicate() {
  rx("F4XYZ>APRS,WIDE2-2:>one");
  rx("F4XYZ>APRS,WIDE2-2:>two");
  pump(700);
  TEST_ASSERT_EQUAL(2, tx_frames.size());
}

static void test_digipeat_own_source_ignored() {
  rx("F4ABC-1>APRS,WIDE2-2:>echo");
  rx("f4abc-1>APRS,WIDE2-2:>echo2");   // casse différente
  pump(700);
  TEST_ASSERT_EQUAL(0, tx_frames.size());
  TEST_ASSERT_EQUAL(0, cb.frames_from.size());
}

// Autre SSID du même indicatif = autre station : digipeatée.
static void test_digipeat_other_ssid_is_other_station() {
  rx("F4ABC-2>APRS,WIDE2-2:>other");
  pump(700);
  TEST_ASSERT_EQUAL(1, tx_frames.size());
}

static void test_frame_callback_called_for_foreign_frames() {
  rx("F4XYZ>APRS:>x");
  TEST_ASSERT_EQUAL(1, cb.frames_from.size());
  TEST_ASSERT_EQUAL_STRING("F4XYZ", cb.frames_from[0].c_str());
}

static void test_digipeat_priority_below_ack() {
  rx("F4XYZ>APRS,WIDE2-2:>digi");              // digipeat avec délai aléatoire 100-500 ms
  TEST_ASSERT_TRUE(eng->sendAck("F4XYZ", "1")); // ACK plus prioritaire, immédiat
  pump(700);
  TEST_ASSERT_EQUAL(2, tx_frames.size());
  TEST_ASSERT_TRUE(has(tx_frames[0], ":ack1"));
}

// ---------- Trames malformées ----------

static void test_malformed_frames_ignored() {
  rx_raw((const uint8_t*)"<\xFF\x01", 3);                 // en-tête seul
  rx_raw((const uint8_t*)"<\xFF", 2);
  rx_raw((const uint8_t*)"", 0);
  rx("");                                                  // en-tête + rien
  rx("garbage without separator");
  rx("F4XYZ>APRS");                                        // pas de ':'
  rx(">:");
  rx_raw((const uint8_t*)"X\xFF\x01" "F4XYZ>APRS,WIDE2-2:>x", 23); // mauvais en-tête
  rx_raw((const uint8_t*)"<\xFE\x01" "F4XYZ>APRS,WIDE2-2:>x", 23);
  rx_raw((const uint8_t*)"<\xFF\x02" "F4XYZ>APRS,WIDE2-2:>x", 23);
  pump(700);
  TEST_ASSERT_EQUAL(0, tx_frames.size());
  TEST_ASSERT_EQUAL(0, cb.msgs.size());
}

static void test_oversized_frame_does_not_overflow() {
  std::string big = "F4XYZ>APRS,WIDE2-2:>" + std::string(250, 'A');
  std::string f = std::string("<\xFF\x01") + big;
  rx_raw((const uint8_t*)f.data(), 255);
  pump(700);                                    // pas de crash ; émission éventuelle bornée
  for (auto& t : tx_frames) TEST_ASSERT_TRUE(t.size() <= APRS_MAX_PACKET_SIZE);
}

// Pas de NUL final dans le buffer radio : ne doit pas lire au-delà.
static void test_rx_buffer_not_nul_terminated() {
  uint8_t buf[40];
  memset(buf, 'Z', sizeof(buf));
  memcpy(buf, "<\xFF\x01" "F4XYZ>APRS:>hi", 17);
  rx_raw(buf, 17);   // le 'Z' suivant ne doit pas être lu comme contenu
  TEST_ASSERT_EQUAL(1, cb.frames_from.size());
}

// ---------- Messages / ACK ----------

static void test_message_for_us_acked_and_dispatched() {
  rx("F4XYZ>APRS::F4ABC-1  :hello{123");
  pump(300);
  TEST_ASSERT_EQUAL(1, cb.msgs.size());
  TEST_ASSERT_EQUAL_STRING("F4XYZ", cb.msgs[0].first.c_str());
  TEST_ASSERT_EQUAL_STRING("hello", cb.msgs[0].second.c_str());
  TEST_ASSERT_EQUAL(1, tx_frames.size());
  TEST_ASSERT_TRUE(has(tx_frames[0], "::F4XYZ    :ack123"));
}

// Copie arrivée par un digipeater, ou renvoi rapide : ni second ACK, ni seconde exécution.
static void test_message_duplicate_acked_and_dispatched_once() {
  rx("F4XYZ>APRS,WIDE2-2::F4ABC-1  :beacon{1");
  rx("F4XYZ>APRS,F4AAA*,WIDE2-1::F4ABC-1  :beacon{1");
  pump(300);
  TEST_ASSERT_EQUAL(1, cb.msgs.size());
  TEST_ASSERT_EQUAL(1, tx_frames.size());

  rx("F4XYZ>APRS::F4ABC-1  :beacon{2");    // nouveau numéro : nouvelle demande
  rx("F4XYZ-7>APRS::F4ABC-1  :beacon{1");  // autre station
  pump(300);
  TEST_ASSERT_EQUAL(3, cb.msgs.size());
  TEST_ASSERT_EQUAL(3, tx_frames.size());
}

static void test_message_ack_5_chars() {
  rx("F4XYZ>APRS::F4ABC-1  :hello{12345");
  pump(300);
  TEST_ASSERT_EQUAL(1, tx_frames.size());
  TEST_ASSERT_TRUE(has(tx_frames[0], ":ack12345"));
}

static void test_message_without_id_no_ack() {
  rx("F4XYZ>APRS::F4ABC-1  :hello");
  pump(300);
  TEST_ASSERT_EQUAL(1, cb.msgs.size());
  TEST_ASSERT_EQUAL(0, tx_frames.size());
}

static void test_message_destination_case_insensitive() {
  rx("F4XYZ>APRS::f4abc-1  :hi{7");
  pump(300);
  TEST_ASSERT_EQUAL(1, cb.msgs.size());
  TEST_ASSERT_EQUAL(1, tx_frames.size());
}

static void test_message_other_ssid_not_for_us() {
  rx("F4XYZ>APRS::F4ABC-2  :hi{7");   // même indicatif, autre SSID
  pump(700);
  TEST_ASSERT_EQUAL(0, cb.msgs.size());
  for (auto& t : tx_frames) TEST_ASSERT_FALSE(has(t, ":ack7"));
}

static void test_message_for_other_not_acked_but_digipeated() {
  rx("F4XYZ>APRS,WIDE2-2::F4DDD    :hi{9");
  pump(700);
  TEST_ASSERT_EQUAL(0, cb.msgs.size());
  TEST_ASSERT_EQUAL(1, tx_frames.size());
  TEST_ASSERT_FALSE(has(tx_frames[0], ":ack9"));
  TEST_ASSERT_TRUE(has(tx_frames[0], "::F4DDD    :hi{9"));
}

// Un message pour nous est consommé : pas de digipeat même avec WIDE restant.
static void test_message_for_us_not_digipeated() {
  rx("F4XYZ>APRS,WIDE2-2::F4ABC-1  :hi");
  pump(700);
  TEST_ASSERT_EQUAL(1, cb.msgs.size());
  TEST_ASSERT_EQUAL(0, tx_frames.size());
}

static void test_ack_and_rej_received_not_dispatched() {
  rx("F4XYZ>APRS::F4ABC-1  :ack42");
  rx("F4XYZ>APRS::F4ABC-1  :rej43");
  pump(300);
  TEST_ASSERT_EQUAL(0, cb.msgs.size());
  TEST_ASSERT_EQUAL(0, tx_frames.size());   // pas d'ACK d'un ACK
}

static void test_message_empty_body_not_dispatched() {
  rx("F4XYZ>APRS::F4ABC-1  :{5");
  pump(300);
  TEST_ASSERT_EQUAL(0, cb.msgs.size());
}

static void test_message_no_callback_still_acks() {
  eng->setEventCallback(nullptr);
  rx("F4XYZ>APRS::F4ABC-1  :hi{1");
  pump(300);
  TEST_ASSERT_EQUAL(1, tx_frames.size());
}

static void test_message_from_ssid_source_ack_addressed_with_ssid() {
  rx("F4XYZ-7>APRS::F4ABC-1  :hi{1");
  pump(300);
  TEST_ASSERT_EQUAL(1, tx_frames.size());
  TEST_ASSERT_TRUE(has(tx_frames[0], "::F4XYZ-7  :ack1"));
}

// ---------- Third-party ----------

static void test_third_party_digipeats_outer_envelope() {
  rx("GATE>APRS,WIDE2-2:}F4XYZ>APRS,TCPIP:>inner");
  pump(700);
  TEST_ASSERT_EQUAL(1, tx_frames.size());
  TEST_ASSERT_TRUE(has(tx_frames[0], "GATE>APRS,"));      // enveloppe externe conservée
  TEST_ASSERT_TRUE(has(tx_frames[0], "F4ABC-1*"));
  TEST_ASSERT_TRUE(has(tx_frames[0], ":}F4XYZ>APRS,TCPIP:>inner"));
}

// Le path intérieur (WIDE2-2) ne doit pas déclencher de digipeat si l'extérieur est épuisé.
static void test_third_party_inner_path_ignored() {
  rx("GATE>APRS,F4AAA*:}F4XYZ>APRS,WIDE2-2:>inner");
  pump(700);
  TEST_ASSERT_EQUAL(0, tx_frames.size());
}

static void test_third_party_message_for_us_acked() {
  rx("GATE>APRS,F4AAA*:}F4XYZ>APRS,TCPIP::F4ABC-1  :hi{3");
  pump(300);
  TEST_ASSERT_EQUAL(1, cb.msgs.size());
  TEST_ASSERT_EQUAL_STRING("F4XYZ", cb.msgs[0].first.c_str());
  TEST_ASSERT_EQUAL(1, tx_frames.size());
  TEST_ASSERT_TRUE(has(tx_frames[0], "::F4XYZ    :ack3"));
}

static void test_third_party_own_inner_source_ignored() {
  // Notre propre trame ré-injectée par une passerelle : source intérieure = nous.
  rx("GATE>APRS,WIDE2-2:}F4ABC-1>APRS,TCPIP:>mine");
  pump(700);
  TEST_ASSERT_EQUAL(0, tx_frames.size());
}

// ---------- Queries ----------

static void test_query_directed_ping_replies_trace_and_consumed() {
  rx("F4XYZ>APRS,WIDE2-2::F4ABC-1  :?PING?");
  pump(700);
  TEST_ASSERT_EQUAL(1, tx_frames.size());
  TEST_ASSERT_TRUE(has(tx_frames[0], "::F4XYZ    :F4ABC-1>APRS,WIDE2-2"));
}

static void test_query_directed_aprst_replies_trace() {
  rx("F4XYZ>APRS,F4AAA*,WIDE2-1::F4ABC-1  :?APRST");
  pump(700);
  TEST_ASSERT_EQUAL(1, tx_frames.size());
  TEST_ASSERT_TRUE(has(tx_frames[0], ":F4ABC-1>APRS,F4AAA*,WIDE2-1"));
}

static void test_query_directed_to_other_digipeated_no_reply() {
  rx("F4XYZ>APRS,WIDE2-2::F4DDD    :?PING?");
  pump(700);
  TEST_ASSERT_EQUAL(1, tx_frames.size());
  TEST_ASSERT_FALSE(has(tx_frames[0], "PONG"));
}

static void test_query_general_ping_no_reply() {
  rx("F4XYZ>APRS:?PING?");
  pump(700);
  for (auto& t : tx_frames) TEST_ASSERT_FALSE(has(t, "PONG"));
}

static void test_query_general_never_answered() {
  rx("F4XYZ>APRS:?APRS?");
  rx("F4XYZ>APRS:?WX?");
  rx("F4XYZ>APRS:?IGATE?");
  pump(700);
  TEST_ASSERT_EQUAL(0, cb.weather_calls);
  TEST_ASSERT_EQUAL(0, tx_frames.size());
}

static void test_query_directed_aprs_not_rate_limited() {
  rx("F4XYZ>APRS::F4ABC-1  :?APRS?");
  rx("F4XYZ>APRS::F4ABC-1  :?APRS?");
  pump(300);
  TEST_ASSERT_EQUAL(2, tx_frames.size());
}

static void test_query_directed_wx_sends_weather() {
  rx("F4XYZ>APRS::F4ABC-1  :?WX?");
  pump(300);
  TEST_ASSERT_EQUAL(1, cb.weather_calls);
  TEST_ASSERT_EQUAL(1, tx_frames.size());
  TEST_ASSERT_TRUE(has(tx_frames[0], "t068"));
}

static void test_query_aprsd_lists_direct_stations_only() {
  rx("F4AAA>APRS:>direct");
  rx("F4BBB>APRS,F4CCC*:>via digi");
  rx("F4XYZ>APRS::F4ABC-1  :?APRSD");
  pump(700);
  TEST_ASSERT_EQUAL(1, tx_frames.size());
  TEST_ASSERT_TRUE(has(tx_frames[0], "::F4XYZ    :Directs=F4AAA"));
  TEST_ASSERT_FALSE(has(tx_frames[0], "F4BBB"));
}

static void test_query_aprsd_nobody_heard_silent() {
  rx("F4XYZ>APRS::F4ABC-1  :?APRSD");
  pump(700);
  TEST_ASSERT_EQUAL(0, tx_frames.size());
}

static void test_query_aprsh_counts_per_hour() {
  rx("F4AAA>APRS:>a");
  rx("F4AAA>APRS:>b");
  rx("F4AAA>APRS:>c");
  rx("F4XYZ>APRS::F4ABC-1  :?APRSH F4AAA");
  pump(700);
  TEST_ASSERT_EQUAL(1, tx_frames.size());
  TEST_ASSERT_TRUE(has(tx_frames[0], "::F4XYZ    :F4AAA HEARD: 3 . . . . . . ."));
}

static void test_query_aprsh_sends_position_object_when_known() {
  rx("F4AAA>APRS:!4903.50N/07201.75W-test");
  rx("F4XYZ>APRS::F4ABC-1  :?APRSH F4AAA");
  pump(1000);
  TEST_ASSERT_EQUAL(2, tx_frames.size());
  TEST_ASSERT_TRUE(has(tx_frames[0], "F4AAA HEARD: 1"));
  TEST_ASSERT_TRUE(has(tx_frames[1], ";F4AAA    *"));
}

static void test_query_aprsh_unknown_station_silent() {
  rx("F4XYZ>APRS::F4ABC-1  :?APRSH F4ZZZ");
  pump(700);
  TEST_ASSERT_EQUAL(0, tx_frames.size());
}

static void test_query_aprss_sends_status() {
  cb.status = "ON";
  rx("F4XYZ>APRS::F4ABC-1  :?APRSS");
  pump(300);
  TEST_ASSERT_EQUAL(1, tx_frames.size());
  TEST_ASSERT_TRUE(has(tx_frames[0], ">ON"));
}

static void test_query_unsupported_directed_consumed_silently() {
  rx("F4XYZ>APRS,WIDE2-2::F4ABC-1  :?FOO?");
  pump(700);
  TEST_ASSERT_EQUAL(0, tx_frames.size());
}

// ---------- Émission ----------

static void test_send_position_content() {
  TEST_ASSERT_TRUE(eng->sendPosition("test"));
  pump(0);
  TEST_ASSERT_EQUAL(1, tx_frames.size());
  aprs::PacketLite p;
  TEST_ASSERT_TRUE(aprs::decode(tx_frames[0].c_str(), p));
  TEST_ASSERT_EQUAL_STRING(ME, p.source);
  TEST_ASSERT_EQUAL_STRING("APLRT1", p.destination);
  aprs::Position pos;
  TEST_ASSERT_TRUE(aprs::decodePosition(p, pos));
  TEST_ASSERT_FLOAT_WITHIN(0.01, 45.5, pos.latitude);
  TEST_ASSERT_FLOAT_WITHIN(0.01, 6.25, pos.longitude);
  TEST_ASSERT_EQUAL('#', pos.symbol);
  TEST_ASSERT_FLOAT_WITHIN(60, 5905, pos.altitudeFeet);   // 1800 m en pieds (codage compressé)
  TEST_ASSERT_TRUE(has(tx_frames[0], "test"));
}

static void test_send_position_null_comment() {
  TEST_ASSERT_TRUE(eng->sendPosition(nullptr));
  pump(0);
  TEST_ASSERT_EQUAL(1, tx_frames.size());
}

static void test_send_status() {
  TEST_ASSERT_TRUE(eng->sendStatus("OK"));
  pump(0);
  TEST_ASSERT_EQUAL(1, tx_frames.size());
  TEST_ASSERT_TRUE(has(tx_frames[0], ":>OK"));
}

static void test_send_raw_rejects_empty() {
  TEST_ASSERT_FALSE(eng->sendRaw(nullptr));
  TEST_ASSERT_FALSE(eng->sendRaw(""));
  TEST_ASSERT_TRUE(eng->sendRaw(">raw"));
  pump(0);
  TEST_ASSERT_EQUAL(1, tx_frames.size());
}

static void test_send_message_with_ack_request() {
  TEST_ASSERT_TRUE(eng->sendMessage("F4XYZ", "yo", "42"));
  TEST_ASSERT_TRUE(eng->sendMessage("F4XYZ", "no ack", ""));
  pump(0);
  TEST_ASSERT_EQUAL(2, tx_frames.size());
  TEST_ASSERT_TRUE(has(tx_frames[0], ":yo{42"));
  TEST_ASSERT_FALSE(has(tx_frames[1], "{"));
}

static void test_send_message_long_is_truncated_not_dropped() {
  std::string longmsg(300, 'x');
  eng->sendMessage("F4XYZ", longmsg.c_str());
  pump(0);
  TEST_ASSERT_EQUAL(1, tx_frames.size());
  TEST_ASSERT_TRUE(tx_frames[0].size() < APRS_MAX_PACKET_SIZE);
}

static void test_send_ack() {
  TEST_ASSERT_TRUE(eng->sendAck("F4XYZ-3", "99"));
  pump(0);
  TEST_ASSERT_EQUAL(1, tx_frames.size());
  TEST_ASSERT_TRUE(has(tx_frames[0], "::F4XYZ-3  :ack99"));
}

static void test_send_item() {
  TEST_ASSERT_TRUE(eng->sendItem("REL1", 'r', '/', "relais", 45.0, 6.0, 1500, true));
  TEST_ASSERT_TRUE(eng->sendItem("REL1", 'r', '/', "relais", 45.0, 6.0, 1500, false));
  pump(0);
  TEST_ASSERT_EQUAL(2, tx_frames.size());
  TEST_ASSERT_TRUE(has(tx_frames[0], ")REL1!"));
  TEST_ASSERT_TRUE(has(tx_frames[1], ")REL1_"));   // objet tué
}

static void test_send_weather_uses_callback_no_position() {
  TEST_ASSERT_TRUE(eng->sendWeather());
  pump(0);
  TEST_ASSERT_EQUAL(1, cb.weather_calls);
  TEST_ASSERT_EQUAL(1, tx_frames.size());
  TEST_ASSERT_TRUE(has(tx_frames[0], "_"));        // rapport sans position
  TEST_ASSERT_TRUE(has(tx_frames[0], "t068"));
  TEST_ASSERT_TRUE(has(tx_frames[0], "h55"));
}

static void test_send_weather_pressure_only() {
  cb.pressure_only = true;  // station muette : il reste la pression du BME280
  TEST_ASSERT_TRUE(eng->sendWeather());
  pump(0);
  TEST_ASSERT_EQUAL(1, tx_frames.size());
  TEST_ASSERT_TRUE(has(tx_frames[0], "t..."));
  TEST_ASSERT_TRUE(has(tx_frames[0], "b10060"));
}

static void test_send_weather_without_callback() {
  eng->setEventCallback(nullptr);
  TEST_ASSERT_FALSE(eng->sendWeather());  // aucune mesure : rien à émettre
  pump(0);
  TEST_ASSERT_EQUAL(0, tx_frames.size());
}

static void test_telemetry_sequence_increments() {
  TEST_ASSERT_TRUE(eng->sendTelemetry());
  TEST_ASSERT_TRUE(eng->sendTelemetry());
  pump(0);
  TEST_ASSERT_EQUAL(2, tx_frames.size());
  TEST_ASSERT_TRUE(has(tx_frames[0], "T#001"));
  TEST_ASSERT_TRUE(has(tx_frames[1], "T#002"));
}

static void test_telemetry_uses_telemetry_path() {
  strcpy(settings.aprs.pathTelemetry, "WIDE2-2");
  eng->sendTelemetry();
  pump(0);
  TEST_ASSERT_TRUE(has(tx_frames[0], ",WIDE2-2:T#"));
}

static void test_telemetry_params_four_frames_in_order() {
  TEST_ASSERT_TRUE(eng->sendTelemetryParams());
  pump(1700);
  TEST_ASSERT_EQUAL(4, tx_frames.size());
  TEST_ASSERT_TRUE(has(tx_frames[0], ":PARM."));
  TEST_ASSERT_TRUE(has(tx_frames[1], ":UNIT."));
  TEST_ASSERT_TRUE(has(tx_frames[2], ":EQNS."));
  TEST_ASSERT_TRUE(has(tx_frames[3], ":BITS."));
  TEST_ASSERT_TRUE(has(tx_frames[0], "BattV"));
}

// ---------- File pleine ----------

static void test_send_fails_when_queue_full() {
  int ok = 0;
  for (int i = 0; i < APRS_TX_QUEUE_SIZE + 4; i++) {
    if (eng->sendStatus("x")) ok++;
  }
  TEST_ASSERT_EQUAL(APRS_TX_QUEUE_SIZE, ok);
  TEST_ASSERT_FALSE(eng->sendMessage("F4XYZ", "lost"));
  pump(0);
  TEST_ASSERT_EQUAL(APRS_TX_QUEUE_SIZE, tx_frames.size());
}

// ---------- Statut ----------

static void test_status_no_callback() {
  eng->setEventCallback(nullptr);
  TEST_ASSERT_FALSE(eng->sendStatusIfChanged(60000));
}

static void test_status_empty_text_not_sent() {
  cb.status = "";
  TEST_ASSERT_FALSE(eng->sendStatusIfChanged(60000));
  pump(0);
  TEST_ASSERT_EQUAL(0, tx_frames.size());
}

static void test_status_first_then_unchanged_then_changed() {
  cb.status = "OK";
  TEST_ASSERT_TRUE(eng->sendStatusIfChanged(60000));
  TEST_ASSERT_FALSE(eng->sendStatusIfChanged(60000));
  cb.status = "LOW";
  TEST_ASSERT_TRUE(eng->sendStatusIfChanged(60000));
  TEST_ASSERT_FALSE(eng->sendStatusIfChanged(60000));
  pump(0);
  TEST_ASSERT_EQUAL(2, tx_frames.size());
  TEST_ASSERT_TRUE(has(tx_frames[0], ":>OK"));
  TEST_ASSERT_TRUE(has(tx_frames[1], ":>LOW"));
}

static void test_status_resent_after_max_interval() {
  cb.status = "OK";
  TEST_ASSERT_TRUE(eng->sendStatusIfChanged(60));
  TEST_ASSERT_FALSE(eng->sendStatusIfChanged(60));
  delay(90);
  TEST_ASSERT_TRUE(eng->sendStatusIfChanged(60));   // filet de sécurité
}

// Le réglage d'intervalle change à chaud : raccourcir doit s'appliquer au timer en cours.
static void test_status_interval_shortened_hot() {
  cb.status = "OK";
  TEST_ASSERT_TRUE(eng->sendStatusIfChanged(3600000));
  delay(90);
  TEST_ASSERT_FALSE(eng->sendStatusIfChanged(3600000));
  TEST_ASSERT_TRUE(eng->sendStatusIfChanged(60));
}

// Échec d'envoi (file pleine) : le statut est mémorisé comme envoyé -> perdu jusqu'au prochain changement/intervalle.
static void test_status_not_lost_when_queue_full() {
  for (int i = 0; i < APRS_TX_QUEUE_SIZE; i++) eng->sendRaw(">fill");
  cb.status = "CRIT";
  TEST_ASSERT_FALSE(eng->sendStatusIfChanged(3600000));   // file pleine
  pump(0);                                                // la file se vide
  tx_frames.clear();
  TEST_ASSERT_TRUE(eng->sendStatusIfChanged(3600000));    // doit retenter : le statut n'est jamais parti
}

int main() {
  UNITY_BEGIN();
  RUN_TEST(test_digipeat_wide2_2);
  RUN_TEST(test_digipeat_wide1_1_consumed);
  RUN_TEST(test_digipeat_disabled);
  RUN_TEST(test_digipeat_hops_exhausted);
  RUN_TEST(test_digipeat_empty_path);
  RUN_TEST(test_digipeat_all_hops_used);
  RUN_TEST(test_digipeat_not_our_alias);
  RUN_TEST(test_digipeat_explicit_our_callsign);
  RUN_TEST(test_digipeat_duplicate_dropped);
  RUN_TEST(test_digipeat_duplicate_ignores_path);
  RUN_TEST(test_digipeat_different_content_not_duplicate);
  RUN_TEST(test_digipeat_own_source_ignored);
  RUN_TEST(test_digipeat_other_ssid_is_other_station);
  RUN_TEST(test_frame_callback_called_for_foreign_frames);
  RUN_TEST(test_digipeat_priority_below_ack);
  RUN_TEST(test_malformed_frames_ignored);
  RUN_TEST(test_oversized_frame_does_not_overflow);
  RUN_TEST(test_rx_buffer_not_nul_terminated);
  RUN_TEST(test_message_for_us_acked_and_dispatched);
  RUN_TEST(test_message_duplicate_acked_and_dispatched_once);
  RUN_TEST(test_message_ack_5_chars);
  RUN_TEST(test_message_without_id_no_ack);
  RUN_TEST(test_message_destination_case_insensitive);
  RUN_TEST(test_message_other_ssid_not_for_us);
  RUN_TEST(test_message_for_other_not_acked_but_digipeated);
  RUN_TEST(test_message_for_us_not_digipeated);
  RUN_TEST(test_ack_and_rej_received_not_dispatched);
  RUN_TEST(test_message_empty_body_not_dispatched);
  RUN_TEST(test_message_no_callback_still_acks);
  RUN_TEST(test_message_from_ssid_source_ack_addressed_with_ssid);
  RUN_TEST(test_third_party_digipeats_outer_envelope);
  RUN_TEST(test_third_party_inner_path_ignored);
  RUN_TEST(test_third_party_message_for_us_acked);
  RUN_TEST(test_third_party_own_inner_source_ignored);
  RUN_TEST(test_query_directed_ping_replies_trace_and_consumed);
  RUN_TEST(test_query_directed_aprst_replies_trace);
  RUN_TEST(test_query_directed_to_other_digipeated_no_reply);
  RUN_TEST(test_query_general_ping_no_reply);
  RUN_TEST(test_query_general_never_answered);
  RUN_TEST(test_query_directed_aprs_not_rate_limited);
  RUN_TEST(test_query_directed_wx_sends_weather);
  RUN_TEST(test_query_aprsd_lists_direct_stations_only);
  RUN_TEST(test_query_aprsd_nobody_heard_silent);
  RUN_TEST(test_query_aprsh_counts_per_hour);
  RUN_TEST(test_query_aprsh_sends_position_object_when_known);
  RUN_TEST(test_query_aprsh_unknown_station_silent);
  RUN_TEST(test_query_aprss_sends_status);
  RUN_TEST(test_query_unsupported_directed_consumed_silently);
  RUN_TEST(test_send_position_content);
  RUN_TEST(test_send_position_null_comment);
  RUN_TEST(test_send_status);
  RUN_TEST(test_send_raw_rejects_empty);
  RUN_TEST(test_send_message_with_ack_request);
  RUN_TEST(test_send_message_long_is_truncated_not_dropped);
  RUN_TEST(test_send_ack);
  RUN_TEST(test_send_item);
  RUN_TEST(test_send_weather_uses_callback_no_position);
  RUN_TEST(test_send_weather_pressure_only);
  RUN_TEST(test_send_weather_without_callback);
  RUN_TEST(test_telemetry_sequence_increments);
  RUN_TEST(test_telemetry_uses_telemetry_path);
  RUN_TEST(test_telemetry_params_four_frames_in_order);
  RUN_TEST(test_send_fails_when_queue_full);
  RUN_TEST(test_status_no_callback);
  RUN_TEST(test_status_empty_text_not_sent);
  RUN_TEST(test_status_first_then_unchanged_then_changed);
  RUN_TEST(test_status_resent_after_max_interval);
  RUN_TEST(test_status_interval_shortened_hot);
  RUN_TEST(test_status_not_lost_when_queue_full);
  return UNITY_END();
}
