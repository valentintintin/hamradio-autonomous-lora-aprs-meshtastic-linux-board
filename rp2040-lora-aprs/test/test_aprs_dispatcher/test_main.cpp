// AprsDispatcher : file TX (priorités, délais, pleine), CAD, timeout TX, pause/resume,
// échéances. Radio et horloge factices : le temps est entièrement piloté par le test.
#include <unity.h>
#include <vector>
#include <string>
#include "aprs/AprsDispatcher.h"
#include "config/Settings.h"

extern Settings settings;

struct FakeClock : mesh::MillisecondClock {
  unsigned long now = 1000;
  unsigned long step_per_read = 0;   // > 0 : le temps avance à chaque lecture (boucles d'attente)
  unsigned long getMillis() override { unsigned long n = now; now += step_per_read; return n; }
};

struct FakeRadio : mesh::Radio {
  std::vector<std::string> sent;
  std::vector<std::string> rx_queue;
  bool receiving = false;
  bool send_complete = true;
  bool start_ok = true;
  bool recv_mode = true;
  int begin_calls = 0, finished_calls = 0, agc_resets = 0;
  void begin() override { begin_calls++; }
  int recvRaw(uint8_t* b, int sz) override {
    if (rx_queue.empty()) return 0;
    std::string s = rx_queue.front(); rx_queue.erase(rx_queue.begin());
    memcpy(b, s.data(), s.size());
    return (int)s.size();
  }
  uint32_t getEstAirtimeFor(int len) override { return 100 + len; }
  float packetScore(float, int) override { return 0; }
  bool startSendRaw(const uint8_t* b, int len) override {
    if (!start_ok) return false;
    sent.push_back(std::string((const char*)b, len));
    return true;
  }
  bool isSendComplete() override { return send_complete; }
  void onSendFinished() override { finished_calls++; }
  void resetAGC() override { agc_resets++; }
  bool isInRecvMode() const override { return recv_mode; }
  bool isReceiving() override { return receiving; }
  float getLastRSSI() const override { return -77; }
  float getLastSNR() const override { return 5; }
};

struct RxCb : AprsRxCallback {
  int n = 0; std::string last; float rssi = 0, snr = 0;
  void onAprsPacketReceived(const uint8_t* d, uint8_t len, float r, float s) override {
    n++; last.assign((const char*)d, len); rssi = r; snr = s;
  }
};

static FakeClock clk;
static FakeRadio radio;
static AprsDispatcher* disp;

void setUp() {
  settings.radio = {};     // CAD off, pas d'AGC reset, pas de seuil d'interférence
  clk = FakeClock();
  radio = FakeRadio();
  disp = new AprsDispatcher(radio, clk);
  disp->begin();
}
void tearDown() { delete disp; }

static bool tx(const char* s, AprsPriority p = AprsPriority::Beacon, uint32_t delay_ms = 0) {
  return disp->send((const uint8_t*)s, (uint8_t)strlen(s), p, delay_ms);
}
// Avance le temps puis un passage de loop().
static void run(unsigned long advance_ms = 1) { clk.now += advance_ms; disp->loop(); }

static void test_send_rejects_empty_and_oversized() {
  uint8_t big[APRS_MAX_PACKET_SIZE + 1] = {};
  TEST_ASSERT_FALSE(disp->send(big, 0, AprsPriority::Beacon));
  TEST_ASSERT_FALSE(disp->send(big, 0, AprsPriority::Beacon));
  // uint8_t len : 256 ne tient pas, 255 oui
  TEST_ASSERT_TRUE(disp->send(big, 255, AprsPriority::Beacon));
}

static void test_nominal_tx_counts_and_airtime() {
  TEST_ASSERT_TRUE(tx("hello"));
  run();                                   // démarre le TX
  TEST_ASSERT_EQUAL(1, radio.sent.size());
  TEST_ASSERT_EQUAL_STRING("hello", radio.sent[0].c_str());
  TEST_ASSERT_EQUAL(0, disp->getPacketsSent());   // pas encore terminé
  run(40);                                 // isSendComplete() == true
  TEST_ASSERT_EQUAL(1, disp->getPacketsSent());
  TEST_ASSERT_EQUAL(40, disp->getTotalAirTimeTx());
  TEST_ASSERT_EQUAL(1, radio.finished_calls);
}

static void test_priority_order_regardless_of_insertion() {
  tx("low", AprsPriority::Low);
  tx("beacon", AprsPriority::Beacon);
  tx("digi", AprsPriority::Digipeat);
  tx("ack", AprsPriority::AckMessage);
  for (int i = 0; i < 8; i++) run(5);
  TEST_ASSERT_EQUAL(4, radio.sent.size());
  TEST_ASSERT_EQUAL_STRING("ack", radio.sent[0].c_str());
  TEST_ASSERT_EQUAL_STRING("digi", radio.sent[1].c_str());
  TEST_ASSERT_EQUAL_STRING("beacon", radio.sent[2].c_str());
  TEST_ASSERT_EQUAL_STRING("low", radio.sent[3].c_str());
}

static void test_same_priority_all_sent() {
  tx("a"); tx("b"); tx("c");
  for (int i = 0; i < 8; i++) run(5);
  TEST_ASSERT_EQUAL(3, radio.sent.size());
}

static void test_delay_holds_packet_back() {
  tx("later", AprsPriority::Beacon, 300);
  run(100);
  TEST_ASSERT_EQUAL(0, radio.sent.size());
  run(100);
  TEST_ASSERT_EQUAL(0, radio.sent.size());
  run(150);
  TEST_ASSERT_EQUAL(1, radio.sent.size());
}

// Un paquet urgent sans délai passe devant un paquet plus prioritaire mais retardé.
static void test_delayed_high_priority_does_not_block_ready_low() {
  tx("ack-later", AprsPriority::AckMessage, 500);
  tx("beacon-now", AprsPriority::Beacon, 0);
  run();
  TEST_ASSERT_EQUAL(1, radio.sent.size());
  TEST_ASSERT_EQUAL_STRING("beacon-now", radio.sent[0].c_str());
}

static void test_queue_full_then_frees_slot() {
  for (int i = 0; i < APRS_TX_QUEUE_SIZE; i++) TEST_ASSERT_TRUE(tx("x"));
  TEST_ASSERT_FALSE(tx("overflow"));
  run();                                   // un paquet sort de la file
  TEST_ASSERT_TRUE(tx("again"));
  TEST_ASSERT_FALSE(tx("overflow2"));
}

static void test_one_tx_at_a_time() {
  radio.send_complete = false;
  tx("a"); tx("b");
  run(); run(10); run(10);
  TEST_ASSERT_EQUAL(1, radio.sent.size());
  radio.send_complete = true;
  run(5);
  run(5);
  TEST_ASSERT_EQUAL(2, radio.sent.size());
}

static void test_start_send_failure_drops_packet_and_recovers() {
  radio.start_ok = false;
  tx("bad");
  run();
  TEST_ASSERT_EQUAL(0, radio.sent.size());
  TEST_ASSERT_EQUAL(0, disp->getPacketsSent());
  run(10);                                 // ne retente pas à l'infini : paquet abandonné
  radio.start_ok = true;
  run(10); run(10);
  TEST_ASSERT_EQUAL(0, radio.sent.size());
  tx("good");
  run(); run(10);
  TEST_ASSERT_EQUAL(1, radio.sent.size());
}

static void test_tx_timeout_abandons_without_counting() {
  radio.send_complete = false;
  tx("stuck");           // airtime 105 ms -> expiration à 1,5x = 157 ms
  run();
  run(100);
  TEST_ASSERT_EQUAL(0, disp->getPacketsSent());
  run(100);              // dépassé : abandon
  TEST_ASSERT_EQUAL(0, disp->getPacketsSent());
  TEST_ASSERT_EQUAL(0, disp->getTotalAirTimeTx());
  TEST_ASSERT_EQUAL(1, radio.finished_calls);
  // la radio est de nouveau utilisable
  radio.send_complete = true;
  tx("next");
  run(); run(10);
  TEST_ASSERT_EQUAL(2, radio.sent.size());
  TEST_ASSERT_EQUAL(1, disp->getPacketsSent());
}

// ---------- CAD / canal occupé ----------

static void test_channel_busy_defers_tx() {
  radio.receiving = true;
  tx("wait");
  run();
  TEST_ASSERT_EQUAL(0, radio.sent.size());
  run(100);                                // < 200 ms de retry
  TEST_ASSERT_EQUAL(0, radio.sent.size());
  radio.receiving = false;
  run(150);
  TEST_ASSERT_EQUAL(1, radio.sent.size());
  TEST_ASSERT_EQUAL(0, disp->getErrFlags());
}

static void test_channel_busy_too_long_forces_tx_and_flags() {
  radio.receiving = true;
  tx("forced");
  for (int i = 0; i < 30; i++) run(200);   // 6 s > 4 s
  TEST_ASSERT_EQUAL(1, radio.sent.size());
  TEST_ASSERT_TRUE(disp->getErrFlags() & ERR_EVENT_CAD_TIMEOUT);
  disp->resetErrFlags();
  TEST_ASSERT_EQUAL(0, disp->getErrFlags());
}

// ---------- RX ----------

static void test_rx_callback_receives_packet_and_counts() {
  RxCb cb;
  disp->setRxCallback(&cb);
  radio.rx_queue.push_back("incoming");
  run();
  TEST_ASSERT_EQUAL(1, cb.n);
  TEST_ASSERT_EQUAL_STRING("incoming", cb.last.c_str());
  TEST_ASSERT_EQUAL_FLOAT(-77, cb.rssi);
  TEST_ASSERT_EQUAL(1, disp->getPacketsReceived());
  TEST_ASSERT_EQUAL(100 + 8, disp->getTotalAirTimeRx());
}

static void test_rx_without_callback_is_dropped_safely() {
  radio.rx_queue.push_back("x");
  run();
  TEST_ASSERT_EQUAL(0, disp->getPacketsReceived());
}

static void test_radio_stuck_out_of_rx_sets_flag() {
  radio.recv_mode = false;
  run();                                    // transition détectée
  run(7000);
  TEST_ASSERT_EQUAL(0, disp->getErrFlags() & ERR_EVENT_STARTRX_TIMEOUT);
  run(2000);                                // > 8 s hors RX
  TEST_ASSERT_TRUE(disp->getErrFlags() & ERR_EVENT_STARTRX_TIMEOUT);
}

static void test_agc_reset_periodic_when_enabled() {
  settings.radio.aprs_agc_reset_interval_s = 10;
  run();                                    // arme l'échéance (déjà passée à t0)
  int base = radio.agc_resets;
  run(5000);
  TEST_ASSERT_EQUAL(base, radio.agc_resets);
  run(6000);
  TEST_ASSERT_EQUAL(base + 1, radio.agc_resets);
}

// ---------- Pause / resume ----------

static void test_pause_blocks_tx_and_resume_restores() {
  TEST_ASSERT_TRUE(disp->pause(0));
  TEST_ASSERT_TRUE(disp->isPaused());
  tx("queued");
  run(); run(500);
  TEST_ASSERT_EQUAL(0, radio.sent.size());
  int begins = radio.begin_calls;
  disp->resume();
  TEST_ASSERT_FALSE(disp->isPaused());
  TEST_ASSERT_EQUAL(begins + 1, radio.begin_calls);   // radio ré-initialisée en LoRa
  run(); run(10);
  TEST_ASSERT_EQUAL(1, radio.sent.size());            // le paquet en attente part
}

static void test_pause_blocks_rx() {
  RxCb cb;
  disp->setRxCallback(&cb);
  disp->pause(0);
  radio.rx_queue.push_back("x");
  run();
  TEST_ASSERT_EQUAL(0, cb.n);
  disp->resume();
  run();
  TEST_ASSERT_EQUAL(1, cb.n);
}

// Après une longue pause (météo, image, OTA), la radio n'est pas encore en RX : pas de contrôle de santé immédiat.
static void test_resume_after_long_pause_delays_health_check() {
  disp->pause(0);
  clk.now += 120000;
  disp->resume();
  TEST_ASSERT_TRUE(disp->msUntilNextAction(clk.now) >= 1000);
}

static void test_pause_waits_end_of_current_tx() {
  radio.send_complete = false;
  tx("inflight");
  run();
  TEST_ASSERT_EQUAL(1, radio.sent.size());
  radio.send_complete = true;               // le TX finit pendant l'attente de pause()
  TEST_ASSERT_TRUE(disp->pause(0));
  TEST_ASSERT_EQUAL(1, disp->getPacketsSent());   // compté comme terminé
  disp->resume();
}

static void test_pause_timeout_forces_end_of_stuck_tx() {
  radio.send_complete = false;
  tx("stuck");
  run();
  clk.step_per_read = 50;                   // l'horloge avance pendant l'attente (10 s)
  TEST_ASSERT_TRUE(disp->pause(0));
  clk.step_per_read = 0;
  TEST_ASSERT_EQUAL(0, disp->getPacketsSent());   // forcé, non compté
  TEST_ASSERT_EQUAL(1, radio.finished_calls);
  disp->resume();
  radio.send_complete = true;
  tx("after");
  run(); run(10);
  TEST_ASSERT_EQUAL(2, radio.sent.size());
}

// ---------- Échéances ----------

static void test_next_action_idle_is_health_check_only() {
  uint32_t w = disp->msUntilNextAction(clk.now);
  TEST_ASSERT_TRUE(w > 5000 && w <= 120000);   // pas de TX : seul le contrôle de santé périodique
}

static void test_next_action_with_pending_packet() {
  tx("a", AprsPriority::Beacon, 0);
  TEST_ASSERT_EQUAL(0, disp->msUntilNextAction(clk.now));
}

static void test_next_action_delayed_packet() {
  tx("a", AprsPriority::Beacon, 400);
  uint32_t w = disp->msUntilNextAction(clk.now);
  TEST_ASSERT_UINT32_WITHIN(5, 400, w);
}

static void test_next_action_picks_earliest_of_several() {
  tx("a", AprsPriority::Beacon, 900);
  tx("b", AprsPriority::Beacon, 250);
  tx("c", AprsPriority::Beacon, 600);
  TEST_ASSERT_UINT32_WITHIN(5, 250, disp->msUntilNextAction(clk.now));
}

static void test_next_action_while_tx_in_progress_is_expiry() {
  radio.send_complete = false;
  tx("a");
  run();
  uint32_t w = disp->msUntilNextAction(clk.now);
  TEST_ASSERT_TRUE(w > 0 && w <= 160);       // 1,5 x airtime
  run(200);                                  // expiré et abandonné
  TEST_ASSERT_TRUE(disp->msUntilNextAction(clk.now) > 5000);
}

static void test_next_action_waits_for_busy_channel_retry() {
  radio.receiving = true;
  tx("a");
  run();                                     // canal occupé : prochain essai dans 200 ms
  uint32_t w = disp->msUntilNextAction(clk.now);
  TEST_ASSERT_UINT32_WITHIN(5, 200, w);
}

static void test_next_action_paused_sleeps_forever() {
  disp->pause(0);
  TEST_ASSERT_EQUAL_UINT32(0xFFFFFFFFu, disp->msUntilNextAction(clk.now));
  disp->resume();
}

static void test_next_action_interference_threshold_forces_fast_polling() {
  settings.radio.aprs_interference_threshold = 6;
  TEST_ASSERT_UINT32_WITHIN(1, 50, disp->msUntilNextAction(clk.now));
}

static void test_next_action_agc_deadline() {
  settings.radio.aprs_agc_reset_interval_s = 10;
  run();
  run(5000);                                 // reprogramme/laisse ~5 s avant le prochain reset
  uint32_t w = disp->msUntilNextAction(clk.now);
  TEST_ASSERT_TRUE(w <= 10000);
}

int main() {
  UNITY_BEGIN();
  RUN_TEST(test_send_rejects_empty_and_oversized);
  RUN_TEST(test_nominal_tx_counts_and_airtime);
  RUN_TEST(test_priority_order_regardless_of_insertion);
  RUN_TEST(test_same_priority_all_sent);
  RUN_TEST(test_delay_holds_packet_back);
  RUN_TEST(test_delayed_high_priority_does_not_block_ready_low);
  RUN_TEST(test_queue_full_then_frees_slot);
  RUN_TEST(test_one_tx_at_a_time);
  RUN_TEST(test_start_send_failure_drops_packet_and_recovers);
  RUN_TEST(test_tx_timeout_abandons_without_counting);
  RUN_TEST(test_channel_busy_defers_tx);
  RUN_TEST(test_channel_busy_too_long_forces_tx_and_flags);
  RUN_TEST(test_rx_callback_receives_packet_and_counts);
  RUN_TEST(test_rx_without_callback_is_dropped_safely);
  RUN_TEST(test_radio_stuck_out_of_rx_sets_flag);
  RUN_TEST(test_agc_reset_periodic_when_enabled);
  RUN_TEST(test_pause_blocks_tx_and_resume_restores);
  RUN_TEST(test_pause_blocks_rx);
  RUN_TEST(test_resume_after_long_pause_delays_health_check);
  RUN_TEST(test_pause_waits_end_of_current_tx);
  RUN_TEST(test_pause_timeout_forces_end_of_stuck_tx);
  RUN_TEST(test_next_action_idle_is_health_check_only);
  RUN_TEST(test_next_action_with_pending_packet);
  RUN_TEST(test_next_action_delayed_packet);
  RUN_TEST(test_next_action_picks_earliest_of_several);
  RUN_TEST(test_next_action_while_tx_in_progress_is_expiry);
  RUN_TEST(test_next_action_waits_for_busy_channel_retry);
  RUN_TEST(test_next_action_paused_sleeps_forever);
  RUN_TEST(test_next_action_interference_threshold_forces_fast_polling);
  RUN_TEST(test_next_action_agc_deadline);
  return UNITY_END();
}
