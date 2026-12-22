// Tâche image (taskImage) dans le monde simulé : démarrage différé, séquence des paquets, refus, répétition,
// réception USB (imagePut) et émission au fil de l'eau (imageStream).
#include <unity.h>
#include <string.h>
#include <stdlib.h>
#include <string>
#include <mutex>
#include "tasks/tasks.h"
#include "aprs/ImageFsk.h"
#include "config/Settings.h"
#include "SimWorld.h"
#include "core/StringPrint.h"

extern Settings settings;

static char kDir[] = "/tmp/image_task_XXXXXX";
static const size_t ROM_SIZE = 600;  // 3 paquets : 251 + 251 + 98 octets

void setUp() {}
void tearDown() {}

static uint8_t romByte(size_t i) { return (uint8_t)(i * 7 + 1); }

static void writeRom() {
  std::string cmd = std::string("mkdir -p ") + kDir + "/littlefs";
  TEST_ASSERT_EQUAL(0, system(cmd.c_str()));
  FILE* f = fopen((std::string(kDir) + "/littlefs/img.webp").c_str(), "wb");
  for (size_t i = 0; i < ROM_SIZE; i++) fputc(romByte(i), f);
  fclose(f);
}

static std::vector<std::vector<uint8_t>> sent() {
  auto& w = SimWorld::instance();
  std::lock_guard<std::mutex> l(w.mutex);
  std::vector<std::vector<uint8_t>> v;
  for (auto& e : w.fsk_log) if (e.tx) v.push_back(e.data);
  return v;
}

static bool waitPackets(size_t n, unsigned long ms) {
  unsigned long t0 = millis();
  while (millis() - t0 < ms) {
    if (sent().size() >= n) return true;
    delay(20);
  }
  return false;
}

static bool waitIdle() {  // la tâche libère « occupé » après l'émission : une nouvelle demande est de nouveau acceptée
  unsigned long t0 = millis();
  while (millis() - t0 < 5000) {
    if (imageRequestSend(0) == nullptr) return true;  // lance une émission de plus : à compter par l'appelant
    delay(20);
  }
  return false;
}

static void startTask() {
  static bool started = false;
  if (started) return;
  xTaskCreate(taskImage, "img", 0, nullptr, 1, nullptr);
  started = true;
  unsigned long t0 = millis();
  while (millis() - t0 < 3000 && !strcmp(imageRequestSend(0) ?: "", "Radio 433 désactivée")) delay(20);  // attend le démarrage
}

static void test_refusals() {
  startTask();
  TEST_ASSERT_EQUAL_STRING("Pas d'image en ROM", imageRequestSend(0));
  writeRom();
  settings.image.speed_kbps = 7;
  TEST_ASSERT_NOT_NULL(strstr(imageRequestSend(0), "Débit inconnu"));
  settings.image.speed_kbps = 100;
  TEST_ASSERT_EQUAL_size_t(0, sent().size());
}

// L'ack d'une commande reçue par radio doit partir avant que la radio 433 soit prise.
static void test_start_is_delayed_and_second_request_refused() {
  startTask();
  writeRom();
  TEST_ASSERT_NULL(imageRequestSend(1500));
  delay(600);
  TEST_ASSERT_EQUAL_size_t(0, sent().size());                         // rien d'émis pendant le délai
  TEST_ASSERT_EQUAL_STRING("Émission en cours", imageRequestSend(0));
  TEST_ASSERT_TRUE_MESSAGE(waitPackets(4, 5000), "émission non démarrée après le délai");
}

// Paquet 0 émis deux fois (le premier d'une émission se perd), puis 1, 2 ; total = 3 partout ; dernier bloc complété par des 0.
static void test_packet_sequence_and_content() {
  startTask();
  delay(300);
  auto v = sent();
  TEST_ASSERT_EQUAL_size_t(4, v.size());
  const uint8_t seqs[4] = {0, 0, 1, 2};
  for (int k = 0; k < 4; k++) {
    TEST_ASSERT_EQUAL_size_t(IMG_PKT_LEN, v[k].size());
    TEST_ASSERT_EQUAL_UINT8(0, v[k][0]);
    TEST_ASSERT_EQUAL_UINT8(seqs[k], v[k][1]);
    TEST_ASSERT_EQUAL_UINT8(0, v[k][2]);
    TEST_ASSERT_EQUAL_UINT8(3, v[k][3]);
    size_t off = (size_t)seqs[k] * IMG_PKT_DATA;
    for (size_t i = 0; i < IMG_PKT_DATA; i++) {
      uint8_t expect = off + i < ROM_SIZE ? romByte(off + i) : 0;
      TEST_ASSERT_EQUAL_UINT8_MESSAGE(expect, v[k][IMG_PKT_HDR + i], "octet de données faux");
    }
  }
}

// img.repeat = 1 : deux émissions complètes à la suite pour une seule demande.
static void test_repeat() {
  startTask();
  settings.image.repeat = 1;
  size_t before = sent().size();
  TEST_ASSERT_TRUE(waitIdle());  // demande acceptée une fois la précédente terminée
  TEST_ASSERT_TRUE_MESSAGE(waitPackets(before + 8, 5000), "deux émissions attendues");
  delay(300);
  TEST_ASSERT_EQUAL_size_t(before + 8, sent().size());
  settings.image.repeat = 0;
}

// Flux d'entrée (USB simulé) : rend les octets donnés puis plus rien, comme un PC qui s'arrête en route.
class BufStream : public Stream {
public:
  BufStream(const uint8_t* data, size_t len) : _d(data), _n(len) {}
  int available() override { return (int)(_n - _pos); }
  int read() override { return _pos < _n ? _d[_pos++] : -1; }
  int peek() override { return _pos < _n ? _d[_pos] : -1; }
  size_t write(uint8_t) override { return 1; }
private:
  const uint8_t* _d;
  size_t _n;
  size_t _pos = 0;
};

static void noBeat() {}

static std::string romPath() { return std::string(kDir) + "/littlefs/img.webp"; }

static size_t fileSize(const std::string& path) {
  FILE* f = fopen(path.c_str(), "rb");
  if (!f) return 0;
  fseek(f, 0, SEEK_END);
  size_t n = (size_t)ftell(f);
  fclose(f);
  return n;
}

static void test_put_bad_size_refused() {
  char out[128];
  StringPrint sp(out, sizeof(out));
  BufStream in(nullptr, 0);
  TEST_ASSERT_FALSE(imagePut("0", in, sp, noBeat));
  TEST_ASSERT_NOT_NULL(strstr(out, "Taille invalide"));
}

// Image reçue en entier : écrite dans /img.webp, octet pour octet.
static void test_put_writes_rom() {
  uint8_t data[300];
  for (size_t i = 0; i < sizeof(data); i++) data[i] = (uint8_t)(255 - i);
  char out[160];
  StringPrint sp(out, sizeof(out));
  BufStream in(data, sizeof(data));
  TEST_ASSERT_TRUE(imagePut("300", in, sp, noBeat));
  TEST_ASSERT_NOT_NULL(strstr(out, "READY"));
  TEST_ASSERT_NOT_NULL(strstr(out, "Image en ROM : 300 octets, 2 paquets"));
  TEST_ASSERT_EQUAL_size_t(300, fileSize(romPath()));
  FILE* f = fopen(romPath().c_str(), "rb");
  uint8_t back[300];
  TEST_ASSERT_EQUAL_size_t(300, fread(back, 1, sizeof(back), f));
  fclose(f);
  TEST_ASSERT_EQUAL_UINT8_ARRAY(data, back, sizeof(data));
}

// Transfert coupé en route : l'ancienne image reste entière, pas de fichier temporaire laissé.
static void test_put_interrupted_keeps_old_image() {
  uint8_t data[100] = {};
  char out[160];
  StringPrint sp(out, sizeof(out));
  BufStream in(data, sizeof(data));
  TEST_ASSERT_FALSE(imagePut("600", in, sp, noBeat));
  TEST_ASSERT_NOT_NULL(strstr(out, "Échec après 100 octets"));
  TEST_ASSERT_EQUAL_size_t(300, fileSize(romPath()));
  TEST_ASSERT_EQUAL_size_t(0, fileSize(std::string(kDir) + "/littlefs/img.tmp"));
}

// Émission au fil de l'eau : mêmes paquets que depuis la ROM (paquet 0 doublé), rien n'est écrit.
static void test_stream_emits_packets() {
  startTask();
  uint8_t data[ROM_SIZE];
  for (size_t i = 0; i < ROM_SIZE; i++) data[i] = romByte(i);
  char out[128];
  StringPrint sp(out, sizeof(out));
  BufStream in(data, sizeof(data));
  const size_t before = sent().size();
  TEST_ASSERT_TRUE(imageStream("600", in, sp, noBeat));
  TEST_ASSERT_NOT_NULL(strstr(out, "Image émise"));
  auto v = sent();
  TEST_ASSERT_EQUAL_size_t(before + 4, v.size());
  TEST_ASSERT_EQUAL_UINT8(2, v[before + 3][1]);
  TEST_ASSERT_EQUAL_UINT8(romByte(2 * IMG_PKT_DATA), v[before + 3][IMG_PKT_HDR]);
}

// Flux plus court qu'annoncé : émission arrêtée et signalée.
static void test_stream_short_input_fails() {
  startTask();
  uint8_t data[100] = {};
  char out[128];
  StringPrint sp(out, sizeof(out));
  BufStream in(data, sizeof(data));
  TEST_ASSERT_FALSE(imageStream("600", in, sp, noBeat));
  TEST_ASSERT_NOT_NULL(strstr(out, "Échec de l'émission"));
}

static void injectRx(uint16_t seq, uint16_t total, float rssi) {
  uint8_t p[IMG_PKT_LEN];
  const uint8_t data[1] = {1};
  imageFskBuildPacket(p, seq, total, data, 1);
  auto& w = SimWorld::instance();
  std::lock_guard<std::mutex> l(w.mutex);
  RxQueueEntry e;
  e.data.assign(p, p + IMG_PKT_LEN);
  e.rssi = rssi;
  w.fsk_rx_queue.push_back(e);
}

static void injectCrcError() {
  auto& w = SimWorld::instance();
  std::lock_guard<std::mutex> l(w.mutex);
  w.fsk_rx_queue.push_back(RxQueueEntry{});  // entrée vide = CRC faux (Radio433HwSim)
}

static std::string otaStat() {
  char out[160];
  StringPrint sp(out, sizeof(out));
  otaPrintStat(sp);
  return out;
}

static bool waitStat(const char* expect) {
  unsigned long t0 = millis();
  while (millis() - t0 < 5000) {
    if (otaStat() == expect) return true;
    delay(20);
  }
  return false;
}

// Réception OTA FSK : doublon et CRC faux comptés à part, session close dès toutes les trames reçues.
static void test_ota_fsk_receive_counts_frames() {
  startTask();
  TEST_ASSERT_TRUE(waitStat("Aucune trame OTA reçue\n"));
  injectRx(0, 3, -70.0f);
  injectRx(0, 3, -70.0f);
  injectCrcError();
  injectRx(2, 3, -90.0f);
  injectRx(1, 3, -80.0f);
  TEST_ASSERT_NULL(otaRequestReceive(false, 0));
  TEST_ASSERT_EQUAL_STRING("Opération image en cours", otaRequestReceive(true, 0));
  TEST_ASSERT_TRUE_MESSAGE(waitStat("OTA FSK : 3/3 trames, 1 mauvaises, RSSI min -90 dBm\n"), otaStat().c_str());
}

// Même protocole en LoRa ; un débit FSK hors table est refusé avant de prendre la radio.
static void test_ota_lora_and_bad_fsk_speed() {
  startTask();
  injectRx(0, 1, -100.0f);
  const char* err = "";
  for (unsigned long t0 = millis(); err && millis() - t0 < 5000; delay(20)) err = otaRequestReceive(true, 0);  // attend la session précédente
  TEST_ASSERT_NULL(err);
  TEST_ASSERT_TRUE_MESSAGE(waitStat("OTA LoRa : 1/1 trames, 0 mauvaises, RSSI min -100 dBm\n"), otaStat().c_str());
  settings.ota.fsk_kbps = 7;
  TEST_ASSERT_NOT_NULL(strstr(otaRequestReceive(false, 0), "ota.fsk.speed inconnu"));
  settings.ota.fsk_kbps = 100;
}

int main() {
  if (!mkdtemp(kDir)) return 2;
  setenv("SIM_DATA_DIR", kDir, 1);
  getDefaultSettings(settings);
  UNITY_BEGIN();
  RUN_TEST(test_refusals);
  RUN_TEST(test_start_is_delayed_and_second_request_refused);
  RUN_TEST(test_packet_sequence_and_content);
  RUN_TEST(test_repeat);
  RUN_TEST(test_put_bad_size_refused);
  RUN_TEST(test_put_writes_rom);
  RUN_TEST(test_put_interrupted_keeps_old_image);
  RUN_TEST(test_stream_emits_packets);
  RUN_TEST(test_stream_short_input_fails);
  RUN_TEST(test_ota_fsk_receive_counts_frames);
  RUN_TEST(test_ota_lora_and_bad_fsk_speed);
  return UNITY_END();
}
