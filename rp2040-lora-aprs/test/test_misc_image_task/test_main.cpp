// Tâche image (taskImage) dans le monde simulé : démarrage différé, séquence des paquets, refus, répétition.
#include <unity.h>
#include <string.h>
#include <stdlib.h>
#include <string>
#include <mutex>
#include "tasks/tasks.h"
#include "aprs/ImageFsk.h"
#include "config/Settings.h"
#include "SimWorld.h"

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
    if (imageRequestSend(100, 0) == nullptr) return true;  // lance une émission de plus : à compter par l'appelant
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
  while (millis() - t0 < 3000 && !strcmp(imageRequestSend(7, 0) ?: "", "Radio 433 désactivée")) delay(20);  // attend le démarrage
}

static void test_refusals() {
  startTask();
  TEST_ASSERT_EQUAL_STRING("Pas d'image en ROM", imageRequestSend(100, 0));
  writeRom();
  TEST_ASSERT_NOT_NULL(strstr(imageRequestSend(7, 0), "Débit inconnu"));
  TEST_ASSERT_EQUAL_size_t(0, sent().size());
}

// L'ack d'une commande reçue par radio doit partir avant que la radio 433 soit prise.
static void test_start_is_delayed_and_second_request_refused() {
  startTask();
  writeRom();
  TEST_ASSERT_NULL(imageRequestSend(300, 1500));
  delay(600);
  TEST_ASSERT_EQUAL_size_t(0, sent().size());                         // rien d'émis pendant le délai
  TEST_ASSERT_EQUAL_STRING("Émission en cours", imageRequestSend(100, 0));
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

int main() {
  if (!mkdtemp(kDir)) return 2;
  setenv("SIM_DATA_DIR", kDir, 1);
  getDefaultSettings(settings);
  UNITY_BEGIN();
  RUN_TEST(test_refusals);
  RUN_TEST(test_start_is_delayed_and_second_request_refused);
  RUN_TEST(test_packet_sequence_and_content);
  RUN_TEST(test_repeat);
  return UNITY_END();
}
