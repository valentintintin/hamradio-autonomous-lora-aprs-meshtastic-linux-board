#include <unity.h>
#include <stdlib.h>
#include <string.h>
#include <string>
#include <thread>
#include <unistd.h>
#include "aprs/SstvTransmitter.h"
#include "aprs/AprsDispatcher.h"
#include "core/StringPrint.h"
#include "cli/CommandHandler.h"

extern SstvTransmitter sstv_transmitter;
extern AprsDispatcher aprs_dispatcher;

static char outbuf[200];

void setUp() {
  sstv_transmitter.cancelUpload();
  settings.cw_sstv.sstv_mode = 0;  // robot36 320x240
  outbuf[0] = 0;
}
void tearDown() {}

static const uint32_t ROBOT36 = 320 * 240 * 3;

static void test_expected_bytes_per_mode_and_fallback() {
  settings.cw_sstv.sstv_mode = 0;
  TEST_ASSERT_EQUAL_UINT32(230400, sstv_transmitter.expectedImageBytes());
  settings.cw_sstv.sstv_mode = 2;  // martin1 320x256
  TEST_ASSERT_EQUAL_UINT32(245760, sstv_transmitter.expectedImageBytes());
  settings.cw_sstv.sstv_mode = 7;
  TEST_ASSERT_EQUAL_UINT32(245760, sstv_transmitter.expectedImageBytes());
  settings.cw_sstv.sstv_mode = 200;  // index invalide : repli robot36, pas de lecture hors tableau
  TEST_ASSERT_EQUAL_UINT32(230400, sstv_transmitter.expectedImageBytes());
}

static void test_begin_upload_size_check() {
  StringPrint sp(outbuf, sizeof(outbuf));
  TEST_ASSERT_FALSE(sstv_transmitter.beginImageUpload(1234, &sp));
  TEST_ASSERT_NOT_NULL(strstr(outbuf, "230400"));
  TEST_ASSERT_NOT_NULL(strstr(outbuf, "1234"));
  TEST_ASSERT_FALSE(sstv_transmitter.beginImageUpload(ROBOT36 + 1, nullptr));  // out nul toléré
  TEST_ASSERT_FALSE(sstv_transmitter.writeImageChunk((const uint8_t*)"x", 1));  // rien d'ouvert
  TEST_ASSERT_TRUE(sstv_transmitter.beginImageUpload(ROBOT36, nullptr));
}

static void test_chunked_upload_completes_exactly() {
  TEST_ASSERT_TRUE(sstv_transmitter.beginImageUpload(ROBOT36, nullptr));
  static uint8_t chunk[1000];
  memset(chunk, 0xAB, sizeof(chunk));
  uint32_t sent = 0;
  while (sent + sizeof(chunk) < ROBOT36) {
    TEST_ASSERT_TRUE(sstv_transmitter.writeImageChunk(chunk, sizeof(chunk)));
    sent += sizeof(chunk);
    TEST_ASSERT_FALSE(sstv_transmitter.isUploadComplete());
  }
  TEST_ASSERT_EQUAL_UINT32(sent, sstv_transmitter.uploadWrittenBytes());
  // dernier bloc plus grand que le reste : tronqué à la taille annoncée
  TEST_ASSERT_TRUE(sstv_transmitter.writeImageChunk(chunk, sizeof(chunk)));
  TEST_ASSERT_TRUE(sstv_transmitter.isUploadComplete());
  TEST_ASSERT_EQUAL_UINT32(ROBOT36, sstv_transmitter.uploadWrittenBytes());
  TEST_ASSERT_FALSE(sstv_transmitter.writeImageChunk(chunk, 10));  // plus rien à écrire
  TEST_ASSERT_EQUAL_UINT32(ROBOT36, sstv_transmitter.uploadWrittenBytes());
  File f = LittleFS.open(SSTV_IMAGE_PATH, "r");
  TEST_ASSERT_TRUE(f);
  TEST_ASSERT_EQUAL_UINT32(ROBOT36, (uint32_t)f.size());
  f.close();
}

static void test_cancel_resets_and_removes_file() {
  TEST_ASSERT_TRUE(sstv_transmitter.beginImageUpload(ROBOT36, nullptr));
  uint8_t d[100] = {0};
  sstv_transmitter.writeImageChunk(d, sizeof(d));
  sstv_transmitter.cancelUpload();
  TEST_ASSERT_EQUAL_UINT32(0, sstv_transmitter.uploadWrittenBytes());
  TEST_ASSERT_FALSE(sstv_transmitter.isUploadComplete());
  TEST_ASSERT_FALSE(LittleFS.exists(SSTV_IMAGE_PATH));
  TEST_ASSERT_FALSE(sstv_transmitter.writeImageChunk(d, 1));
  // nouvel upload après annulation : repart de zéro
  TEST_ASSERT_TRUE(sstv_transmitter.beginImageUpload(ROBOT36, nullptr));
  TEST_ASSERT_EQUAL_UINT32(0, sstv_transmitter.uploadWrittenBytes());
}

static void completeUpload() {
  TEST_ASSERT_TRUE(sstv_transmitter.beginImageUpload(ROBOT36, nullptr));
  static uint8_t blk[ROBOT36];
  memset(blk, 0x55, sizeof(blk));
  TEST_ASSERT_TRUE(sstv_transmitter.writeImageChunk(blk, sizeof(blk)));
  TEST_ASSERT_TRUE(sstv_transmitter.isUploadComplete());
}

static void test_transmit_request_flow() {
  StringPrint sp(outbuf, sizeof(outbuf));
  TEST_ASSERT_FALSE(sstv_transmitter.requestTransmit(&sp));  // pas d'image
  TEST_ASSERT_NOT_NULL(strstr(outbuf, "Aucune image"));
  TEST_ASSERT_FALSE(sstv_transmitter.consumeTransmitRequest());

  completeUpload();
  TEST_ASSERT_TRUE(sstv_transmitter.requestTransmit(nullptr));
  TEST_ASSERT_TRUE(sstv_transmitter.consumeTransmitRequest());
  TEST_ASSERT_FALSE(sstv_transmitter.consumeTransmitRequest());  // consommée une seule fois

  sstv_transmitter.transmit();  // sim : lit l'image, ne transmet rien
  TEST_ASSERT_FALSE(sstv_transmitter.isTransmitting());
  TEST_ASSERT_FALSE(sstv_transmitter.isUploadComplete());  // image consommée
  TEST_ASSERT_FALSE(LittleFS.exists(SSTV_IMAGE_PATH));
  TEST_ASSERT_FALSE(sstv_transmitter.requestTransmit(nullptr));
}

// Pendant transmit() (bloqué ici sur le verrou radio tenu par le test) :
// l'image est relue, donc ni upload, ni suppression, ni nouvelle émission.
struct TxGuard {
  std::thread t;
  TxGuard() {
    TEST_ASSERT_TRUE(aprs_dispatcher.pause(pdMS_TO_TICKS(1000)));
    t = std::thread([] { sstv_transmitter.transmit(); });
    unsigned long t0 = millis();
    while (!sstv_transmitter.isTransmitting() && millis() - t0 < 2000) delay(5);
    TEST_ASSERT_TRUE(sstv_transmitter.isTransmitting());
  }
  void release() {
    aprs_dispatcher.resume();
    t.join();
  }
};

static void test_upload_refused_while_transmitting() {
  completeUpload();
  TxGuard g;
  StringPrint sp(outbuf, sizeof(outbuf));
  bool began = sstv_transmitter.beginImageUpload(ROBOT36, &sp);
  bool exists = LittleFS.exists(SSTV_IMAGE_PATH);
  g.release();
  TEST_ASSERT_FALSE(began);
  TEST_ASSERT_NOT_NULL(strstr(outbuf, "en cours"));
  TEST_ASSERT_TRUE_MESSAGE(exists, "l'image en cours d'émission ne doit pas être touchée");
}

static void test_cancel_does_not_delete_image_while_transmitting() {
  completeUpload();
  TxGuard g;
  bool cancelled = sstv_transmitter.cancelUpload();
  bool exists = LittleFS.exists(SSTV_IMAGE_PATH);
  g.release();
  TEST_ASSERT_FALSE(cancelled);
  TEST_ASSERT_TRUE(exists);
}

// La CLI ne doit pas annoncer « Upload annulé » quand l'annulation est refusée.
static void test_cli_cancel_says_transmission_in_progress() {
  settings.system.aprs_enabled = true;
  completeUpload();
  CommandHandler cli;
  TxGuard g;
  StringPrint sp(outbuf, sizeof(outbuf));
  cli.execute("image cancel", sp, true);
  g.release();
  TEST_ASSERT_EQUAL_STRING("Émission SSTV en cours\n", outbuf);
}

static void test_send_request_refused_while_transmitting() {
  completeUpload();
  TxGuard g;
  bool accepted = sstv_transmitter.requestTransmit(nullptr);
  g.release();
  TEST_ASSERT_FALSE(accepted);
}

static char g_dir[] = "/tmp/misc_sstv_XXXXXX";

int main() {
  setenv("SIM_DATA_DIR", mkdtemp(g_dir), 1);
  LittleFS.begin();
  UNITY_BEGIN();
  RUN_TEST(test_expected_bytes_per_mode_and_fallback);
  RUN_TEST(test_begin_upload_size_check);
  RUN_TEST(test_chunked_upload_completes_exactly);
  RUN_TEST(test_cancel_resets_and_removes_file);
  RUN_TEST(test_transmit_request_flow);
  RUN_TEST(test_upload_refused_while_transmitting);
  RUN_TEST(test_cancel_does_not_delete_image_while_transmitting);
  RUN_TEST(test_cli_cancel_says_transmission_in_progress);
  RUN_TEST(test_send_request_refused_while_transmitting);
  int r = UNITY_END();
  fflush(stdout);
  if (system((std::string("rm -rf ") + g_dir).c_str()) != 0) r = 2;
  _exit(r);
}
