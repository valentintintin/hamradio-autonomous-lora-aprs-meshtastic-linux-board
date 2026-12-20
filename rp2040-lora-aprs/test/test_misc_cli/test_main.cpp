// taskCli lit Serial = stdin en natif : on remplace fd 0 par un tube et fd 1 par un fichier de capture.
#include <unity.h>
#include <fcntl.h>
#include <stdlib.h>
#include <string.h>
#include <string>
#include <unistd.h>
#include "tasks/tasks.h"
#include "aprs/SstvTransmitter.h"

extern SstvTransmitter sstv_transmitter;

static int g_wfd = -1, g_saved_out = -1, g_cap_fd = -1;
static char CAP[] = "/tmp/misc_cli_XXXXXX";  // dossier créé dans main(), capture dedans
static std::string capFile() { return std::string(CAP) + "/capture.txt"; }

static void startCapture() {
  fflush(stdout);
  g_cap_fd = open(capFile().c_str(), O_RDWR | O_CREAT | O_TRUNC, 0644);
  g_saved_out = dup(1);
  dup2(g_cap_fd, 1);
}
static std::string readCap() {
  fflush(stdout);
  std::string s;
  char buf[512];
  lseek(g_cap_fd, 0, SEEK_SET);
  ssize_t n;
  while ((n = read(g_cap_fd, buf, sizeof(buf))) > 0) s.append(buf, n);
  return s;
}
static std::string endCapture() {
  std::string s = readCap();
  dup2(g_saved_out, 1);
  close(g_saved_out);
  close(g_cap_fd);
  return s;
}
static void feed(const char* s) { TEST_ASSERT_EQUAL((ssize_t)strlen(s), write(g_wfd, s, strlen(s))); }
static void feedBytes(const uint8_t* p, size_t n) {
  while (n) {
    ssize_t w = write(g_wfd, p, n > 4096 ? 4096 : n);
    TEST_ASSERT_TRUE(w > 0);
    p += w; n -= w;
  }
}
static bool waitFor(const char* needle, unsigned long ms = 2000) {
  unsigned long t0 = millis();
  while (millis() - t0 < ms) {
    if (readCap().find(needle) != std::string::npos) return true;
    delay(20);
  }
  return false;
}
static int count(const std::string& s, const char* needle) {
  int n = 0;
  for (size_t p = s.find(needle); p != std::string::npos; p = s.find(needle, p + 1)) n++;
  return n;
}

void setUp() {
  sstv_transmitter.cancelUpload();
  settings.cw_sstv.sstv_mode = 0;
  startCapture();
}
void tearDown() {
  endCapture();
}

static void test_crlf_and_plain_lf() {
  feed("uptime\r\n");
  TEST_ASSERT_TRUE(waitFor("Uptime:"));
  feed("uptime\n");
  delay(200);
  TEST_ASSERT_EQUAL(2, count(readCap(), "Uptime:"));
}

static void test_command_split_across_writes_and_leading_spaces() {
  feed("   upt");
  delay(100);
  feed("ime\r");
  delay(100);
  TEST_ASSERT_EQUAL(0, count(readCap(), "Uptime:"));  // pas de '\n' : rien d'exécuté
  feed("\n");
  TEST_ASSERT_TRUE(waitFor("Uptime:"));
}

static void test_empty_lines_ignored_and_multiple_commands_in_one_write() {
  feed("\n\r\n   \nuptime\nuptime\n\n");
  delay(400);
  std::string s = readCap();
  TEST_ASSERT_EQUAL(2, count(s, "Uptime:"));
  TEST_ASSERT_EQUAL(0, count(s, "inconnue"));
}

static void test_unknown_command_logged() {
  feed("frobnicate now\n");
  TEST_ASSERT_TRUE(waitFor("Commande inconnue: frobnicate now"));
}

static void test_long_line_truncated_and_tail_dropped() {
  // 159 caractères conservés ; le reste jusqu'au '\n' est ignoré, sans déborder ni contaminer la suite.
  std::string junk(159, 'x');
  std::string line = junk + " uptime\n";
  feed(line.c_str());
  TEST_ASSERT_TRUE(waitFor("Commande inconnue"));
  std::string s = readCap();
  TEST_ASSERT_NOT_NULL(strstr(s.c_str(), junk.c_str()));
  TEST_ASSERT_EQUAL(0, count(s, "Uptime:"));  // la fin " uptime" n'est pas exécutée
  std::string big(2000, 'y');
  big += "\nuptime\n";
  feed(big.c_str());
  TEST_ASSERT_TRUE(waitFor("Uptime:"));
  TEST_ASSERT_EQUAL(1, count(readCap(), "Uptime:"));
}

static void test_mesh_command_without_mesh_task() {
  feed("mesh ver\n");
  TEST_ASSERT_TRUE(waitFor("Radio 868 désactivée"));
}

static void test_image_refused_when_aprs_disabled() {
  settings.system.aprs_enabled = false;
  feed("image 230400\nuptime\n");
  TEST_ASSERT_TRUE(waitFor("Radio 433 désactivée"));
  TEST_ASSERT_TRUE(waitFor("Uptime:"));  // la suite reste lue comme des commandes, pas comme des octets d'image
  settings.system.aprs_enabled = true;
}

static void test_image_wrong_size_not_switched_to_binary() {
  feed("image 5\nuptime\n");
  TEST_ASSERT_TRUE(waitFor("Uptime:"));  // la ligne suivante reste une commande
  std::string s = readCap();
  TEST_ASSERT_NOT_NULL(strstr(s.c_str(), "230400"));
  TEST_ASSERT_FALSE(sstv_transmitter.isUploadComplete());
}

static void test_image_upload_binary_with_newlines_not_parsed() {
  const uint32_t N = 320 * 240 * 3;
  feed("image 230400\n");
  delay(100);
  static uint8_t data[N];
  for (uint32_t i = 0; i < N; i++) data[i] = (i % 7 == 0) ? '\n' : (i % 5 == 0 ? '\r' : 'u');
  feedBytes(data, N);
  unsigned long t0 = millis();
  while (!sstv_transmitter.isUploadComplete() && millis() - t0 < 5000) delay(20);
  TEST_ASSERT_TRUE(sstv_transmitter.isUploadComplete());
  TEST_ASSERT_EQUAL_UINT32(N, sstv_transmitter.uploadWrittenBytes());
  feed("uptime\n");
  TEST_ASSERT_TRUE(waitFor("Uptime:"));
  TEST_ASSERT_EQUAL(0, count(readCap(), "inconnue"));  // aucun octet d'image pris pour une commande
}

static void test_image_upload_inactivity_timeout_cancels() {
  feed("image 230400\n");
  delay(100);
  uint8_t part[1000];
  memset(part, 'a', sizeof(part));
  feedBytes(part, sizeof(part));
  delay(500);
  TEST_ASSERT_EQUAL_UINT32(1000, sstv_transmitter.uploadWrittenBytes());
  delay(10500);  // IMAGE_UPLOAD_INACTIVITY_TIMEOUT_MS = 10 s
  TEST_ASSERT_EQUAL_UINT32(0, sstv_transmitter.uploadWrittenBytes());
  TEST_ASSERT_FALSE(sstv_transmitter.isUploadComplete());
  feed("uptime\n");
  TEST_ASSERT_TRUE(waitFor("Uptime:"));
}

int main() {
  if (!mkdtemp(CAP)) return 2;
  setenv("SIM_DATA_DIR", CAP, 1);
  LittleFS.begin();
  settings.system.aprs_enabled = true;  // sinon `image <n>` est refusée (radio 433 désactivée)
  int p[2];
  if (pipe(p) != 0) return 2;
  dup2(p[0], 0);
  g_wfd = p[1];
  xTaskCreate(taskCli, "cli", 0, nullptr, 1, nullptr);
  delay(100);
  UNITY_BEGIN();
  RUN_TEST(test_crlf_and_plain_lf);
  RUN_TEST(test_command_split_across_writes_and_leading_spaces);
  RUN_TEST(test_empty_lines_ignored_and_multiple_commands_in_one_write);
  RUN_TEST(test_unknown_command_logged);
  RUN_TEST(test_long_line_truncated_and_tail_dropped);
  RUN_TEST(test_mesh_command_without_mesh_task);
  RUN_TEST(test_image_refused_when_aprs_disabled);
  RUN_TEST(test_image_wrong_size_not_switched_to_binary);
  RUN_TEST(test_image_upload_binary_with_newlines_not_parsed);
  RUN_TEST(test_image_upload_inactivity_timeout_cancels);
  int r = UNITY_END();
  fflush(stdout);
  unlink(capFile().c_str());
  if (system((std::string("rm -rf ") + CAP).c_str()) != 0) r = 2;
  _exit(r);
}
