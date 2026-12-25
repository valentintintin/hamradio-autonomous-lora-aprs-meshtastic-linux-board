#include <unity.h>
#include <string.h>
#include <stdio.h>
#include <unistd.h>
#include "mesh/MeshcoreRepeater.h"
#include "config/Settings.h"
#include "tasks/tasks.h"
#include "core/RadioActivityNotify.h"
#include "tasks/task_heartbeat.h"
#include "target.h"
#include "cli/CommandHandler.h"
#include "ExternalRtcSim.h"

extern MeshcoreRepeater the_mesh;
extern Settings settings;

// Décodage des canaux désactivé (MeshcoreRepeater.cpp) : à décommenter avec lui, comme les autres blocs de ce fichier.
// // Expose les membres protégés sans ajouter de donnée (cast du global).
// struct Probe : MeshcoreRepeater {
//   using MeshcoreRepeater::searchChannelsByHash;
//   using MeshcoreRepeater::onGroupDataRecv;
// };
// static Probe& probe() { return static_cast<Probe&>(the_mesh); }

static void clearChannels() {
  memset(settings.mesh_channels, 0, sizeof(settings.mesh_channels));
}
// static void setChannel(int i, const char* name, const char* region = "") {
//   strncpy(settings.mesh_channels[i].name, name, sizeof(settings.mesh_channels[i].name) - 1);
//   strncpy(settings.mesh_channels[i].region, region, sizeof(settings.mesh_channels[i].region) - 1);
// }
//
// // Oracle indépendant : secret = sha256(nom)[0..16], hash = sha256(secret)[0].
// static uint8_t hashOf(const char* name) {
//   uint8_t secret[16], h[1];
//   mesh::Utils::sha256(secret, 16, (const uint8_t*)name, strlen(name));
//   mesh::Utils::sha256(h, 1, secret, 16);
//   return h[0];
// }
//
// static int search(uint8_t h, mesh::GroupChannel* out, int max = 8) {
//   return probe().searchChannelsByHash(&h, out, max);
// }

void setUp() { clearChannels(); the_mesh.loadChannelsFromSettings(); }
void tearDown() {}

// static void test_channel_hash_lookup() {
//   setChannel(0, "alpha");
//   setChannel(3, "beta");
//   the_mesh.loadChannelsFromSettings();
//   mesh::GroupChannel c[8];
//   TEST_ASSERT_EQUAL(1, search(hashOf("alpha"), c));
//   TEST_ASSERT_EQUAL_UINT8(hashOf("alpha"), c[0].hash[0]);
//   TEST_ASSERT_EQUAL(1, search(hashOf("beta"), c));
//   // un hash non configuré ne donne rien
//   uint8_t other = 1;
//   while (other == hashOf("alpha") || other == hashOf("beta") || other == 0) other++;
//   TEST_ASSERT_EQUAL(0, search(other, c));
// }
//
// static void test_public_channel_hash() {
//   setChannel(0, "Public");
//   the_mesh.loadChannelsFromSettings();
//   mesh::GroupChannel c[8];
//   TEST_ASSERT_EQUAL(1, search(0x11, c));  // hash connu du canal public MeshCore
//   // insensible à la casse comme addChannel (strcasecmp)
//   setChannel(0, "pUbLiC");
//   the_mesh.loadChannelsFromSettings();
//   TEST_ASSERT_EQUAL(1, search(0x11, c));
// }
//
// // Slot vide (name "") ne doit jamais matcher, même si hash[0]==0 par hasard.
// static void test_empty_slot_never_matches_hash_zero() {
//   setChannel(0, "alpha");
//   the_mesh.loadChannelsFromSettings();
//   mesh::GroupChannel c[8];
//   int n = search(0x00, c);
//   if (hashOf("alpha") == 0) TEST_ASSERT_EQUAL(1, n);
//   else TEST_ASSERT_EQUAL(0, n);
// }
//
// static void test_hash_collision_and_max_matches() {
//   // cherche deux noms au même hash[0]
//   char na[16] = "", nb[16] = "";
//   bool found = false;
//   for (int i = 0; i < 400 && !found; i++) {
//     snprintf(na, sizeof(na), "c%d", i);
//     for (int j = i + 1; j < 400 && !found; j++) {
//       snprintf(nb, sizeof(nb), "c%d", j);
//       found = hashOf(na) == hashOf(nb);
//     }
//   }
//   TEST_ASSERT_TRUE(found);
//   setChannel(1, na);
//   setChannel(5, nb);
//   the_mesh.loadChannelsFromSettings();
//   mesh::GroupChannel c[8];
//   TEST_ASSERT_EQUAL(2, search(hashOf(na), c));
//   TEST_ASSERT_EQUAL(1, search(hashOf(na), c, 1));  // max_matches respecté
//   TEST_ASSERT_EQUAL(0, search(hashOf(na), c, 0));
// }
//
// static void test_reload_is_deferred_and_clears_removed() {
//   setChannel(0, "alpha");
//   the_mesh.loadChannelsFromSettings();
//   mesh::GroupChannel c[8];
//   TEST_ASSERT_EQUAL(1, search(hashOf("alpha"), c));
//
//   clearChannels();
//   setChannel(0, "gamma");
//   the_mesh.requestChannelReload();
//   // pas appliqué tant que la tâche mesh n'a pas appelé Apply
//   TEST_ASSERT_EQUAL(1, search(hashOf("alpha"), c));
//   the_mesh.requestChannelReloadApply();
//   if (hashOf("alpha") != hashOf("gamma")) TEST_ASSERT_EQUAL(0, search(hashOf("alpha"), c));
//   TEST_ASSERT_EQUAL(1, search(hashOf("gamma"), c));
//
//   // flag consommé : un Apply sans nouvelle demande ne recharge pas
//   clearChannels();
//   setChannel(0, "delta");
//   the_mesh.requestChannelReloadApply();
//   TEST_ASSERT_EQUAL(1, search(hashOf("gamma"), c));
// }
//
// static void test_removed_slot_cleared_on_load() {
//   setChannel(2, "alpha");
//   the_mesh.loadChannelsFromSettings();
//   settings.mesh_channels[2].name[0] = '\0';
//   the_mesh.loadChannelsFromSettings();
//   mesh::GroupChannel c[8];
//   TEST_ASSERT_EQUAL(0, search(hashOf("alpha"), c));
// }
//
// static void test_channel_name_max_length_accepted() {
//   // 31 caractères = max du buffer de 32
//   char name[32];
//   memset(name, 'x', 31);
//   name[31] = 0;
//   setChannel(0, name);
//   the_mesh.loadChannelsFromSettings();
//   mesh::GroupChannel c[8];
//   TEST_ASSERT_EQUAL(1, search(hashOf(name), c));
// }
//
// static void test_rx_group_text_does_not_crash() {
//   setChannel(0, "alpha");
//   the_mesh.loadChannelsFromSettings();
//   mesh::GroupChannel c[8];
//   search(hashOf("alpha"), c);
//   uint8_t buf[64] = {0};
//   uint32_t ts = 1234;
//   memcpy(buf, &ts, 4);
//   buf[4] = 0;
//   memcpy(buf + 5, "hello", 5);
//   probe().onGroupDataRecv(nullptr, PAYLOAD_TYPE_GRP_TXT, c[0], buf, 10);
//   probe().onGroupDataRecv(nullptr, PAYLOAD_TYPE_GRP_TXT, c[0], buf, 3);  // trop court
//   TEST_PASS();
// }

static void test_command_my_passthrough() {
  char reply[160] = {0};
  char cmd[] = "my uptime";
  the_mesh.handleCommand(0, cmd, reply);
  TEST_ASSERT_EQUAL_STRING_LEN("Uptime: ", reply, 8);
}

static void test_command_my_with_prefix_and_spaces() {
  char reply[160] = {0};
  char cmd[] = "   7f|my uptime";
  the_mesh.handleCommand(0, cmd, reply);
  TEST_ASSERT_EQUAL_STRING_LEN("7f|Uptime: ", reply, 11);
}

static void test_command_my_reply_is_bounded() {
  // "my list" est long : le tampon fourni par task_mesh (160) ne doit pas déborder,
  // l'appel borne à CLI_RADIO_REPLY_MAX_LEN - préfixe.
  char reply[400];
  memset(reply, 'Z', sizeof(reply));
  char cmd[] = "ab|my list";
  the_mesh.handleCommand(0, cmd, reply);
  TEST_ASSERT_EQUAL_STRING_LEN("ab|", reply, 3);
  size_t n = strlen(reply);
  TEST_ASSERT_TRUE(n <= CLI_RADIO_REPLY_MAX_LEN);
}

static void test_command_not_my_goes_to_meshcore() {
  char reply[160] = {0};
  char cmd[] = "ver";
  the_mesh.handleCommand(0, cmd, reply);
  TEST_ASSERT_NOT_NULL(strstr(reply, "MC "));  // getFirmwareVer(): "<app> / MC <ver>"
}

static void test_apply_radio_prefs() {
  NodePrefs* p = the_mesh.getNodePrefs();
  p->freq = 869.618f;
  p->bw = 62.5f;
  p->sf = 8;
  p->cr = 5;
  p->tx_power_dbm = 14;
  the_mesh.applyRadioPrefs();
  TEST_ASSERT_EQUAL_FLOAT(869.618f, mesh_radio_driver.getFreq());
  TEST_ASSERT_EQUAL_FLOAT(62.5f, mesh_radio_driver.getBw());
  TEST_ASSERT_EQUAL_UINT8(8, mesh_radio_driver.getSf());
  TEST_ASSERT_EQUAL_UINT8(5, mesh_radio_driver.getCr());
  TEST_ASSERT_EQUAL_INT8(14, mesh_radio_driver.getTxPowerDbm());
}

// --- task_mesh : meshRunCommand ---

static void fakeMeshTask(void*) {
  for (;;) ulTaskNotifyTake(pdTRUE, portMAX_DELAY);  // ne traite jamais la commande
}

// Lance la vraie tâche mesh (une seule fois) et attend qu'elle ait bouclé après la commande
// précédente (test_run_command_back_to_back vérifie, lui, l'enchaînement sans attente).
static void meshTaskReady() {
  static bool started = false;
  if (!started) {
    started = true;
    xTaskCreate(taskMeshLoop, "mesh", 0, nullptr, 1, nullptr);
  }
  unsigned long hb = g_heartbeat_ms[HB_MESH];
  for (int i = 0; i < 1000 && g_heartbeat_ms[HB_MESH] == hb; i++) delay(1);
  TEST_ASSERT_TRUE_MESSAGE(g_heartbeat_ms[HB_MESH] != hb, "la tâche mesh boucle");
}

static void test_run_command_inactive() {
  g_mesh_task_handle = nullptr;
  char reply[32] = "sentinel";
  TEST_ASSERT_EQUAL(MESH_CMD_INACTIVE, meshRunCommand("ver", reply, sizeof(reply)));
  TEST_ASSERT_EQUAL_STRING("sentinel", reply);
}

static void test_run_command_busy_then_recovers() {
  TaskHandle_t h = nullptr;
  xTaskCreate(fakeMeshTask, "fake", 0, nullptr, 1, &h);
  g_mesh_task_handle = h;
  char reply[160] = "sentinel";
  unsigned long t0 = millis();
  TEST_ASSERT_EQUAL(MESH_CMD_BUSY, meshRunCommand("my uptime", reply, sizeof(reply)));
  unsigned long dt = millis() - t0;
  TEST_ASSERT_TRUE_MESSAGE(dt >= 4900 && dt < 6000, "délai de 5 s");
  TEST_ASSERT_EQUAL_STRING("sentinel", reply);  // reply non modifié

  // commande précédente toujours en attente : refus immédiat, tampons non réutilisés
  t0 = millis();
  TEST_ASSERT_EQUAL(MESH_CMD_BUSY, meshRunCommand("ver", reply, sizeof(reply)));
  TEST_ASSERT_TRUE(millis() - t0 < 200);

  // la vraie tâche démarre : finit l'ancienne commande puis accepte les nouvelles
  meshTaskReady();
  TEST_ASSERT_EQUAL(MESH_CMD_OK, meshRunCommand("my uptime", reply, sizeof(reply)));
  TEST_ASSERT_EQUAL_STRING_LEN("Uptime: ", reply, 8);
}

static void test_run_command_ok_fast_and_truncates_reply() {
  meshTaskReady();
  char reply[6];
  unsigned long t0 = millis();
  TEST_ASSERT_EQUAL(MESH_CMD_OK, meshRunCommand("my uptime", reply, sizeof(reply)));
  TEST_ASSERT_TRUE_MESSAGE(millis() - t0 < 500, "réveil immédiat par notification");
  TEST_ASSERT_EQUAL(5, strlen(reply));  // tronqué proprement, terminé par NUL
  // la réponse de la commande précédente ne fuit pas dans la suivante
  char big[160];
  meshTaskReady();
  TEST_ASSERT_EQUAL(MESH_CMD_OK, meshRunCommand("my uptime", big, sizeof(big)));
  meshTaskReady();
  TEST_ASSERT_EQUAL(MESH_CMD_OK, meshRunCommand("my bogus", big, sizeof(big)));
  TEST_ASSERT_NULL(strstr(big, "Uptime"));
}

// Commandes enchaînées sans attente : aucun « busy » parasite, et chaque réponse est celle de
// sa propre commande (jamais celle de la précédente).
static void test_run_command_back_to_back() {
  meshTaskReady();
  char reply[160];
  for (int i = 0; i < 50; i++) {
    const bool uptime = (i % 2) == 0;
    TEST_ASSERT_EQUAL(MESH_CMD_OK, meshRunCommand(uptime ? "my uptime" : "my bogus", reply, sizeof(reply)));
    TEST_ASSERT_EQUAL(uptime, strstr(reply, "Uptime") != nullptr);
  }
}

static void test_mesh_loop_heartbeat_period() {
  meshTaskReady();
  unsigned long a = g_heartbeat_ms[HB_MESH];
  delay(100);
  unsigned long b = g_heartbeat_ms[HB_MESH];
  TEST_ASSERT_TRUE_MESSAGE(b != a, "la boucle mesh tourne");
  // plafond d'attente 20 ms : le dernier heartbeat ne date jamais de plus de ~100 ms
  for (int i = 0; i < 10; i++) {
    delay(37);
    TEST_ASSERT_TRUE(millis() - g_heartbeat_ms[HB_MESH] < 100);
  }
}

// `time` reçue par MeshCore : l'horloge interne ET la puce RX8025T doivent être mises à jour.
static void test_time_command_writes_external_rtc() {
  auto& chip = static_cast<ExternalRtcSim&>(externalRtc);
  rtc_clock.setCurrentTime(1700000000);
  chip.last_written = 0;
  char cmd[40], reply[160] = {};
  const uint32_t target = 1800000000;
  snprintf(cmd, sizeof(cmd), "time %lu", (unsigned long)target);
  the_mesh.handleCommand(0, cmd, reply);
  TEST_ASSERT_NOT_NULL(strstr(reply, "OK - clock set"));
  TEST_ASSERT_TRUE(rtc_clock.getCurrentTime() >= target);
  TEST_ASSERT_TRUE(chip.last_written >= target && chip.last_written < target + 5);
}

// Heure refusée (horloge qui reculerait) : la puce ne doit pas être touchée.
static void test_time_command_refused_leaves_external_rtc() {
  auto& chip = static_cast<ExternalRtcSim&>(externalRtc);
  rtc_clock.setCurrentTime(1800000000);
  chip.last_written = 0;
  char reply[160] = {};
  the_mesh.handleCommand(0, (char*)"time 1700000000", reply);
  TEST_ASSERT_NULL(strstr(reply, "OK - clock set"));
  TEST_ASSERT_EQUAL_UINT32(0, chip.last_written);
}

int main() {
  UNITY_BEGIN();
  // RUN_TEST(test_channel_hash_lookup);
  // RUN_TEST(test_public_channel_hash);
  // RUN_TEST(test_empty_slot_never_matches_hash_zero);
  // RUN_TEST(test_hash_collision_and_max_matches);
  // RUN_TEST(test_reload_is_deferred_and_clears_removed);
  // RUN_TEST(test_removed_slot_cleared_on_load);
  // RUN_TEST(test_channel_name_max_length_accepted);
  // RUN_TEST(test_rx_group_text_does_not_crash);
  RUN_TEST(test_command_my_passthrough);
  RUN_TEST(test_command_my_with_prefix_and_spaces);
  RUN_TEST(test_command_my_reply_is_bounded);
  RUN_TEST(test_command_not_my_goes_to_meshcore);
  RUN_TEST(test_apply_radio_prefs);
  RUN_TEST(test_time_command_writes_external_rtc);
  RUN_TEST(test_time_command_refused_leaves_external_rtc);
  RUN_TEST(test_run_command_inactive);
  RUN_TEST(test_run_command_busy_then_recovers);
  RUN_TEST(test_run_command_ok_fast_and_truncates_reply);
  RUN_TEST(test_run_command_back_to_back);
  RUN_TEST(test_mesh_loop_heartbeat_period);
  int r = UNITY_END();
  fflush(stdout);
  _exit(r);  // les tâches simulées tournent encore : pas de destructeurs statiques en course

}
