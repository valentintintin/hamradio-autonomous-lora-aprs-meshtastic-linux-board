#include "net/Eth.h"
#include "net/EthServer.h"
#include "cli/CliCommand.h"
#include "config/Settings.h"
#include "core/Log.h"
#include "target.h"
#include "tasks/task_heartbeat.h"

extern Settings settings;

#define TAG "ETH"

enum EthPowerRequest : uint8_t { ETH_REQ_NONE, ETH_REQ_ON, ETH_REQ_OFF };

static void runCommand(char* cmd, Print& out);

static EthServer server(eth_hw, runCommand);
static EthConfig config;
static bool started = false;
static bool chip_ok = false;
static bool link_up = false;
static bool phy_on = true;
static uint8_t power_request = ETH_REQ_NONE;  // écrit par toutes les tâches : __atomic_*
static uint32_t last_poll_ms = 0;
static uint32_t last_check_ms = 0;

// Une commande peut être lente et plusieurs clients se suivre dans le même tour : heartbeat autour de chacune.
static void runCommand(char* cmd, Print& out) {
  heartbeat(HB_CLI);
  cliRunRemote(cmd, out);
  heartbeat(HB_CLI);
}

static void startChip() {
  const bool was_ok = chip_ok;
  chip_ok = eth_hw.begin(config);
  if (chip_ok) {
    if (!phy_on) {
      eth_hw.setPhyPower(false);
    }
    LOG_I(TAG, "W5500 OK, %u.%u.%u.%u", config.ip[0], config.ip[1], config.ip[2], config.ip[3]);
  } else if (was_ok || !started) {  // une seule fois par panne
    LOG_W(TAG, "W5500 absent ou muet, nouvel essai toutes les %d s", ETH_CHECK_PERIOD_MS / 1000);
  }
}

void ethBegin() {
  if (!settings.eth.enabled) {
    return;
  }
  ethMacAddress(config.mac);
  memcpy(config.ip, settings.eth.ip, sizeof(config.ip));
  memcpy(config.mask, settings.eth.mask, sizeof(config.mask));
  memcpy(config.gateway, settings.eth.gateway, sizeof(config.gateway));
  startChip();
  last_check_ms = millis();
  started = true;
}

static void checkChip() {
  if (chip_ok && eth_hw.isAlive()) {
    return;
  }
  if (chip_ok) {
    LOG_W(TAG, "W5500 muet ou réinitialisé tout seul");
  }
  link_up = false;
  startChip();
  server.closeAll();  // les connexions n'ont pas survécu au reset
}

static void applyPowerRequest() {
  const uint8_t request = __atomic_exchange_n(&power_request, ETH_REQ_NONE, __ATOMIC_ACQ_REL);
  if (request == ETH_REQ_NONE || phy_on == (request == ETH_REQ_ON)) {
    return;
  }
  phy_on = request == ETH_REQ_ON;
  if (chip_ok) {
    server.closeAll();
    eth_hw.setPhyPower(phy_on);
  }
  link_up = false;
  LOG_I(TAG, "PHY %s", phy_on ? "allumé" : "en veille");
}

void ethPoll() {
  if (!started) {
    return;
  }
  applyPowerRequest();
  const uint32_t now = millis();
  if (now - last_check_ms >= ETH_CHECK_PERIOD_MS) {
    last_check_ms = now;
    checkChip();
  }
  if (!chip_ok || !phy_on) {
    return;
  }
  if (!eth_hw.eventPending() && now - last_poll_ms < ETH_FALLBACK_POLL_MS) {
    return;
  }
  last_poll_ms = now;
  link_up = eth_hw.isLinkUp();
  server.poll(now);
}

void ethRequestPower(bool on) {
  __atomic_store_n(&power_request, on ? ETH_REQ_ON : ETH_REQ_OFF, __ATOMIC_RELEASE);
}

// États en cache : pas d'accès à la puce, lisible depuis toutes les tâches.
void ethPrintStat(Print& out) {
  if (!started) {
    out.println("Ethernet désactivé (eth.enabled=false)");
    return;
  }
  const uint8_t* ip = config.ip;
  out.printf("Eth %u.%u.%u.%u, puce %s, PHY %s, lien %s, %u client(s)\n", ip[0], ip[1], ip[2], ip[3],
             chip_ok ? "OK" : "muette", phy_on ? "allumé" : "en veille", link_up ? "OK" : "absent",
             (unsigned)server.clientCount());
}
