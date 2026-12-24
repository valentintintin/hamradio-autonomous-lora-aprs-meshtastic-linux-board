#include "target.h"

#include <Arduino.h>
#include <helpers/ArduinoHelpers.h>
#include "InternalRp2040RTCClock.h"
#include "SimWorld.h"
#include "core/Log.h"
#include "Radio433HwSim.h"
#include "ExternalRtcSim.h"
#include "SimCli.h"
#include "EthHwSim.h"

MyBoard board;

SimRadio mesh_radio_driver(SimWorld::instance().mesh_log, SimWorld::instance().mesh_rx_queue, "MESH-RADIO");
SimRadio aprs_radio_driver(SimWorld::instance().aprs_log, SimWorld::instance().aprs_rx_queue, "APRS-RADIO");

static Radio433HwSim radio_433_hw_sim;
I433RadioHw& radio_433_hw = radio_433_hw_sim;

static ExternalRtcSim external_rtc_sim;
IExternalRtc& externalRtc = external_rtc_sim;

static InternalRp2040RTCClock fallback_clock;
AutoDiscoverRTCClock rtc_clock(fallback_clock);
SensorManager sensors;

static EthHwSim eth_hw_sim;
IEthHw& eth_hw = eth_hw_sim;

void ethMacAddress(uint8_t mac[6]) {
  static const uint8_t SIM_MAC[6] = {0x02, 0, 0, 0, 0, 1};
  memcpy(mac, SIM_MAC, sizeof(SIM_MAC));
}

bool mesh_radio_init() {
  rtc_clock.begin(Wire); // Wire natif : endTransmission() échoue toujours -> fallback systématique sur InternalRp2040RTCClock
  return true;
}

bool aprs_radio_init() {
  return true;
}

void mesh_radio_health_check(bool (*)()) {}
bool mesh_radio_reinit() { return true; }
void aprs_radio_health_check() {}  // pas de puce SX126x en simulateur

mesh::LocalIdentity radio_new_identity() {
  StdRNG rng;
  return mesh::LocalIdentity(&rng);
}

long radio_get_rng_seed() {
  return (long)::random(1, 0x7FFFFFFF);
}

void radio_set_params(float freq, float bw, uint8_t sf, uint8_t cr) {
  LOG_I("MESH-RADIO", "radio_set_params(%.3f, %.1f, %d, %d) — ignoré en simulateur", freq, bw, sf, cr);
}

void radio_set_tx_power(int8_t power_dbm) {
  LOG_I("MESH-RADIO", "radio_set_tx_power(%d) — ignoré en simulateur", power_dbm);
}

bool targetCommand(const char* cmd, Print& out) {
  return simHandleCommand(cmd, out);
}
