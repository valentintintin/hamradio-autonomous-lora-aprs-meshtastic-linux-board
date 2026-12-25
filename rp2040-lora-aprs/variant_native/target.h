#pragma once

#include <helpers/AutoDiscoverRTCClock.h>
#include <helpers/SensorManager.h>
#include "SimRadio.h"
#include "MyBoard.h"
#include "radio/I433RadioHw.h"
#include "hal/rtc/ExternalRtc.h"
#include "hal/net/IEthHw.h"

extern SimRadio mesh_radio_driver;
extern AutoDiscoverRTCClock rtc_clock;
extern SensorManager sensors;
extern MyBoard board;

extern SimRadio aprs_radio_driver;

extern I433RadioHw& radio_433_hw;

extern IExternalRtc& externalRtc;

extern IEthHw& eth_hw;
void ethMacAddress(uint8_t mac[6]);  // stable et propre à cette carte

bool mesh_radio_init();
bool aprs_radio_init();
void mesh_radio_health_check(bool (*reinit)());
bool mesh_radio_reinit();
void aprs_radio_health_check();
mesh::LocalIdentity radio_new_identity();
long radio_get_rng_seed();

#define WEATHER_BOOT_DELAY_MS 0
#define BEACON_BOOT_DELAY_MS  0
#define SENSORS_BOOT_DELAY_MS 0

// Commandes `sim ...` (SimCli.cpp).
bool targetCommand(const char* cmd, Print& out);

// Aliases attendus par MeshCore (simple_repeater etc.)
#define radio_driver mesh_radio_driver
#define radio_init mesh_radio_init
