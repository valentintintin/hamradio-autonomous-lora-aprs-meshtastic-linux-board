#pragma once

#define RADIOLIB_STATIC_ONLY 1

#include <RadioLib.h>
#include "InternalRp2040RTCClock.h"
#include <helpers/radiolib/CustomSX1262Wrapper.h>
#include <helpers/radiolib/RadioLibWrappers.h>
#include <helpers/SensorManager.h>
#include "MyBoard.h"
#include "aprs/I433RadioHw.h"
#include "aprs/NotifyingRadioLibWrapper.h"
#include "hal/rtc/ExternalRtc.h"

extern MeshRadioWrapper mesh_radio_driver;
extern InternalRp2040RTCClock rtc_clock;
extern SensorManager sensors;
extern MyBoard board;

extern CustomSX1262 radio_433_sx1262;
extern AprsRadioWrapper aprs_radio_driver;

extern I433RadioHw& radio_433_hw;

extern IExternalRtc& externalRtc;

bool mesh_radio_init();
bool aprs_radio_init();
void mesh_radio_health_check(bool (*reinit)());  // depuis la tâche mesh ; reinit = mesh_radio_reinit() + réglages MeshCore
bool mesh_radio_reinit();
void aprs_radio_health_check();  // à appeler sous le verrou radio 433
mesh::LocalIdentity radio_new_identity();
long radio_get_rng_seed();
void radio_set_params(float freq, float bw, uint8_t sf, uint8_t cr);
void radio_set_tx_power(int8_t power_dbm);

// Délais avant le premier tour des tâches (laisser les capteurs et la station météo démarrer).
// Le simulateur et les tests démarrent tout de suite : variant_native/target.h.
#define WEATHER_BOOT_DELAY_MS (120 * 1000)
#define ENERGY_BOOT_DELAY_MS  (10 * 1000)
#define SENSORS_BOOT_DELAY_MS (10 * 1000)

// Commandes CLI propres à la cible (simulateur : `sim ...`). Carte réelle : aucune, renvoie false.
bool targetCommand(const char* cmd, Print& out);

// Aliases attendus par MeshCore (simple_repeater etc.)
#define radio_driver mesh_radio_driver
#define radio_init mesh_radio_init
