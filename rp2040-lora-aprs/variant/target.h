#pragma once

#define RADIOLIB_STATIC_ONLY 1

#include <RadioLib.h>
#include "InternalRp2040RTCClock.h"
#include <helpers/radiolib/CustomSX1262Wrapper.h>
#include <helpers/radiolib/RadioLibWrappers.h>
#include <helpers/SensorManager.h>
#include "MyBoard.h"
#include "radio/I433RadioHw.h"
#include "radio/NotifyingRadioLibWrapper.h"
#include "hal/rtc/ExternalRtc.h"
#include "hal/net/IEthHw.h"

extern MeshRadioWrapper mesh_radio_driver;
extern InternalRp2040RTCClock rtc_clock;
extern SensorManager sensors;
extern MyBoard board;

// L'E22-400M33S embarque un SX1268, dont la chaîne de version ("SX1268") est refusée par la classe SX1262 de RadioLib :
// begin() renvoyait -2 (puce introuvable) et la radio 433 restait sourde. On reste un CustomSX1262 (les casts de
// CustomSX1262Wrapper l'exigent) en déclarant la bonne puce. Table de puissance PA : celle du SX1262 (même PA).
class Custom433 : public CustomSX1262 {
public:
  Custom433(Module* mod) : CustomSX1262(mod) { chipType = RADIOLIB_SX1268_CHIP_TYPE; }
};

extern Custom433 radio_433_sx1268;
extern AprsRadioWrapper aprs_radio_driver;

extern I433RadioHw& radio_433_hw;

extern IExternalRtc& externalRtc;

extern IEthHw& eth_hw;
void ethMacAddress(uint8_t mac[6]);  // stable et propre à cette carte

bool mesh_radio_init();
bool aprs_radio_init();
void mesh_radio_health_check(bool (*reinit)());  // depuis la tâche mesh ; reinit = mesh_radio_reinit() + réglages MeshCore
bool mesh_radio_reinit();
void aprs_radio_health_check();  // depuis la tâche aprs
mesh::LocalIdentity radio_new_identity();
long radio_get_rng_seed();
void radio_set_params(float freq, float bw, uint8_t sf, uint8_t cr);
void radio_set_tx_power(int8_t power_dbm);

// Délais avant le premier tour des tâches (laisser les capteurs et la station météo démarrer).
// Le simulateur et les tests démarrent tout de suite : variant_native/target.h.
#define WEATHER_BOOT_DELAY_MS (120 * 1000)
#define BEACON_BOOT_DELAY_MS  (90 * 1000)  // anti TX storm
#define SENSORS_BOOT_DELAY_MS (10 * 1000)

// Commandes CLI propres à la cible (simulateur : `sim ...`). Carte réelle : aucune, renvoie false.
bool targetCommand(const char* cmd, Print& out);

// Aliases attendus par MeshCore (simple_repeater etc.)
#define radio_driver mesh_radio_driver
#define radio_init mesh_radio_init
