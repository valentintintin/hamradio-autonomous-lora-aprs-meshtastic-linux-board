#include "target.h"

#include <Arduino.h>
#include <helpers/ArduinoHelpers.h>
#include "InternalRp2040RTCClock.h"
#include "Radio433HwReal.h"
#include "Spi433Bus.h"
#include "W5500PortReal.h"
#include <pico/unique_id.h>
#include "ExternalRtcReal.h"
#include "hal/i2c/I2CBus.h"
#include "RadioHealthSx126x.h"

extern I2CBus i2c_bus;

MyBoard board;

static FeedingRadioHal mesh_radio_hal(SPI1, RADIOLIB_DEFAULT_SPI_SETTINGS, g_mesh_task_handle, HB_MESH);
static RADIO_CLASS mesh_radio_hw = new Module(&mesh_radio_hal, P_LORA_NSS, P_LORA_DIO_1, P_LORA_RESET, P_LORA_BUSY);
MeshRadioWrapper mesh_radio_driver(mesh_radio_hw, board);

static Spi433RadioHal radio_433_spi;
Custom433 radio_433_sx1268 = new Module(&radio_433_spi, P_APRS_NSS, P_APRS_DIO_1, P_APRS_RESET, P_APRS_BUSY);
AprsRadioWrapper aprs_radio_driver(radio_433_sx1268, board);

static Radio433HwReal radio_433_hw_real(radio_433_sx1268);
I433RadioHw& radio_433_hw = radio_433_hw_real;

// rtc_clock est directement l'horloge interne RP2040, volontairement PAS un
// AutoDiscoverRTCClock ici : son probe RX8130CE sonde l'adresse I2C 0x32,
// qui est aussi celle du RX8025T de cette carte mais avec un protocole
// différent — il le prendrait à tort pour un RX8130CE et corromprait
// silencieusement les lectures/écritures d'heure. Le RX8025T est donc géré
// exclusivement via externalRtc, synchronisé vers rtc_clock au boot.
InternalRp2040RTCClock rtc_clock;
SensorManager sensors;

static ExternalRtcReal external_rtc_real(i2c_bus, Wire);
IExternalRtc& externalRtc = external_rtc_real;

static W5500PortReal w5500_port;
static W5500 w5500(w5500_port);
IEthHw& eth_hw = w5500;

// Adresse administrée localement (bit 1 du premier octet), tirée du numéro unique de la flash.
void ethMacAddress(uint8_t mac[6]) {
  pico_unique_board_id_t id;
  pico_get_unique_board_id(&id);
  memcpy(mac, &id.id[2], 6);
  mac[0] = (mac[0] & 0xFE) | 0x02;
}

static bool mesh_configured = true;  // faux : la dernière configuration du 868 a échoué

bool mesh_radio_init() {
  SPI1.setSCK(P_LORA_SCLK);
  SPI1.setTX(P_LORA_MOSI);
  SPI1.setRX(P_LORA_MISO);

  pinMode(P_LORA_NSS, OUTPUT);
  digitalWrite(P_LORA_NSS, HIGH);

  SPI1.begin(false);

  mesh_configured = mesh_radio_hw.std_init(NULL); // NULL = skip l'init SPI interne à std_init, déjà faite ci-dessus
  return mesh_configured;
}

// SPI1 déjà initialisé au boot : on refait seulement la config puce (std_init = reset matériel via begin()).
bool mesh_radio_reinit() {
  mesh_configured = mesh_radio_hw.std_init(NULL);
  if (!mesh_configured) {
    return false;
  }
  mesh_radio_driver.begin();
  return true;
}

void mesh_radio_health_check(bool (*reinit)()) {
  sx126xHealthCheck(RADIO_ID_MESH, mesh_radio_hw, mesh_radio_driver, mesh_configured, reinit);
}

bool aprs_radio_init() {
  spi433Begin();

  int16_t state = radio_433_sx1268.begin(
    APRS_FREQ, APRS_BW, APRS_SF, APRS_CR,
    RADIOLIB_SX126X_SYNC_WORD_PRIVATE,
    APRS_TX_POWER,
    8
  );

  if (state != RADIOLIB_ERR_NONE) {
    // retry avec le dernier argument (TCXO) à 0 = désactivé
    state = radio_433_sx1268.begin(
      APRS_FREQ, APRS_BW, APRS_SF, APRS_CR,
      RADIOLIB_SX126X_SYNC_WORD_PRIVATE,
      APRS_TX_POWER, 8, 0
    );
  }

  if (state != RADIOLIB_ERR_NONE) {
    return false;
  }

  radio_433_sx1268.setCRC(2);
  radio_433_sx1268.setCurrentLimit(APRS_CURRENT_LIMIT);
  radio_433_sx1268.setDio2AsRfSwitch(APRS_DIO2_AS_RF_SWITCH);
  radio_433_sx1268.setRxBoostedGainMode(APRS_RX_BOOSTED_GAIN);
  radio_433_sx1268.setRfSwitchPins(APRS_RXEN, RADIOLIB_NC);

  return true;
}

static bool aprs_radio_reinit() {
  // Même séquence que AprsDispatcher::restartRadio() : begin() = reset matériel.
  if (!radio_433_hw.switchToLora()) {
    return false;
  }
  aprs_radio_driver.begin();
  return true;
}

void aprs_radio_health_check() {
  sx126xHealthCheck(RADIO_ID_APRS, radio_433_sx1268, aprs_radio_driver, radio_433_hw_real.isLoraConfigured(), aprs_radio_reinit);
}

mesh::LocalIdentity radio_new_identity() {
  RadioNoiseListener rng(mesh_radio_hw);
  return mesh::LocalIdentity(&rng);
}

long radio_get_rng_seed() {
  long seed = 0;
  for (int i = 0; i < 4; i++) {
    seed = (seed << 8) | ((uint8_t)(mesh_radio_hw.getRSSI() * 100) & 0xFF);
    delay(10);
  }
  return seed;
}

void radio_set_params(float freq, float bw, uint8_t sf, uint8_t cr) {
  mesh_radio_hw.setFrequency(freq);
  mesh_radio_hw.setBandwidth(bw);
  mesh_radio_hw.setSpreadingFactor(sf);
  mesh_radio_hw.setCodingRate(cr);
}

void radio_set_tx_power(int8_t power_dbm) {
  mesh_radio_hw.setOutputPower(power_dbm);
}

bool targetCommand(const char*, Print&) {
  return false;
}

// Le hook idle du 2e cœur (SMP) est vide par défaut : sans ça il tourne à vide en permanence.
void passiveIdle() { __wfe(); }
