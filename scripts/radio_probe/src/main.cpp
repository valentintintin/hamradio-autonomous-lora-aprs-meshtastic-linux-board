// Sonde radio 433 + 868 de la carte principale. N'émet jamais : seulement begin() (détection), puis RSSI en écoute.
// Une ligne par radio et par seconde : OK <fréquence> rssi min/moy/max (dBm), ou ABSENTE <code RadioLib>.
// Plancher de bruit normal en LoRa BW125 : environ -110 à -100 dBm ; une valeur fixe (ex. -0.0) ou ABSENTE = puce muette.
// Puces : SX1268 en 433, SX1262 en 868.
// Broches = rp2040-lora-aprs/platformio.ini ([lora_433], [lora_868]).
#include <Arduino.h>
#include <RadioLib.h>

#define SAMPLES 50  // 50 relevés x 20 ms = 1 s par ligne

static SX1268 r433 = new Module(17, 20, 21, 22, SPI);   // NSS, DIO1, NRST, BUSY ; SPI0
static SX1262 r868 = new Module(13, 11, 10, 7, SPI1);   // SPI1

static bool ok433 = false, ok868 = false;

// Template : begin() est propre à chaque classe de puce
template <typename T>
static bool radioStart(T& r, float mhz, int rxen, const char* name) {
  // bw 125, sf 12 : réglage du répéteur ; 0 dBm : rien n'est émis de toute façon. TCXO 1,8 V comme le firmware.
  int16_t st = r.begin(mhz, 125.0, 12, 5, RADIOLIB_SX126X_SYNC_WORD_PRIVATE, 0, 8, 1.8f);
  if (st != RADIOLIB_ERR_NONE) st = r.begin(mhz, 125.0, 12, 5, RADIOLIB_SX126X_SYNC_WORD_PRIVATE, 0, 8, 0);  // sans TCXO
  if (st == RADIOLIB_ERR_NONE) {
    r.setDio2AsRfSwitch(true);
    r.setRfSwitchPins(rxen, RADIOLIB_NC);
    r.setRxBoostedGainMode(true);
    st = r.startReceive();
  }
  if (st != RADIOLIB_ERR_NONE) {
    Serial.printf("%s ABSENTE %d\n", name, (int)st);
    return false;
  }
  return true;
}

static void noiseFloor(SX126x& r, const char* name, float mhz) {
  float mn = 0, mx = -200, sum = 0;
  for (int i = 0; i < SAMPLES; i++) {
    float v = r.getRSSI(false);
    if (i == 0 || v < mn) mn = v;
    if (v > mx) mx = v;
    sum += v;
    delay(20);
  }
  Serial.printf("%s OK %.3f MHz rssi %.1f / %.1f / %.1f dBm\n", name, mhz, mn, sum / SAMPLES, mx);
}

void setup() {
  Serial.begin(115200);
  uint32_t t0 = millis();
  while (!Serial && millis() - t0 < 5000) delay(10);

  SPI.setSCK(18); SPI.setTX(19); SPI.setRX(16);
  pinMode(17, OUTPUT); digitalWrite(17, HIGH);
  SPI.begin(false);
  SPI1.setSCK(14); SPI1.setTX(15); SPI1.setRX(12);
  pinMode(13, OUTPUT); digitalWrite(13, HIGH);
  SPI1.begin(false);
  Serial.println("SONDE 433/868 : aucune emission");
}

void loop() {
  // Une radio absente est retentée à chaque tour : on peut la brancher en cours de route.
  if (!ok433) ok433 = radioStart(r433, 434.000f, 28, "433");
  if (!ok868) ok868 = radioStart(r868, 869.618f, 6, "868");
  if (ok433) noiseFloor(r433, "433", 434.000f);
  if (ok868) noiseFloor(r868, "868", 869.618f);
  if (!ok433 || !ok868) delay(1000);
}
