// Testeur LoRa 433 + image des relais de la carte principale. Protocole texte, une ligne par message, 115200 :
//   PC -> carte : lora <MHz> <bw> <sf> <cr> | power <dBm> | tx <texte> | relays
//                 ota fsk <kbit/s> <n> | ota lora <n>  (n trames de test au format OTA du répéteur, fréquence courante)
//                 wx <°C> <hum%> <dir°> <vent m/s> <rafale m/s> <pluie mm> <uv brut> <lux>  (trame FSK station WH65B)
//   carte -> PC : OTA ok <n> <ms> | OTA err <code>,
//                 READY, RX <rssi> <snr> <hex>, RXERR <code>, TX ok|err <code>, WX ok|err <relu: T H dir vent rafale pluie uv lux>, RELAY <n> on|off <ms>, RELAYS <1010>
// Réglages par défaut = ceux du répéteur (BW125, SF12, CR5, sync privé, CRC 2 octets), mais sur 434.000 MHz :
// tous les tests radio se font hors des fréquences réelles (APRS 433.775, WH65B 433.92). `lora` change aussi la fréquence FSK.
#include <Arduino.h>
#include <RadioLib.h>
#include <FineOffsetWH65B.h>

#define RELAY_COUNT 4
#define DEBOUNCE_MS 20  // les contacts rebondissent ; les impulsions de 150 ms de la carte restent visibles

static const uint8_t relay_pins[RELAY_COUNT] = RELAY_PINS;

static SX1262 radio = new Module(P_LORA_NSS, P_LORA_DIO_1, P_LORA_RESET, P_LORA_BUSY, SPI1);
static float freq = 434.000f, bw = 125.0f;
static uint8_t sf = 12, cr = 5;
static int8_t power_dbm = 0;  // banc : faible puissance, la carte principale émet jusqu'à 2 W
static volatile bool rx_flag = false;

static void onRx() { rx_flag = true; }

static bool radioConfigure() {
  int16_t st = radio.begin(freq, bw, sf, cr, RADIOLIB_SX126X_SYNC_WORD_PRIVATE, power_dbm, 8, 1.8f);
  if (st != RADIOLIB_ERR_NONE) {
    Serial.printf("ERR begin %d\n", st);
    return false;
  }
  radio.setCRC(2);
  radio.setDio2AsRfSwitch(true);
  radio.setRfSwitchPins(SX126X_RXEN, RADIOLIB_NC);
  radio.setRxBoostedGainMode(true);
  radio.setPacketReceivedAction(onRx);
  st = radio.startReceive();
  if (st != RADIOLIB_ERR_NONE) {
    Serial.printf("ERR startReceive %d\n", st);
  }
  return st == RADIOLIB_ERR_NONE;
}

static void handleRx() {
  rx_flag = false;
  uint8_t buf[256];
  size_t len = radio.getPacketLength();
  int16_t st = radio.readData(buf, min(len, sizeof(buf)));
  if (st != RADIOLIB_ERR_NONE) {
    Serial.printf("RXERR %d\n", st);
  } else {
    Serial.print("RX ");  // pas de printf("%f") dans cette libc
    Serial.print(radio.getRSSI(), 0);
    Serial.print(' ');
    Serial.print(radio.getSNR(), 1);
    Serial.print(' ');
    for (size_t i = 0; i < len && i < sizeof(buf); i++) Serial.printf("%02x", buf[i]);
    Serial.println();
  }
  radio.startReceive();
}

static void sendAprs(const char* text) {
  uint8_t buf[256] = {'<', 0xFF, 0x01};  // en-tête LoRa APRS
  size_t n = min(strlen(text), sizeof(buf) - 3);
  memcpy(buf + 3, text, n);
  int16_t st = radio.transmit(buf, n + 3);
  if (st == RADIOLIB_ERR_NONE) Serial.println("TX ok"); else Serial.printf("TX err %d\n", st);
  rx_flag = false;       // la fin d'émission lève la même interruption qu'une réception
  radio.startReceive();  // transmit() laisse la radio en veille
}

// Encode une trame WH65B (inverse exact de FineOffsetWH65B::decode), l'émet en FSK comme la vraie station,
// puis revient en LoRa. Octets 17..26 à 0 : le décodeur ne les lit pas.
static void sendWh65b(float t, int hum, int dir, float avg, float gust, float rain, int uv, float lux) {
  uint8_t b[WH65B_PAYLOAD_LEN] = {0};
  int temp = lroundf(t * 10 + 400), wind = lroundf(avg / 0.51f / 0.125f);
  b[0] = 0x24;
  b[1] = 0x42;
  b[2] = dir & 0xFF;
  b[3] = ((dir >> 1) & 0x80) | (((wind >> 8) & 1) << 4) | ((temp >> 8) & 7);  // bit 3 à 0 : pile OK
  b[4] = temp & 0xFF;
  b[5] = hum;
  b[6] = wind & 0xFF;
  b[7] = lroundf(gust / 0.51f);
  int r = lroundf(rain / 0.254f), l = lroundf(lux * 10);
  b[8] = r >> 8; b[9] = r & 0xFF;
  b[10] = uv >> 8; b[11] = uv & 0xFF;
  b[12] = l >> 16; b[13] = l >> 8; b[14] = l;
  uint8_t crc = 0, sum = 0;
  for (int i = 0; i < 15; i++) {
    crc ^= b[i];
    for (int j = 0; j < 8; j++) crc = (crc & 0x80) ? (crc << 1) ^ 0x31 : (crc << 1);
  }
  b[15] = crc;
  for (int i = 0; i < 16; i++) sum += b[i];
  b[16] = sum;

  WH65BData d = FineOffsetWH65B::decode(b);
  if (!d.crc_ok) { Serial.println("WX err encodage"); return; }

  // Mêmes réglages que Radio433HwReal::switchToFskWh65bWeather ; préambule 32 bits pour une émission plus franche.
  uint8_t sync[] = {0x2D, 0xD4};
  radio.clearPacketReceivedAction();
  int16_t st = radio.beginFSK(freq, 17.24f, 35.7f, 270.0f, power_dbm, 32, 1.8f);
  if (st == RADIOLIB_ERR_NONE) st = radio.setEncoding(RADIOLIB_ENCODING_NRZ);
  if (st == RADIOLIB_ERR_NONE) st = radio.setCRC(0);
  if (st == RADIOLIB_ERR_NONE) st = radio.fixedPacketLengthMode(WH65B_PAYLOAD_LEN);
  if (st == RADIOLIB_ERR_NONE) st = radio.setSyncWord(sync, 2);
  if (st == RADIOLIB_ERR_NONE) {
    radio.setDio2AsRfSwitch(true);
    radio.setRfSwitchPins(SX126X_RXEN, RADIOLIB_NC);
    st = radio.transmit(b, WH65B_PAYLOAD_LEN);
  }
  if (st == RADIOLIB_ERR_NONE) {
    Serial.print("WX ok ");
    Serial.print(d.temperature_C, 1); Serial.print(' ');
    Serial.print(d.humidity); Serial.print(' ');
    Serial.print(d.wind_dir_deg); Serial.print(' ');
    Serial.print(d.wind_avg_m_s, 2); Serial.print(' ');
    Serial.print(d.wind_max_m_s, 2); Serial.print(' ');
    Serial.print(d.rainfall_mm, 2); Serial.print(' ');
    Serial.print(d.uv); Serial.print(' ');
    Serial.println(d.light_lux, 1);
  } else {
    Serial.printf("WX err %d\n", st);
  }
  radioConfigure();  // retour LoRa + écoute
}

// Trame OTA/image du répéteur (ImageFsk.h) : 255 octets = seq, total (uint16 big-endian) + 251 octets de motif.
#define OTA_PKT_LEN 255
static void buildOtaPacket(uint8_t* p, uint16_t seq, uint16_t total) {
  p[0] = seq >> 8; p[1] = seq; p[2] = total >> 8; p[3] = total;
  for (int i = 4; i < OTA_PKT_LEN; i++) p[i] = (uint8_t)(seq + i);
}

// Copie de la table de rp2040-lora-aprs/src/radio/ImageFsk.cpp (débit, déviation, filtre RX).
struct FskProfile { uint16_t kbps; float dev, rxBw; };
static const FskProfile FSK_PROFILES[] = {
  {12, 3.0f, 19.5f}, {30, 7.5f, 78.2f}, {50, 12.5f, 78.2f}, {100, 25.0f, 156.2f},
  {150, 37.5f, 234.3f}, {200, 50.0f, 312.0f}, {300, 80.0f, 467.0f},
};

// n trames seq 0..n-1 (total n). FSK : mêmes réglages que l'image du répéteur ; LoRa : réglages `lora` courants.
static void sendOta(const FskProfile* fsk, uint16_t n) {
  static uint8_t p[OTA_PKT_LEN];
  int16_t st = RADIOLIB_ERR_NONE;
  radio.clearPacketReceivedAction();
  if (fsk) {
    st = radio.beginFSK(freq, fsk->kbps, fsk->dev, fsk->rxBw, power_dbm, 32, 1.8f);
    if (st == RADIOLIB_ERR_NONE) st = radio.setDataShaping(RADIOLIB_SHAPING_0_5);
    radio.setDio2AsRfSwitch(true);
    radio.setRfSwitchPins(SX126X_RXEN, RADIOLIB_NC);
  }
  const uint32_t t0 = millis();
  for (uint16_t s = 0; st == RADIOLIB_ERR_NONE && s < n; s++) {
    buildOtaPacket(p, s, n);
    st = radio.transmit(p, OTA_PKT_LEN);
    delay(5);  // le répéteur relance sa réception entre deux trames
  }
  if (st == RADIOLIB_ERR_NONE) Serial.printf("OTA ok %u %lu\n", n, (unsigned long)(millis() - t0));
  else Serial.printf("OTA err %d\n", st);
  radioConfigure();  // retour LoRa + écoute
}

static void printRelays() {
  Serial.print("RELAYS ");
  for (uint8_t i = 0; i < RELAY_COUNT; i++) Serial.print(digitalRead(relay_pins[i]) == RELAY_ACTIVE_LEVEL ? '1' : '0');
  Serial.println();
}

static void pollRelays() {
  static bool stable[RELAY_COUNT];
  static bool raw[RELAY_COUNT];
  static uint32_t since[RELAY_COUNT];
  for (uint8_t i = 0; i < RELAY_COUNT; i++) {
    bool v = digitalRead(relay_pins[i]) == RELAY_ACTIVE_LEVEL;
    if (v != raw[i]) { raw[i] = v; since[i] = millis(); }
    if (raw[i] != stable[i] && millis() - since[i] >= DEBOUNCE_MS) {
      stable[i] = raw[i];
      Serial.printf("RELAY %u %s %lu\n", i + 1, stable[i] ? "on" : "off", (unsigned long)since[i]);
    }
  }
}

// Lit n nombres décimaux (newlib-nano n'a pas sscanf("%f")) ; faux s'il en manque ou s'il reste du texte.
static bool parseNums(const char* p, float* v, int n) {
  for (int i = 0; i < n; i++) {
    char* end;
    v[i] = strtof(p, &end);
    if (end == p) return false;
    p = end;
  }
  while (*p == ' ') p++;
  return *p == 0;
}

static void handleLine(char* line) {
  float v[8];
  int p, kb, n;
  if (!strncmp(line, "lora ", 5) && parseNums(line + 5, v, 4)) {
    freq = v[0]; bw = v[1]; sf = v[2]; cr = v[3];
    if (radioConfigure()) Serial.println("OK");
  } else if (sscanf(line, "power %d", &p) == 1 && p >= -9 && p <= 22) {
    power_dbm = p;
    radio.setOutputPower(p);
    Serial.println("OK");
  } else if (sscanf(line, "ota fsk %d %d", &kb, &n) == 2 && n > 0 && n <= 65535) {
    const FskProfile* pr = nullptr;
    for (const FskProfile& x : FSK_PROFILES) if (x.kbps == kb) pr = &x;
    if (pr) sendOta(pr, n); else Serial.println("ERR debit (12 30 50 100 150 200 300)");
  } else if (sscanf(line, "ota lora %d", &n) == 1 && n > 0 && n <= 65535) {
    sendOta(nullptr, n);
  } else if (!strncmp(line, "tx ", 3)) {
    sendAprs(line + 3);
  } else if (!strncmp(line, "wx ", 3) && parseNums(line + 3, v, 8) && v[1] >= 0 && v[1] <= 100 && v[2] >= 0 &&
             v[2] < 360 && v[0] >= -40 && v[0] <= 80 && v[3] >= 0 && v[4] >= 0 && v[5] >= 0 && v[6] >= 0 && v[7] >= 0) {
    sendWh65b(v[0], v[1], v[2], v[3], v[4], v[5], v[6], v[7]);
  } else if (!strcmp(line, "relays")) {
    printRelays();
  } else {
    Serial.println("ERR commande inconnue");
  }
}

void setup() {
  Serial.begin(115200);
  for (uint8_t i = 0; i < RELAY_COUNT; i++) pinMode(relay_pins[i], INPUT_PULLDOWN);
  SPI1.setSCK(P_LORA_SCLK);
  SPI1.setTX(P_LORA_MOSI);
  SPI1.setRX(P_LORA_MISO);
  SPI1.begin(false);
  radioConfigure();
  Serial.println("READY");
}

void loop() {
  static char line[300];
  static size_t n = 0;
  while (Serial.available()) {
    char c = Serial.read();
    if (c == '\n' || c == '\r') {
      if (n) { line[n] = 0; handleLine(line); n = 0; }
    } else if (n < sizeof(line) - 1) {
      line[n++] = c;
    }
  }
  if (rx_flag) handleRx();
  pollRelays();
}
