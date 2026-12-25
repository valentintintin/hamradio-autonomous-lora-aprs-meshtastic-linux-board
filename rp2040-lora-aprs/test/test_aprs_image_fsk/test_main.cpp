// ImageFsk : table des débits, découpage en paquets de 255 octets, durée estimée.
#include <unity.h>
#include <string.h>
#include "radio/ImageFsk.h"

void setUp() {}
void tearDown() {}

static void test_profiles_known_rates() {
  const uint16_t rates[] = {12, 30, 50, 100, 150, 200, 300};
  for (uint16_t r : rates) {
    const ImageFskProfile* p = imageFskProfile(r);
    TEST_ASSERT_NOT_NULL(p);
    TEST_ASSERT_EQUAL_UINT16(r, p->kbps);
    TEST_ASSERT_TRUE(p->devKhz > 0 && p->devKhz < r);  // déviation plausible pour le débit
  }
}

static void test_profile_unknown_rate_is_null() {
  TEST_ASSERT_NULL(imageFskProfile(0));
  TEST_ASSERT_NULL(imageFskProfile(13));
  TEST_ASSERT_NULL(imageFskProfile(301));
}

static void test_packet_count() {
  TEST_ASSERT_EQUAL_UINT16(0, imageFskPacketCount(0));
  TEST_ASSERT_EQUAL_UINT16(1, imageFskPacketCount(1));
  TEST_ASSERT_EQUAL_UINT16(1, imageFskPacketCount(251));
  TEST_ASSERT_EQUAL_UINT16(2, imageFskPacketCount(252));
  TEST_ASSERT_EQUAL_UINT16(237, imageFskPacketCount(59290));  // l'image de référence : 237 paquets
  TEST_ASSERT_EQUAL_UINT16(0, imageFskPacketCount(IMG_MAX_BYTES + 1));
}

static void test_build_packet_header_and_padding() {
  uint8_t d[10], out[IMG_PKT_LEN];
  for (int i = 0; i < 10; i++) d[i] = 0xA0 + i;
  memset(out, 0xEE, sizeof(out));
  imageFskBuildPacket(out, 0x0102, 0x0304, d, 10);
  TEST_ASSERT_EQUAL_HEX8_ARRAY(((uint8_t[]){0x01, 0x02, 0x03, 0x04}), out, 4);  // big-endian
  TEST_ASSERT_EQUAL_HEX8_ARRAY(d, out + IMG_PKT_HDR, 10);
  for (size_t i = IMG_PKT_HDR + 10; i < IMG_PKT_LEN; i++) TEST_ASSERT_EQUAL_HEX8(0, out[i]);  // complété par des 0
}

static void test_build_packet_full_and_oversize() {
  uint8_t d[400], out[IMG_PKT_LEN + 8];
  for (int i = 0; i < 400; i++) d[i] = (uint8_t)i;
  memset(out, 0xEE, sizeof(out));
  imageFskBuildPacket(out, 1, 2, d, 400);  // plus que 251 : tronqué, jamais d'écriture au-delà du paquet
  TEST_ASSERT_EQUAL_HEX8_ARRAY(d, out + IMG_PKT_HDR, IMG_PKT_DATA);
  TEST_ASSERT_EQUAL_HEX8(0xEE, out[IMG_PKT_LEN]);
}

// Reassemblage comme le récepteur SDR : concaténer les données par seq redonne l'image.
static void test_roundtrip() {
  uint8_t img[700];
  for (int i = 0; i < 700; i++) img[i] = (uint8_t)(i * 7);
  const uint16_t total = imageFskPacketCount(sizeof(img));
  TEST_ASSERT_EQUAL_UINT16(3, total);
  uint8_t back[3 * IMG_PKT_DATA];
  for (uint16_t s = 0; s < total; s++) {
    uint8_t pkt[IMG_PKT_LEN];
    size_t off = s * IMG_PKT_DATA, n = sizeof(img) - off < IMG_PKT_DATA ? sizeof(img) - off : IMG_PKT_DATA;
    imageFskBuildPacket(pkt, s, total, img + off, n);
    TEST_ASSERT_EQUAL_UINT8(s, pkt[1]);
    TEST_ASSERT_EQUAL_UINT8(total, pkt[3]);
    memcpy(back + off, pkt + IMG_PKT_HDR, IMG_PKT_DATA);
  }
  TEST_ASSERT_EQUAL_HEX8_ARRAY(img, back, sizeof(img));
}

static void test_duration() {
  TEST_ASSERT_EQUAL_UINT32(0, imageFskDurationMs(0, 100));
  TEST_ASSERT_EQUAL_UINT32(0, imageFskDurationMs(1000, 0));
  // 237 paquets + le doublon du paquet 0 : 238 x (2040/100 + 4) ms
  TEST_ASSERT_EQUAL_UINT32(238u * 24u, imageFskDurationMs(59290, 100));
  TEST_ASSERT_TRUE(imageFskDurationMs(59290, 12) > imageFskDurationMs(59290, 300));
}

static void pkt(uint8_t* out, uint16_t seq, uint16_t total) {
  const uint8_t data[1] = {0x5A};
  imageFskBuildPacket(out, seq, total, data, 1);
}

// Réception OTA : numéros distincts comptés une fois, pire RSSI retenu.
static void test_tally_counts_unique_and_rssi() {
  static FskRxTally t;
  fskRxTallyReset(t);
  uint8_t p[IMG_PKT_LEN];
  pkt(p, 0, 3);
  TEST_ASSERT_TRUE(fskRxTallyAdd(t, p, IMG_PKT_LEN, -80.0f));
  TEST_ASSERT_TRUE(fskRxTallyAdd(t, p, IMG_PKT_LEN, -70.0f));  // doublon (le paquet 0 part deux fois)
  pkt(p, 2, 3);
  TEST_ASSERT_TRUE(fskRxTallyAdd(t, p, IMG_PKT_LEN, -95.0f));
  TEST_ASSERT_EQUAL_UINT16(3, t.total);
  TEST_ASSERT_EQUAL_UINT16(2, t.unique);
  TEST_ASSERT_EQUAL_UINT16(0, t.bad);
  TEST_ASSERT_EQUAL_FLOAT(-95.0f, t.rssiMin);
  pkt(p, 1, 3);
  TEST_ASSERT_TRUE(fskRxTallyAdd(t, p, IMG_PKT_LEN, -60.0f));
  TEST_ASSERT_EQUAL_UINT16(3, t.unique);
  TEST_ASSERT_EQUAL_FLOAT(-95.0f, t.rssiMin);
}

// Trames rejetées : CRC faux (len 0), longueur, seq hors total, total trop grand, autre flux en cours de session.
static void test_tally_rejects_bad_frames() {
  static FskRxTally t;
  fskRxTallyReset(t);
  uint8_t p[IMG_PKT_LEN];
  pkt(p, 0, 3);
  TEST_ASSERT_FALSE(fskRxTallyAdd(t, p, 0, -80.0f));
  TEST_ASSERT_FALSE(fskRxTallyAdd(t, p, IMG_PKT_LEN - 1, -80.0f));
  pkt(p, 3, 3);
  TEST_ASSERT_FALSE(fskRxTallyAdd(t, p, IMG_PKT_LEN, -80.0f));
  pkt(p, 0, OTA_FSK_MAX_PKTS + 1);
  TEST_ASSERT_FALSE(fskRxTallyAdd(t, p, IMG_PKT_LEN, -80.0f));
  TEST_ASSERT_EQUAL_UINT16(0, t.total);
  TEST_ASSERT_EQUAL_FLOAT(0.0f, t.rssiMin);  // aucune trame valide
  pkt(p, 0, 3);
  TEST_ASSERT_TRUE(fskRxTallyAdd(t, p, IMG_PKT_LEN, -80.0f));
  pkt(p, 1, 4);
  TEST_ASSERT_FALSE(fskRxTallyAdd(t, p, IMG_PKT_LEN, -80.0f));
  TEST_ASSERT_EQUAL_UINT16(5, t.bad);
  TEST_ASSERT_EQUAL_UINT16(1, t.unique);
  // dernier numéro du plus grand flux accepté (slot firmware plein)
  fskRxTallyReset(t);
  pkt(p, OTA_FSK_MAX_PKTS - 1, OTA_FSK_MAX_PKTS);
  TEST_ASSERT_TRUE(fskRxTallyAdd(t, p, IMG_PKT_LEN, -80.0f));
}

int main() {
  UNITY_BEGIN();
  RUN_TEST(test_profiles_known_rates);
  RUN_TEST(test_profile_unknown_rate_is_null);
  RUN_TEST(test_packet_count);
  RUN_TEST(test_build_packet_header_and_padding);
  RUN_TEST(test_build_packet_full_and_oversize);
  RUN_TEST(test_roundtrip);
  RUN_TEST(test_duration);
  RUN_TEST(test_tally_counts_unique_and_rssi);
  RUN_TEST(test_tally_rejects_bad_frames);
  return UNITY_END();
}
