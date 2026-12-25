#include "radio/ImageFsk.h"
#include <string.h>

static const ImageFskProfile PROFILES[] = {
  {12, 3.0f, 19.5f},   {30, 7.5f, 78.2f},   {50, 12.5f, 78.2f},  {100, 25.0f, 156.2f},
  {150, 37.5f, 234.3f}, {200, 50.0f, 312.0f}, {300, 80.0f, 467.0f},
};

const ImageFskProfile* imageFskProfile(uint16_t kbps) {
  for (const ImageFskProfile& p : PROFILES) {
    if (p.kbps == kbps) return &p;
  }
  return nullptr;
}

uint16_t imageFskPacketCount(uint32_t size) {
  if (size == 0 || size > IMG_MAX_BYTES) return 0;
  return (uint16_t)((size + IMG_PKT_DATA - 1) / IMG_PKT_DATA);
}

void imageFskBuildPacket(uint8_t* out, uint16_t seq, uint16_t total, const uint8_t* data, size_t n) {
  out[0] = seq >> 8;
  out[1] = seq & 0xFF;
  out[2] = total >> 8;
  out[3] = total & 0xFF;
  if (n > IMG_PKT_DATA) n = IMG_PKT_DATA;
  memcpy(out + IMG_PKT_HDR, data, n);
  memset(out + IMG_PKT_HDR + n, 0, IMG_PKT_DATA - n);
}

uint32_t imageFskDurationMs(uint32_t size, uint16_t kbps) {
  const uint32_t packets = imageFskPacketCount(size) + 1u;
  if (packets == 1 || kbps == 0) return 0;
  return packets * (IMG_PKT_LEN * 8u / kbps + 4u);
}

void fskRxTallyReset(FskRxTally& t) { memset(&t, 0, sizeof(t)); }

bool fskRxTallyAdd(FskRxTally& t, const uint8_t* pkt, size_t len, float rssi) {
  const uint16_t seq = len == IMG_PKT_LEN ? (uint16_t)((pkt[0] << 8) | pkt[1]) : 0;
  const uint16_t total = len == IMG_PKT_LEN ? (uint16_t)((pkt[2] << 8) | pkt[3]) : 0;
  // Un autre flux (total différent) en cours de session est rejeté : on ne mélange pas deux émissions.
  if (total == 0 || total > OTA_FSK_MAX_PKTS || seq >= total || (t.total && total != t.total)) {
    t.bad++;
    return false;
  }
  t.total = total;
  if (!(t.seen[seq / 8] & (1u << (seq % 8)))) {
    t.seen[seq / 8] |= (uint8_t)(1u << (seq % 8));
    t.unique++;
  }
  if (t.rssiMin == 0.0f || rssi < t.rssiMin) t.rssiMin = rssi;  // 0 : pas encore de trame valide (un RSSI est < 0)
  return true;
}
