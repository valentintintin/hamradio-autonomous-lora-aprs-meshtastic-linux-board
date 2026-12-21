#include "aprs/ImageFsk.h"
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
