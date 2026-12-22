#include "tasks/tasks.h"
#include "target.h"
#include "core/Log.h"
#include "config/Settings.h"
#include "aprs/AprsDispatcher.h"
#include "aprs/ImageFsk.h"
#include "tasks/task_heartbeat.h"
#include <LittleFS.h>
#include <string.h>

extern AprsDispatcher aprs_dispatcher;
extern Settings settings;

#define TAG "IMAGE"
#define IMG_PATH "/img.webp"
#define IMG_TMP_PATH "/img.tmp"

static TaskHandle_t image_task = nullptr;
static volatile uint32_t pending_delay_ms = 0;
// Demande en attente ou en cours : réception OTA plutôt qu'émission d'image. Remis à RX_NONE en fin de session.
enum : uint8_t { RX_NONE, RX_FSK, RX_LORA };
static volatile uint8_t pending_rx = RX_NONE;
// Écrits seulement par la tâche image pendant une réception ; lus par otaPrintStat sans verrou
// (champs de 16 bits : au pire un affichage décalé d'une trame).
static FskRxTally rx_tally;
static bool rx_lora = false;
// shortcut: un paquet plus long que ce silence (LoRa SF12 BW < 62,5 kHz) termine la session ; à calculer si besoin.
#define OTA_RX_IDLE_MS 30000
// Une seule opération image à la fois (émission, put, stream) : les tampons ci-dessous sont partagés.
static volatile bool busy = false;
static bool takeBusy() { return !__atomic_exchange_n(&busy, true, __ATOMIC_ACQ_REL); }
static void freeBusy() { __atomic_store_n(&busy, false, __ATOMIC_RELEASE); }

// Source séquentielle : exactement n octets, ou échec (fin de fichier, trou du flux USB).
struct ImageSource {
  virtual bool read(uint8_t* dst, size_t n) = 0;
};
struct RomSource : ImageSource {
  File& f;
  explicit RomSource(File& file) : f(file) {}
  bool read(uint8_t* dst, size_t n) override { return f.read(dst, n) == n; }
};
struct StreamSource : ImageSource {
  Stream& s;
  explicit StreamSource(Stream& in) : s(in) {}
  bool read(uint8_t* dst, size_t n) override { return s.readBytes(dst, n) == n; }
};

static void beatImage() { heartbeat(HB_IMAGE); }

// Émet l'image : le paquet 0 part deux fois (le premier d'une émission se perd, le temps que la fréquence se stabilise).
// Le paquet suivant est préparé pendant l'émission du courant (double tampon).
// Lit le morceau suivant de la source et construit le paquet `seq`.
static bool fillPacket(ImageSource& src, uint8_t* buf, uint16_t seq, uint16_t total, size_t& left) {
  uint8_t chunk[IMG_PKT_DATA];
  const size_t n = left < IMG_PKT_DATA ? left : IMG_PKT_DATA;
  if (!src.read(chunk, n)) return false;
  left -= n;
  imageFskBuildPacket(buf, seq, total, chunk, n);
  return true;
}

static bool imageEmit(ImageSource& src, uint32_t size, const ImageFskProfile& p, void (*beat)()) {
  static uint8_t pkt[2][IMG_PKT_LEN];
  const uint16_t total = imageFskPacketCount(size);

  if (!aprs_dispatcher.pause(pdMS_TO_TICKS(2000))) {
    LOG_W(TAG, "Radio 433 occupée, émission abandonnée");
    return false;
  }

  size_t left = size;

  bool ok = radio_433_hw.imageFskBegin(p.kbps, p.devKhz, p.rxBwKhz, settings.image.freq_mhz, settings.image.power_dbm, IMG_PREAMBLE_BITS) && fillPacket(src, pkt[0], 0, total, left);
  const uint32_t waitMs = IMG_PKT_LEN * 8 / p.kbps + 1000;
  const uint32_t t0 = millis();
  uint16_t sent = 0;
  // Étape k : paquet seq 0 (k = 0 et 1), puis seq k-1. Pendant l'étape k on prépare le paquet de l'étape k+1 (seq k).
  for (uint16_t k = 0; ok && k <= total; k++) {
    ok = radio_433_hw.imageFskStart(pkt[k & 1], IMG_PKT_LEN);
    if (!ok) break;
    bool next = true;
    if (k == 0) {
      memcpy(pkt[1], pkt[0], IMG_PKT_LEN);
    } else if (k < total) {
      next = fillPacket(src, pkt[(k + 1) & 1], k, total, left);
    }
    if (!radio_433_hw.imageFskWait(waitMs)) {
      ok = false;
      break;
    }
    sent++;
    ok = next;
    beat();
  }

  radio_433_hw.imageFskEnd();
  radio_433_hw.switchToLora();
  aprs_dispatcher.resume();
  LOG_I(TAG, "Image %lu o, %u/%u paquets à %u kbit/s en %lu ms : %s", (unsigned long)size, sent, (unsigned)(total + 1), p.kbps,
        (unsigned long)(millis() - t0), ok ? "OK" : "ÉCHEC");
  return ok;
}

// Écoute OTA (réglages ota.*) : compte les trames jusqu'à les avoir toutes, ou jusqu'au silence.
static void otaReceiveSession(bool lora) {
  static uint8_t pkt[IMG_PKT_LEN];  // tâche image seulement
  const OtaSettings& o = settings.ota;
  const ImageFskProfile* p = imageFskProfile(o.fsk_kbps);
  fskRxTallyReset(rx_tally);
  rx_lora = lora;
  if (!lora && !p) {
    LOG_W(TAG, "ota.fsk.speed %u inconnu", o.fsk_kbps);
    return;
  }
  if (!aprs_dispatcher.pause(pdMS_TO_TICKS(2000))) {
    LOG_W(TAG, "Radio 433 occupée, réception abandonnée");
    return;
  }
  bool ok = lora ? radio_433_hw.otaLoraBegin(o.freq_mhz, o.lora_bw_khz, o.lora_sf, o.lora_cr)
                 : radio_433_hw.imageFskBegin(p->kbps, p->devKhz, p->rxBwKhz, o.freq_mhz, settings.image.power_dbm, IMG_PREAMBLE_BITS);
  const uint32_t t0 = millis();
  uint32_t last = t0, wait = OTA_RX_FIRST_WAIT_MS;
  while (ok && millis() - last < wait && !(rx_tally.total && rx_tally.unique == rx_tally.total)) {
    heartbeat(HB_IMAGE);
    float rssi = 0.0f;
    const int n = radio_433_hw.otaReceive(1000, pkt, sizeof(pkt), &rssi);
    if (n == 0) continue;
    fskRxTallyAdd(rx_tally, pkt, n > 0 ? (size_t)n : 0, rssi);
    last = millis();
    wait = OTA_RX_IDLE_MS;
  }
  radio_433_hw.imageFskEnd();
  radio_433_hw.switchToLora();
  aprs_dispatcher.resume();
  LOG_I(TAG, "Réception OTA %s : %u/%u trames, %u mauvaises, en %lu ms", lora ? "LoRa" : "FSK", rx_tally.unique,
        rx_tally.total, rx_tally.bad, (unsigned long)(millis() - t0));
}

const char* otaRequestReceive(bool lora, uint32_t delayMs) {
  if (!image_task) return "Radio 433 désactivée";
  if (!lora && !imageFskProfile(settings.ota.fsk_kbps)) return "ota.fsk.speed inconnu (12 30 50 100 150 200 300)";
  if (!takeBusy()) return "Opération image en cours";
  pending_delay_ms = delayMs;
  pending_rx = lora ? RX_LORA : RX_FSK;
  xTaskNotifyGive(image_task);
  return nullptr;
}

void otaPrintStat(Print& out) {
  if (rx_tally.total == 0 && rx_tally.bad == 0) {
    out.println(pending_rx != RX_NONE ? "Écoute OTA : rien reçu" : "Aucune trame OTA reçue");
    return;
  }
  out.printf("OTA %s : %u/%u trames, %u mauvaises, RSSI min %d dBm%s\n", rx_lora ? "LoRa" : "FSK", rx_tally.unique,
             rx_tally.total, rx_tally.bad, (int)rx_tally.rssiMin, pending_rx != RX_NONE ? " (en cours)" : "");
}

bool imageRomSize(uint32_t& size) {
  if (!LittleFS.exists(IMG_PATH)) return false;
  File f = LittleFS.open(IMG_PATH, "r");
  if (!f) return false;
  size = (uint32_t)f.size();
  f.close();
  return imageFskPacketCount(size) != 0;
}

bool imageRomRemove() {
  if (!takeBusy()) return false;
  bool ok = LittleFS.remove(IMG_PATH);
  freeBusy();
  return ok;
}

const char* imageRequestSend(uint32_t delayMs) {
  if (!image_task) return "Radio 433 désactivée";
  if (!imageFskProfile(settings.image.speed_kbps)) return "Débit inconnu (12 30 50 100 150 200 300)";
  uint32_t size;
  if (!imageRomSize(size)) return "Pas d'image en ROM";
  if (!takeBusy()) return "Émission en cours";
  pending_delay_ms = delayMs;
  xTaskNotifyGive(image_task);
  return nullptr;
}

void taskImage(void* params) {
  (void)params;
  image_task = xTaskGetCurrentTaskHandle();
  LOG_D(TAG, "Task démarrée");

  for (;;) {
    heartbeat(HB_IMAGE);
    if (!ulTaskNotifyTake(pdTRUE, pdMS_TO_TICKS(5000))) continue;

    sleepWithHeartbeat(HB_IMAGE, pending_delay_ms);  // laisse partir l'ack de la commande
    if (pending_rx != RX_NONE) {
      otaReceiveSession(pending_rx == RX_LORA);
      pending_rx = RX_NONE;
      freeBusy();
      continue;
    }
    const ImageFskProfile* p = imageFskProfile(settings.image.speed_kbps);
    for (uint8_t r = 0; p && r <= settings.image.repeat; r++) {
      File f = LittleFS.open(IMG_PATH, "r");
      if (!f) break;
      RomSource src(f);
      bool ok = imageEmit(src, (uint32_t)f.size(), *p, beatImage);
      f.close();
      if (!ok) break;
    }
    freeBusy();
  }
}

// Taille annoncée par le PC, puis les octets bruts. Écrit dans /img.tmp puis renomme : une coupure en route
// laisse l'ancienne image intacte (rename remplace atomiquement dans LittleFS).
bool imagePut(const char* args, Stream& in, Print& out, void (*beat)()) {
  const uint32_t size = strtoul(args, nullptr, 10);
  if (imageFskPacketCount(size) == 0) {
    out.printf("Taille invalide (1 à %lu octets)\n", (unsigned long)IMG_MAX_BYTES);
    return false;
  }
  FSInfo info;
  if (LittleFS.info(info) && info.totalBytes - info.usedBytes < size + 16384UL) {
    out.println("Pas assez de place : img rm d'abord");
    return false;
  }
  if (!takeBusy()) {
    out.println("Opération image en cours");
    return false;
  }
  File f = LittleFS.open(IMG_TMP_PATH, "w");
  bool ok = (bool)f;
  if (!ok) out.println("Écriture impossible");
  else out.println("READY");
  in.setTimeout(5000);
  uint8_t buf[256];
  uint32_t got = 0;
  while (ok && got < size) {
    size_t want = size - got < sizeof(buf) ? size - got : sizeof(buf);
    size_t n = in.readBytes(buf, want);
    ok = n == want && f.write(buf, n) == n;
    got += n;
    beat();
  }
  if (f) f.close();
  ok = ok && LittleFS.rename(IMG_TMP_PATH, IMG_PATH);
  if (!ok) LittleFS.remove(IMG_TMP_PATH);
  freeBusy();
  out.printf(ok ? "Image en ROM : %lu octets, %u paquets\n" : "Échec après %lu octets\n", (unsigned long)(ok ? size : got), (unsigned)imageFskPacketCount(size));
  return ok;
}

// Émission au fil de l'eau, rien n'est stocké : la taille est annoncée pour le champ `total`.
bool imageStream(const char* args, Stream& in, Print& out, void (*beat)()) {
  const uint32_t size = strtoul(args, nullptr, 10);
  const ImageFskProfile* p = imageFskProfile(settings.image.speed_kbps);
  if (!p) {
    out.println("Débit inconnu (12 30 50 100 150 200 300)");
    return false;
  }
  if (imageFskPacketCount(size) == 0) {
    out.printf("Taille invalide (1 à %lu octets)\n", (unsigned long)IMG_MAX_BYTES);
    return false;
  }
  if (!image_task) {
    out.println("Radio 433 désactivée");
    return false;
  }
  if (!takeBusy()) {
    out.println("Opération image en cours");
    return false;
  }
  in.setTimeout(3000);
  out.println("READY");
  StreamSource src(in);
  bool ok = imageEmit(src, size, *p, beat);
  freeBusy();
  out.println(ok ? "Image émise" : "Échec de l'émission");
  return ok;
}
