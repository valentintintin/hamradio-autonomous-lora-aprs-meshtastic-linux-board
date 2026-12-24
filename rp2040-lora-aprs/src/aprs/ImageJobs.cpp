#include "aprs/Radio433Jobs.h"
#include "target.h"
#include "core/Log.h"
#include "config/Settings.h"
#include "aprs/AprsDispatcher.h"
#include "aprs/ImageFsk.h"
#include "core/RadioActivityNotify.h"
#include "tasks/task_heartbeat.h"
#include <LittleFS.h>
#include <crc32.h>
#include <string.h>

extern AprsDispatcher aprs_dispatcher;
extern Settings settings;

#define TAG "IMAGE"
#define IMG_PATH "/img.webp"
#define IMG_TMP_PATH "/img.tmp"

// Travail demandé par une commande, exécuté par la tâche aprs (imageUpdate). Accès par __atomic_* : écrit en dernier
// par le demandeur, après job_start_ms. Remis à JOB_NONE à la fin.
enum ImageJob : uint8_t { JOB_NONE, JOB_SEND, JOB_RX_FSK, JOB_RX_LORA };
static uint8_t job = JOB_NONE;
static uint32_t job_start_ms = 0;  // pas avant cette date

static uint8_t currentJob() { return __atomic_load_n(&job, __ATOMIC_ACQUIRE); }
static bool isReceiveJob(uint8_t j) { return j == JOB_RX_FSK || j == JOB_RX_LORA; }

// Appelée après takeBusy() : un seul demandeur à la fois.
static void requestJob(ImageJob j, uint32_t delayMs) {
  job_start_ms = millis() + delayMs;
  __atomic_store_n(&job, j, __ATOMIC_RELEASE);
  xTaskNotifyGive(g_aprs_task_handle);
}

// Écrits seulement par la tâche aprs pendant une réception ; lus par otaPrintStat sans verrou
// (champs de 16 bits : au pire un affichage décalé d'une trame).
static FskRxTally rx_tally;
static bool rx_lora = false;
// shortcut: un paquet plus long que ce silence (LoRa SF12 BW < 62,5 kHz) termine la session ; à calculer si besoin.
#define OTA_RX_IDLE_MS 30000
// Une seule opération image à la fois (émission, réception, put).
static volatile bool busy = false;
static bool takeBusy() { return !__atomic_exchange_n(&busy, true, __ATOMIC_ACQ_REL); }
static void freeBusy() { __atomic_store_n(&busy, false, __ATOMIC_RELEASE); }

// Émet l'image : le paquet 0 part deux fois (le premier d'une émission se perd, le temps que la fréquence se stabilise).
// Le paquet suivant est préparé pendant l'émission du courant (double tampon).
// Lit le morceau suivant du fichier et construit le paquet `seq`.
static bool fillPacket(File& f, uint8_t* buf, uint16_t seq, uint16_t total, size_t& left) {
  uint8_t chunk[IMG_PKT_DATA];
  const size_t n = left < IMG_PKT_DATA ? left : IMG_PKT_DATA;
  if (f.read(chunk, n) != n) return false;
  left -= n;
  imageFskBuildPacket(buf, seq, total, chunk, n);
  return true;
}

static bool imageEmit(File& f, const ImageFskProfile& p) {
  const uint32_t size = (uint32_t)f.size();
  static uint8_t pkt[2][IMG_PKT_LEN];  // tâche aprs seulement
  const uint16_t total = imageFskPacketCount(size);

  size_t left = size;

  bool ok = radio_433_hw.imageFskBegin(p.kbps, p.devKhz, p.rxBwKhz, settings.image.freq_mhz, settings.image.power_dbm, IMG_PREAMBLE_BITS) && fillPacket(f, pkt[0], 0, total, left);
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
      next = fillPacket(f, pkt[(k + 1) & 1], k, total, left);
    }
    if (!radio_433_hw.imageFskWait(waitMs)) {
      ok = false;
      break;
    }
    sent++;
    ok = next;
    heartbeat(HB_APRS);
  }

  radio_433_hw.imageFskEnd();
  radio_433_hw.switchToLora();
  aprs_dispatcher.restartRadio();
  LOG_I(TAG, "Image %lu o, %u/%u paquets à %u kbit/s en %lu ms : %s", (unsigned long)size, sent, (unsigned)(total + 1), p.kbps,
        (unsigned long)(millis() - t0), ok ? "OK" : "ÉCHEC");
  return ok;
}

// Écoute OTA (réglages ota.*) : compte les trames jusqu'à les avoir toutes, ou jusqu'au silence.
static void otaReceiveSession(bool lora) {
  static uint8_t pkt[IMG_PKT_LEN];  // tâche aprs seulement
  const OtaSettings& o = settings.ota;
  const ImageFskProfile* p = imageFskProfile(o.fsk_kbps);
  fskRxTallyReset(rx_tally);
  rx_lora = lora;
  if (!lora && !p) {
    LOG_W(TAG, "ota.fsk.speed %u inconnu", o.fsk_kbps);
    return;
  }
  bool ok = lora ? radio_433_hw.otaLoraBegin(o.freq_mhz, o.lora_bw_khz, o.lora_sf, o.lora_cr)
                 : radio_433_hw.imageFskBegin(p->kbps, p->devKhz, p->rxBwKhz, o.freq_mhz, settings.image.power_dbm, IMG_PREAMBLE_BITS);
  const uint32_t t0 = millis();
  uint32_t last = t0, wait = OTA_RX_FIRST_WAIT_MS;
  while (ok && millis() - last < wait && !(rx_tally.total && rx_tally.unique == rx_tally.total)) {
    heartbeat(HB_APRS);
    float rssi = 0.0f;
    const int n = radio_433_hw.otaReceive(1000, pkt, sizeof(pkt), &rssi);
    if (n == 0) continue;
    fskRxTallyAdd(rx_tally, pkt, n > 0 ? (size_t)n : 0, rssi);
    last = millis();
    wait = OTA_RX_IDLE_MS;
  }
  radio_433_hw.imageFskEnd();
  radio_433_hw.switchToLora();
  aprs_dispatcher.restartRadio();
  LOG_I(TAG, "Réception OTA %s : %u/%u trames, %u mauvaises, en %lu ms", lora ? "LoRa" : "FSK", rx_tally.unique,
        rx_tally.total, rx_tally.bad, (unsigned long)(millis() - t0));
}

const char* otaRequestReceive(bool lora, uint32_t delayMs) {
  if (!g_aprs_task_handle) return "Radio 433 désactivée";
  if (!lora && !imageFskProfile(settings.ota.fsk_kbps)) return "ota.fsk.speed inconnu (12 30 50 100 150 200 300)";
  if (!takeBusy()) return "Opération image en cours";
  requestJob(lora ? JOB_RX_LORA : JOB_RX_FSK, delayMs);
  return nullptr;
}

void otaPrintStat(Print& out) {
  const bool receiving = isReceiveJob(currentJob());
  if (rx_tally.total == 0 && rx_tally.bad == 0) {
    out.println(receiving ? "Écoute OTA : rien reçu" : "Aucune trame OTA reçue");
    return;
  }
  out.printf("OTA %s : %u/%u trames, %u mauvaises, RSSI min %d dBm%s\n", rx_lora ? "LoRa" : "FSK", rx_tally.unique,
             rx_tally.total, rx_tally.bad, (int)rx_tally.rssiMin, receiving ? " (en cours)" : "");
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
  if (!g_aprs_task_handle) return "Radio 433 désactivée";
  if (!imageFskProfile(settings.image.speed_kbps)) return "Débit inconnu (12 30 50 100 150 200 300)";
  uint32_t size;
  if (!imageRomSize(size)) return "Pas d'image en ROM";
  if (!takeBusy()) return "Émission en cours";
  requestJob(JOB_SEND, delayMs);
  return nullptr;
}

static void sendRom() {
  const ImageFskProfile* p = imageFskProfile(settings.image.speed_kbps);
  File f = LittleFS.open(IMG_PATH, "r");
  if (!p || !f) {
    return;
  }
  imageEmit(f, *p);  // journalise sa réussite ou son échec
  f.close();
}

void imageUpdate() {
  const uint8_t j = currentJob();
  if (j == JOB_NONE || (long)(millis() - job_start_ms) < 0) {
    return;
  }
  if (isReceiveJob(j)) {
    otaReceiveSession(j == JOB_RX_LORA);
  } else {
    sendRom();
  }
  __atomic_store_n(&job, JOB_NONE, __ATOMIC_RELEASE);
  freeBusy();
}

const char* imageRomRead(Print& out, ImageHeaderFn header) {
  uint32_t size;
  if (!imageRomSize(size)) return "Pas d'image en ROM";
  if (!takeBusy()) return "Opération image en cours";
  File f = LittleFS.open(IMG_PATH, "r");
  static uint8_t buf[256];  // sous « busy »
  uint32_t crc = 0;
  uint32_t left = size;
  while (f && left > 0) {
    heartbeat(HB_CLI);
    const size_t n = f.read(buf, left < sizeof(buf) ? left : sizeof(buf));
    if (n == 0) break;
    crc = crc32_ieee(crc, buf, n);
    left -= n;
  }
  const bool ok = f && left == 0 && f.seek(0);
  if (ok) {
    header(out, size, crc);
    for (left = size; left > 0;) {
      heartbeat(HB_CLI);
      const size_t n = f.read(buf, left < sizeof(buf) ? left : sizeof(buf));
      if (n == 0) break;  // réponse trop courte : le client le voit à la taille annoncée
      out.write(buf, n);
      left -= n;
    }
  }
  if (f) f.close();
  freeBusy();
  return ok ? nullptr : "Lecture de l'image impossible";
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
