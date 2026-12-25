#include "radio/Radio433Jobs.h"
#include "target.h"
#include "core/Log.h"
#include "config/Settings.h"
#include "radio/aprs/AprsDispatcher.h"
#include "radio/ImageFsk.h"
#include "core/RadioActivityNotify.h"
#include "tasks/task_heartbeat.h"

extern AprsDispatcher aprs_dispatcher;
extern Settings settings;

#define TAG "IMAGE"

// Écrits seulement par la tâche aprs pendant une réception ; lus par otaPrintStat sans verrou
// (champs de 16 bits : au pire un affichage décalé d'une trame).
static FskRxTally rx_tally;
static bool rx_lora = false;
// shortcut: un paquet plus long que ce silence (LoRa SF12 BW < 62,5 kHz) termine la session ; à calculer si besoin.
uint32_t ota_rx_idle_ms = 30000;  // variable et non #define : raccourcie par le test

// Écoute OTA (réglages ota.*) : compte les trames jusqu'à les avoir toutes, ou jusqu'au silence.
void otaReceiveSession(bool lora) {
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
    // Une trame mauvaise ou une erreur radio ne prolonge pas l'écoute : sinon la session pourrait ne jamais finir.
    if (fskRxTallyAdd(rx_tally, pkt, n > 0 ? (size_t)n : 0, rssi)) {
      last = millis();
      wait = ota_rx_idle_ms;
    }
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
