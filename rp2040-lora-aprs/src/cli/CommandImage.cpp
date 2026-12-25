#include "cli/CommandHandler.h"
#include "core/Reboot.h"
#include "radio/ImageFsk.h"
#include "radio/Radio433Jobs.h"
#include "config/Settings.h"
#include <cstring>

extern Settings settings;

// Réception OTA par la radio 433, réglages ota.* (set) : comptage des trames, avant l'écriture du firmware en flash.
void CommandHandler::cmdOta(const char* args, Print& out, bool isLocal) {
  if (strcmp(args, "stat") == 0) {
    otaPrintStat(out);
    return;
  }
  if (strcmp(args, "fsk") != 0 && strcmp(args, "lora") != 0) {
    out.println(isLocal ? "ota <taille> | info | fsk | lora | stat" : "ota fsk | lora | stat");
    return;
  }
  // Même délai que `img send` : l'ack radio part avant que la radio 433 change de mode.
  const uint32_t delayMs = isLocal ? REBOOT_DELAY_LOCAL_MS : REBOOT_DELAY_RADIO_MS;
  const char* err = otaRequestReceive(args[0] == 'l', delayMs);
  if (err) {
    out.println(err);
  } else {
    out.printf("Écoute OTA dans %lu s, %.3f MHz, %lu s pour la 1re trame\n", (unsigned long)(delayMs / 1000),
               settings.ota.freq_mhz, (unsigned long)(OTA_RX_FIRST_WAIT_MS / 1000));
  }
}

// Le CRC repère une ligne de log tombée au milieu des octets (USB).
static void printImageHeader(Print& out, uint32_t size, uint32_t crc) {
  out.printf("IMG %lu %08lx\n", (unsigned long)size, (unsigned long)crc);
}

// Image FSK. Émission possible à distance seulement depuis la ROM ; put (flux binaire) reste sur l'USB (task_cli).
void CommandHandler::cmdImg(const char* args, Print& out, bool isLocal) {
  uint32_t size = 0;
  if (strcmp(args, "info") == 0) {
    if (!imageRomSize(size)) {
      out.println("Pas d'image en ROM");
      return;
    }
    out.printf("ROM %lu o, %u paquets, %u kbit/s : ~%lu s\n", (unsigned long)size, (unsigned)imageFskPacketCount(size),
               settings.image.speed_kbps, (unsigned long)(imageFskDurationMs(size, settings.image.speed_kbps) / 1000));
    return;
  }
  if (strcmp(args, "send") == 0) {
    // Par radio, l'ack n'est mis en file qu'au retour de la commande : même délai que le reboot avant de prendre la radio.
    const uint32_t delayMs = isLocal ? REBOOT_DELAY_LOCAL_MS : REBOOT_DELAY_RADIO_MS;
    const char* err = imageRequestSend(delayMs);
    if (err) {
      out.println(err);
    } else if (isLocal) {
      out.println("Émission image lancée");
    } else {
      out.printf("Émission image dans %lu s\n", (unsigned long)(delayMs / 1000));
    }
    return;
  }
  if (strcmp(args, "get") == 0) {
    const char* err = isLocal ? imageRomRead(out, printImageHeader) : "img get : USB ou réseau seulement";
    if (err) {
      out.println(err);
    }
    return;
  }
  if (strcmp(args, "rm") == 0) {
    if (!isLocal) {
      out.println("img rm refusée hors USB");
    } else {
      out.println(imageRomRemove() ? "Image supprimée" : "Rien à supprimer ou émission en cours");
    }
    return;
  }
  out.println(isLocal ? "img info | send | get | rm | put <taille>" : "img info | send");
}
