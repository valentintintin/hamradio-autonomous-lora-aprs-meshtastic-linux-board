#include "aprs/SstvTransmitter.h"
#include "aprs/AprsDispatcher.h"
#include "core/Log.h"
#include "target.h"

extern AprsDispatcher aprs_dispatcher;

#define TAG "SSTV"

struct SstvModeInfo {
  const char* name;
  uint16_t width;
  uint16_t height;
};

#define SSTV_MODE_NAME_ENTRY(idx, name, mode, w, h) { name, idx },
const EnumNameEntry SSTV_MODE_NAMES[SSTV_MODE_COUNT] = {
  SSTV_MODE_LIST(SSTV_MODE_NAME_ENTRY)
};
#undef SSTV_MODE_NAME_ENTRY

#define SSTV_MODE_INFO_ENTRY(idx, name, mode, w, h) { name, w, h },
static const SstvModeInfo SSTV_MODES[SSTV_MODE_COUNT] = {
  SSTV_MODE_LIST(SSTV_MODE_INFO_ENTRY)
};
#undef SSTV_MODE_INFO_ENTRY

static uint8_t currentModeIndex() {
  uint8_t idx = settings.cw_sstv.sstv_mode;
  return idx < SSTV_MODE_COUNT ? idx : 0;
}

static const SstvModeInfo& currentModeInfo() {
  return SSTV_MODES[currentModeIndex()];
}

uint32_t SstvTransmitter::expectedImageBytes() const {
  const SstvModeInfo& info = currentModeInfo();
  return (uint32_t)info.width * (uint32_t)info.height * 3;
}

bool SstvTransmitter::beginImageUpload(uint32_t announced_bytes, Print* out) {
  if (_transmitting) {
    if (out) {
      out->println("Émission SSTV en cours");
    }
    return false;
  }
  uint32_t expected = expectedImageBytes();
  if (announced_bytes != expected) {
    if (out) {
      out->printf("Taille attendue %s: %lu octets (reçu: %lu)\n",
        currentModeInfo().name, (unsigned long)expected, (unsigned long)announced_bytes);
    }
    return false;
  }

  cancelUpload();

  _upload_file = LittleFS.open(SSTV_IMAGE_PATH, "w");
  if (!_upload_file) {
    if (out) {
      out->println("Erreur ouverture image sur LittleFS");
    }
    return false;
  }

  _upload_expected_bytes = expected;
  _upload_written_bytes = 0;
  _upload_open = true;
  _upload_complete = false;
  return true;
}

bool SstvTransmitter::writeImageChunk(const uint8_t* data, size_t len) {
  if (!_upload_open || _upload_complete) {
    return false;
  }

  uint32_t remaining = _upload_expected_bytes - _upload_written_bytes;
  size_t toWrite = (len > remaining) ? remaining : len;

  if (toWrite > 0) {
    size_t written = _upload_file.write(data, toWrite);
    _upload_written_bytes += written;
    if (written != toWrite) {
      LOG_E(TAG, "Écriture LittleFS incomplète (%u/%u)", (unsigned)written, (unsigned)toWrite);
      return false;
    }
  }

  if (_upload_written_bytes >= _upload_expected_bytes) {
    _upload_file.close();
    _upload_open = false;
    _upload_complete = true;
  }
  return true;
}

bool SstvTransmitter::cancelUpload() {
  // L'image est relue par transmit() : ne pas la supprimer pendant l'émission.
  if (_transmitting) {
    return false;
  }
  if (_upload_open) {
    _upload_file.close();
    _upload_open = false;
  }
  _upload_complete = false;
  _upload_written_bytes = 0;
  _transmit_requested = false;
  LittleFS.remove(SSTV_IMAGE_PATH);
  return true;
}

bool SstvTransmitter::requestTransmit(Print* out) {
  if (_transmitting) {
    if (out) {
      out->println("Émission SSTV en cours");
    }
    return false;
  }
  if (!_upload_complete) {
    if (out) {
      out->println("Aucune image en attente");
    }
    return false;
  }
  _transmit_requested = true;
  if (out) {
    out->println("Transmission CW+SSTV programmée");
  }
  return true;
}

bool SstvTransmitter::consumeTransmitRequest() {
  if (!_transmit_requested) {
    return false;
  }
  _transmit_requested = false;
  return true;
}

void SstvTransmitter::transmit() {
  _transmitting = true;
  const SstvModeInfo& info = currentModeInfo();
  LOG_I(TAG, "Début transmission (mode=%s, %dx%d)", info.name, info.width, info.height);

  aprs_dispatcher.pause();

  File img = LittleFS.open(SSTV_IMAGE_PATH, "r");
  if (img) {
    radio_433_hw.transmitCwSstv(settings.aprs.callsign, settings.cw_sstv.cw_repeats,
      settings.cw_sstv.cw_wpm, settings.cw_sstv.freq_mhz, settings.cw_sstv.power_dbm,
      currentModeIndex(), info.name, info.width, info.height, img);
    img.close();
  } else {
    LOG_E(TAG, "Impossible de relire l'image uploadée");
  }

  aprs_dispatcher.resume();

  LittleFS.remove(SSTV_IMAGE_PATH);
  _upload_complete = false;
  _upload_written_bytes = 0;

  _transmitting = false;
  LOG_I(TAG, "Transmission terminée");
}
