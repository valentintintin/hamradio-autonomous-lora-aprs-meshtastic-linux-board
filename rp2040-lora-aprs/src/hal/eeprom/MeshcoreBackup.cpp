#include "hal/eeprom/MeshcoreBackup.h"
#include "core/Log.h"
#include <helpers/RegionMap.h>
#include <string.h>

static const char* const kPaths[MC_BLOCK_COUNT] = {"/identity/_main.id", "/prefs.json", "/regions2"};

// Format de /regions2 (RegionMap::save) : 10 octets d'en-tête puis des entrées de 36 octets utiles
// (id, parent, nom, flags) suivies de 128 octets de remplissage à zéro, que la copie ne garde pas.
static_assert(sizeof(RegionEntry) == 36, "format /regions2 : id 2 + parent 2 + nom 31 + flags 1");
static_assert(MAX_REGION_ENTRIES == 32, "MC_BACKUP_REGIONS_MAX dimensionné pour 32 entrées");
static const size_t kRegionHdr = 10;
static const size_t kRegionRec = sizeof(RegionEntry);
static const size_t kRegionPad = 128;

uint32_t mcBackupCrc32(const uint8_t* data, size_t len) {
  uint32_t crc = 0xFFFFFFFF;
  for (size_t i = 0; i < len; i++) {
    crc ^= data[i];
    for (int k = 0; k < 8; k++) {
      crc = (crc >> 1) ^ (0xEDB88320 & (0 - (crc & 1)));
    }
  }
  return ~crc;
}

bool MeshcoreBackup::readHeader(McBackupHeader& h) {
  if (!_eeprom->read(MESHCORE_BACKUP_ADDR, (uint8_t*)&h, sizeof(h))) {
    return false;
  }
  if (h.magic != MC_BACKUP_MAGIC || h.version != MC_BACKUP_VERSION) {
    memset(&h, 0, sizeof(h));
    h.magic = MC_BACKUP_MAGIC;
    h.version = MC_BACKUP_VERSION;
  }
  return true;
}

bool MeshcoreBackup::writeHeader(const McBackupHeader& h) {
  return _eeprom->write(MESHCORE_BACKUP_ADDR, (const uint8_t*)&h, sizeof(h));
}

int MeshcoreBackup::readFileBlock(fs::FS& fs, McBackupBlock b) {
  if (!fs.exists(kPaths[b])) {
    return -1;
  }
  File f = fs.open(kPaths[b], "r");
  if (!f) {
    return -1;
  }
  const size_t size = f.size();
  int len = -1;
  if (b != MC_BLOCK_REGIONS) {
    if (size > 0 && size <= kMcBackupBlockMax[b] && f.read(_buf, size) == size) {
      len = (int)size;
    }
  } else if (size >= kRegionHdr && (size - kRegionHdr) % (kRegionRec + kRegionPad) == 0 &&
             (size - kRegionHdr) / (kRegionRec + kRegionPad) <= MAX_REGION_ENTRIES &&
             f.read(_buf, kRegionHdr) == kRegionHdr) {
    uint8_t pad[kRegionPad];
    size_t out = kRegionHdr;
    bool ok = true;
    for (size_t n = (size - kRegionHdr) / (kRegionRec + kRegionPad); n > 0 && ok; n--) {
      ok = f.read(_buf + out, kRegionRec) == kRegionRec && f.read(pad, kRegionPad) == kRegionPad;
      out += kRegionRec;
    }
    len = ok ? (int)out : -1;
  }
  f.close();
  return len;
}

bool MeshcoreBackup::writeFileBlock(fs::FS& fs, McBackupBlock b, size_t len) {
  if (b == MC_BLOCK_IDENTITY) {
    fs.mkdir("/identity");
  }
  File f = fs.open(kPaths[b], "w");
  if (!f) {
    return false;
  }
  bool ok;
  if (b != MC_BLOCK_REGIONS) {
    ok = f.write(_buf, len) == len;
  } else {
    uint8_t pad[kRegionPad] = {};
    ok = len >= kRegionHdr && (len - kRegionHdr) % kRegionRec == 0 && f.write(_buf, kRegionHdr) == kRegionHdr;
    for (size_t o = kRegionHdr; ok && o < len; o += kRegionRec) {
      ok = f.write(_buf + o, kRegionRec) == kRegionRec && f.write(pad, kRegionPad) == kRegionPad;
    }
  }
  f.close();
  if (!ok) {
    fs.remove(kPaths[b]);  // pas de fichier tronqué que MeshCore chargerait de travers
  }
  return ok;
}

int MeshcoreBackup::sync(fs::FS& fs) {
  McBackupHeader h;
  if (!_eeprom->isInitialized() || !readHeader(h)) {
    return -1;
  }
  int written = 0;
  bool header_dirty = false;
  for (int i = 0; i < MC_BLOCK_COUNT; i++) {
    const McBackupBlock b = (McBackupBlock)i;
    const int len = readFileBlock(fs, b);
    if (len <= 0) {
      continue;  // fichier absent ou illisible : on garde la copie existante
    }
    const uint32_t crc = mcBackupCrc32(_buf, len);
    if (h.block[i].len == len && h.block[i].crc == crc) {
      continue;
    }
    // Données d'abord, en-tête ensuite : une coupure entre les deux laisse un CRC invalide, donc une copie ignorée.
    if (!_eeprom->write(MESHCORE_BACKUP_ADDR + kMcBackupBlockOffset[i], _buf, len)) {
      LOG_W("MESH", "Copie EEPROM de %s : écriture en échec", kPaths[i]);
      continue;
    }
    h.block[i].len = len;
    h.block[i].crc = crc;
    header_dirty = true;
    written++;
  }
  if (header_dirty && !writeHeader(h)) {
    LOG_W("MESH", "Copie EEPROM MeshCore : écriture de l'en-tête en échec");
    return -1;
  }
  if (written) {
    LOG_I("MESH", "Copie EEPROM MeshCore mise à jour (%d bloc(s))", written);
  }
  return written;
}

int MeshcoreBackup::restoreMissing(fs::FS& fs) {
  McBackupHeader h;
  if (!_eeprom->isInitialized() || !readHeader(h)) {
    return -1;
  }
  int restored = 0;
  for (int i = 0; i < MC_BLOCK_COUNT; i++) {
    const McBackupBlock b = (McBackupBlock)i;
    const size_t len = h.block[i].len;
    if (fs.exists(kPaths[i]) || len == 0 || len > kMcBackupBlockMax[i]) {
      continue;
    }
    if (!_eeprom->read(MESHCORE_BACKUP_ADDR + kMcBackupBlockOffset[i], _buf, len) ||
        mcBackupCrc32(_buf, len) != h.block[i].crc) {
      LOG_W("MESH", "Copie EEPROM de %s invalide (CRC), ignorée", kPaths[i]);
      continue;
    }
    if (writeFileBlock(fs, b, len)) {
      LOG_W("MESH", "%s absent de LittleFS : restauré depuis l'EEPROM", kPaths[i]);
      restored++;
    }
  }
  return restored;
}

bool MeshcoreBackup::invalidate() {
  McBackupHeader h;
  memset(&h, 0, sizeof(h));  // magic 0 : copie vide
  return _eeprom->isInitialized() && writeHeader(h);
}
