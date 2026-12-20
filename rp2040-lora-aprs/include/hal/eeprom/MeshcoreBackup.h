#pragma once

#include "M24M01Hal.h"
#include "config/Settings.h"
#include <FS.h>
#include <stdint.h>

// Copie de secours en EEPROM de ce que MeshCore garde dans LittleFS : si le boot reformate LittleFS, le
// répéteur garderait son identité (clé) et ses réglages au lieu de changer d'ID. Pas /s_contacts.
// Plan mémoire d'ensemble : cf. EventLogHistory.h.
//
// Tailles maximales mesurées (test_mesh_backup) :
//  - identité : 96 octets (clé publique 32 + privée 64), fichier /identity/_main.id
//  - prefs.json : ~1090 octets mesurés avec tous les champs au maximum (chaînes entièrement échappées, bloc
//    "custom" plein de paires d'un caractère) -> bloc de 1152
//  - /regions2 : 32 entrées de 164 octets dont 128 de remplissage à zéro ; on ne garde que 36 octets utiles
//    par entrée + 10 d'en-tête -> 1162
// Total 26 + 96 + 1152 + 1162 = 2436 octets, arrondis à 10 pages de 256 = 2560.
// En-tête (magic, version, longueur + CRC32 par bloc) puis blocs à offsets fixes.

#define MESHCORE_BACKUP_ADDR   1024
#define MESHCORE_BACKUP_BYTES  (10 * 256)

#define MC_BACKUP_MAGIC    0x4D434250  // "MCBP"
#define MC_BACKUP_VERSION  1

enum McBackupBlock : uint8_t { MC_BLOCK_IDENTITY = 0, MC_BLOCK_PREFS, MC_BLOCK_REGIONS, MC_BLOCK_COUNT };

#define MC_BACKUP_IDENTITY_MAX  96
#define MC_BACKUP_PREFS_MAX     1152
#define MC_BACKUP_REGIONS_MAX   1162

struct __attribute__((packed)) McBackupHeader {
  uint32_t magic;
  uint16_t version;
  uint16_t reserved;
  struct __attribute__((packed)) { uint16_t len; uint32_t crc; } block[MC_BLOCK_COUNT];  // len 0 = absent
};

constexpr uint32_t kMcBackupBlockMax[MC_BLOCK_COUNT] = {MC_BACKUP_IDENTITY_MAX, MC_BACKUP_PREFS_MAX, MC_BACKUP_REGIONS_MAX};
constexpr uint32_t kMcBackupBlockOffset[MC_BLOCK_COUNT] = {
  sizeof(McBackupHeader),
  sizeof(McBackupHeader) + MC_BACKUP_IDENTITY_MAX,
  sizeof(McBackupHeader) + MC_BACKUP_IDENTITY_MAX + MC_BACKUP_PREFS_MAX,
};

// Pas de chevauchement avec les réglages (avant) ni l'historique de télémétrie (après, cf. TelemetryHistory.h).
static_assert(sizeof(Settings) <= MESHCORE_BACKUP_ADDR, "les réglages débordent sur la copie MeshCore");
static_assert(kMcBackupBlockOffset[MC_BLOCK_REGIONS] + MC_BACKUP_REGIONS_MAX <= MESHCORE_BACKUP_BYTES,
              "la copie MeshCore déborde de sa zone");
static_assert(MESHCORE_BACKUP_BYTES % 256 == 0, "zone alignée sur les pages de l'EEPROM");

uint32_t mcBackupCrc32(const uint8_t* data, size_t len);

class MeshcoreBackup {
public:
  explicit MeshcoreBackup(M24M01Hal& eeprom) : _eeprom(&eeprom) {}

  // Relit les fichiers MeshCore et réécrit en EEPROM les blocs qui diffèrent (usure : rien d'écrit si identique).
  // Retourne le nombre de blocs écrits, -1 si l'EEPROM est inutilisable.
  int sync(fs::FS& fs);

  // Recrée les fichiers absents de LittleFS dont la copie EEPROM est valide (CRC). LittleFS fait foi s'il a le fichier.
  // Retourne le nombre de fichiers recréés.
  int restoreMissing(fs::FS& fs);

  // Efface la copie (effacement volontaire du système de fichiers : le répéteur doit repartir à neuf).
  bool invalidate();

private:
  bool readHeader(McBackupHeader& h);
  bool writeHeader(const McBackupHeader& h);
  int readFileBlock(fs::FS& fs, McBackupBlock b);  // remplit _buf, retourne la longueur ou -1
  bool writeFileBlock(fs::FS& fs, McBackupBlock b, size_t len);

  M24M01Hal* _eeprom;
  uint8_t _buf[MC_BACKUP_PREFS_MAX];  // un bloc à la fois (tâche mesh ou boot, jamais en parallèle)
};
