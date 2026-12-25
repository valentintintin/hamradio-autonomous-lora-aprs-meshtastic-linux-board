#include "mesh/MeshcoreRepeater.h"
#include "cli/CommandHandler.h"
#include <cstring>
#include <base64.hpp>

#include "core/Log.h"
#include "core/LockGuard.h"

#include "hal/eeprom/MeshcoreBackup.h"
#include <LittleFS.h>
#include <target.h>

extern Settings settings;
extern CommandHandler command_handler;
extern MeshcoreBackup meshcore_backup;

#define PUBLIC_GROUP_PSK                "izOH6cXN6mrJ5e26oRXNcg=="

// Même filtre que MyMesh : répéteur entendu en zéro saut, hors « Share » (codes de transport {0, 0}).
void MeshcoreRepeater::onAdvertRecv(mesh::Packet* packet, const mesh::Identity& id, uint32_t timestamp,
                                    const uint8_t* app_data, size_t app_data_len) {
    MyMesh::onAdvertRecv(packet, id, timestamp, app_data, app_data_len);
    const bool share = packet->hasTransportCodes() && packet->transport_codes[0] == 0 && packet->transport_codes[1] == 0;
    if (packet->getPathHashCount() != 0 || share) {
        return;
    }
    AdvertDataParser parser(app_data, (uint8_t)app_data_len);
    if (parser.isValid() && parser.getType() == ADV_TYPE_REPEATER) {
        rememberNeighbour(id.pub_key, parser.getName(), parser.hasLatLon(), parser.getIntLat(), parser.getIntLon(),
                          packet->getSNR());
    }
}

void MeshcoreRepeater::rememberNeighbour(const uint8_t* key, const char* name, bool has_pos, int32_t lat, int32_t lon,
                                         float snr) {
    LockGuard lock(_shared_mutex);
    const uint32_t now = millis();
    MeshNeighbour* slot = nullptr;
    for (MeshNeighbour& n : _neighbours_seen) {
        if (n.heard_ms != 0 && memcmp(n.key, key, sizeof(n.key)) == 0) {
            slot = &n;
            break;
        }
    }
    if (!slot) {
        // Case libre ou, à défaut, la plus ancienne.
        slot = &_neighbours_seen[0];
        for (MeshNeighbour& n : _neighbours_seen) {
            if (n.heard_ms == 0) {
                slot = &n;
                break;
            }
            if (now - n.heard_ms > now - slot->heard_ms) {
                slot = &n;
            }
        }
        memset(slot, 0, sizeof(*slot));
        memcpy(slot->key, key, sizeof(slot->key));
    }
    strncpy(slot->name, name, sizeof(slot->name) - 1);
    slot->has_pos = has_pos;
    slot->lat = lat;
    slot->lon = lon;
    slot->snr4 = (int8_t)(snr * 4);
    slot->heard_ms = now ? now : 1;  // 0 est réservé à « case libre »
}

bool MeshcoreRepeater::getNeighbour(uint8_t index, MeshNeighbour& out) {
    LockGuard lock(_shared_mutex);
    if (index >= MESH_NEIGHBOURS_MAX || _neighbours_seen[index].heard_ms == 0) {
        return false;
    }
    out = _neighbours_seen[index];
    return true;
}

void MeshcoreRepeater::publishStats() {
    MeshStats s;
    s.tx_flood = getNumSentFlood();
    s.tx_direct = getNumSentDirect();
    s.rx_flood = getNumRecvFlood();
    s.rx_direct = getNumRecvDirect();
    s.pkt_tx = radio_driver.getPacketsSent();
    s.pkt_rx = radio_driver.getPacketsRecv();
    s.rx_errors = radio_driver.getPacketsRecvErrors();
    s.tx_air_ms = getTotalAirTime();
    s.rx_air_ms = getReceiveAirTime();
    s.noise_floor = (int16_t)radio_driver.getNoiseFloor();
    s.err_flags = _err_flags;
    LockGuard lock(_shared_mutex);
    _stats = s;
}

void MeshcoreRepeater::getStats(MeshStats& out) {
    LockGuard lock(_shared_mutex);
    out = _stats;
}

void MeshcoreRepeater::handleCommand(const uint32_t sender_timestamp, char* command, char* reply) {
  while (*command == ' ') {
    command++;
  }

  // Même préfixe optionnel "XX|" que MyMesh::handleCommand (CLI des apps companion) :
  // renvoyé tel quel devant la réponse.
  const bool prefixed = strlen(command) > 4 && command[2] == '|';
  char* cmd = prefixed ? command + 3 : command;

  if (strncmp(cmd, "my ", 3) == 0) {
    if (prefixed) {
      memcpy(reply, command, 3);
    }
    const size_t prefix_len = prefixed ? 3 : 0;
    command_handler.execute(cmd + 3, reply + prefix_len, CLI_RADIO_REPLY_MAX_LEN - prefix_len,
                            sender_timestamp == 0);
    return;
  }

  MyMesh::handleCommand(sender_timestamp, command, reply);

  // MeshCore ne met à jour que l'horloge interne : sans la puce RX8025T, l'heure reçue serait perdue à la coupure.
  if ((strncmp(cmd, "time ", 5) == 0 || strncmp(cmd, "clock sync", 10) == 0) && strstr(reply, "OK - clock set")) {
    externalRtc.writeTime(rtc_clock.getCurrentTime());
  }
}

void MeshcoreRepeater::savePrefs() {
  MyMesh::savePrefs();
  meshcore_backup.sync(LittleFS);
}

bool MeshcoreRepeater::saveRegions() {
  const bool ok = MyMesh::saveRegions();
  meshcore_backup.sync(LittleFS);
  return ok;
}

void MeshcoreRepeater::saveIdentity(const mesh::LocalIdentity& new_id) {
  MyMesh::saveIdentity(new_id);
  meshcore_backup.sync(LittleFS);
}

bool MeshcoreRepeater::formatFileSystem() {
  const bool ok = MyMesh::formatFileSystem();
  if (ok) {
    meshcore_backup.invalidate();
  }
  return ok;
}

// Décodage des messages de canaux désactivé : il ne servait qu'à un log de debug, le relais n'en a pas besoin.
// Pour le réactiver : décommenter searchChannelsByHash et onGroupDataRecv, ici, dans le .h et dans test_misc_mesh.
// int MeshcoreRepeater::searchChannelsByHash(const uint8_t* hash, mesh::GroupChannel dest[], int max_matches) {
//   int n = 0;
//   for (int i = 0; i < MAX_GROUP_CHANNELS && n < max_matches; i++) {
//     // name vide = slot inutilisé, à ignorer même si hash[0]==0 par coïncidence
//     // (PATH_HASH_SIZE == 1, donc 1 chance sur 256 de collision).
//     if (channels[i].channel_details.name[0] == '\0') {
//       continue;
//     }
//     if (channels[i].channel_details.channel.hash[0] == hash[0]) {
//       dest[n++] = channels[i].channel_details.channel;
//     }
//   }
//   return n;
// }

void MeshcoreRepeater::loadChannelsFromSettings() {
  for (int i = 0; i < MAX_GROUP_CHANNELS; i++) {
    const MeshChannelSettings& cfg = settings.mesh_channels[i];
    if (cfg.name[0] == '\0') {
      channels[i] = MeshcoreChannelRegion{};
      continue;
    }
    addChannel(i, cfg.name, cfg.region);
  }
}

// Désactivé, voir searchChannelsByHash.
// void MeshcoreRepeater::onGroupDataRecv(mesh::Packet *packet, uint8_t type,
//                                                  const mesh::GroupChannel &channel, uint8_t *data,
//                                                  size_t len) {
//   const uint8_t txt_type = data[4];
//   if (type == PAYLOAD_TYPE_GRP_TXT && len > 5 && (txt_type >> 2) == 0) {
//     uint32_t timestamp;
//     memcpy(&timestamp, data, 4);
//
//     // len peut dépasser la longueur d'origine (padding zéro) : on retermine
//     // la chaîne nous-mêmes.
//     data[len] = 0;
//     const auto text = (const char *)&data[5];
//
//     const MeshcoreChannelRegion* decoded_channel_region = nullptr;
//     for (const auto &i : channels) {
//       if (i.channel_details.channel.hash[0] == channel.hash[0]) {
//         decoded_channel_region = &i;
//         break;
//       }
//     }
//
//     LOG_D("MESH", "Received TXT '%s' for channel %u (%s)", text, (unsigned)channel.hash[0], decoded_channel_region != nullptr ? decoded_channel_region->channel_details.name : "" "-");
//   }
// }

MeshcoreChannelRegion *MeshcoreRepeater::addChannel(const uint8_t index,
  const char *name, const char *region) {
  if (index >= MAX_GROUP_CHANNELS) {
    LOG_W("MESH", "Invalid channel index %d (max: %d)", index, MAX_GROUP_CHANNELS - 1);
    return nullptr;
  }

  LOG_D("MESH", "Configure channel '%s' at index %d", name, index);

  if (strlen(name) >= sizeof(channels[index].channel_details.name)) {
    LOG_W("MESH", "Invalid channel name '%s': length %d >= %d", name, strlen(name),
                       sizeof(channels[index].channel_details.name));
    return nullptr;
  }

  if (strlen(region) >= sizeof(channels[index].region)) {
    LOG_W("MESH", "Invalid region '%s' for channel '%s': length %d >= %d", region, name,
                       strlen(region), sizeof(channels[index].region));
    return nullptr;
  }

  const auto bridge_channel = &channels[index];
  memset(bridge_channel->channel_details.channel.secret, 0,
         sizeof(bridge_channel->channel_details.channel.secret));
  memset(bridge_channel->channel_details.channel.hash, 0,
         sizeof(bridge_channel->channel_details.channel.hash));
  memset(bridge_channel->channel_details.name, 0, sizeof(bridge_channel->channel_details.name));
  memset(&bridge_channel->region, 0, sizeof(bridge_channel->region));

  int len = 0;

  if (strcasecmp(name, "Public") == 0) {
    const auto psk_base64 = PUBLIC_GROUP_PSK;
    len = decode_base64((unsigned char *)psk_base64, strlen(psk_base64),
                        bridge_channel->channel_details.channel.secret);
    if (len == 32 || len == 16) {
      mesh::Utils::sha256(bridge_channel->channel_details.channel.hash,
                          sizeof(bridge_channel->channel_details.channel.hash),
                          bridge_channel->channel_details.channel.secret, len);
    } else {
      LOG_W("MESH", "Invalid decoded PSK length for public channel: %d", len);

      return nullptr;
    }
  } else {
    len = 16;
    mesh::Utils::sha256(bridge_channel->channel_details.channel.secret, len, (const uint8_t *)name,
                        strlen(name));
  }

  mesh::Utils::sha256(bridge_channel->channel_details.channel.hash,
                      sizeof(bridge_channel->channel_details.channel.hash),
                      bridge_channel->channel_details.channel.secret, len);

  StrHelper::strncpy(bridge_channel->channel_details.name, name,
                     sizeof(bridge_channel->channel_details.name));

  if (!strlen(region)) {
    StrHelper::strncpy(bridge_channel->region, "*", sizeof(bridge_channel->region));
  } else {
    StrHelper::strncpy(bridge_channel->region, region, sizeof(bridge_channel->region));
  }

  LOG_I("MESH", "Channel '%s' [%s] configured (secret[0]=0x%x hash[0]=0x%x) at index %d",
                     name, bridge_channel->region, bridge_channel->channel_details.channel.secret[0],
                     bridge_channel->channel_details.channel.hash[0], index);

  return bridge_channel;
}

// Jamais appelée : gardée pour un usage futur des régions de canal (à décommenter aussi dans le .h).
// bool MeshcoreRepeater::getKeyFromRegion(const char *region_name, TransportKey &scope) {
//   memset(scope.key, 0, sizeof(scope.key));
//   if (strcmp(region_name, "*") == 0) {
//     return false; // use fallback
//   }
//   if (region_name[0] == '$') {
//     return false; // private region unsupported without keystore
//   }
//   char region_tag[32] = {};
//   if (region_name[0] == '#') {
//     StrHelper::strncpy(region_tag, region_name, sizeof(region_tag));
//   } else {
//     region_tag[0] = '#';
//     StrHelper::strncpy(&region_tag[1], region_name, sizeof(region_tag) - 1);
//   }
//   mesh::Utils::sha256(scope.key, sizeof(scope.key), (const uint8_t *)region_tag, strlen(region_tag));
//   return true;
// }