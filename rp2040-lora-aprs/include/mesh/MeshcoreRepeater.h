#pragma once

#include "ChannelDetails.h"
#include "MyMesh.h"
#include "config/Settings.h"
#include "core/Version.h"
#include <FreeRTOS.h>
#include <semphr.h>

struct MeshcoreChannelRegion {
    ChannelDetails channel_details{};
    char region[31] = {'*'};
};

// Répéteurs voisins (entendus en zéro saut), pour la commande `json`. MyMesh garde seulement clé, SNR et heure :
// le nom et la position viennent de l'advert, que MyMesh jette. Tableau fixe, pas d'allocation.
#define MESH_NEIGHBOURS_MAX 16

struct MeshNeighbour {
    uint8_t key[4];                  // début de la clé publique
    char name[MAX_ADVERT_DATA_SIZE];
    bool has_pos;
    int32_t lat, lon;                // millionièmes de degré
    int8_t snr4;                     // SNR x 4
    uint32_t heard_ms;               // millis() de la dernière écoute (0 = case libre)
};

// Compteurs MeshCore recopiés par la tâche mesh (publishStats) : les autres tâches ne touchent jamais MeshCore.
struct MeshStats {
    uint32_t tx_flood, tx_direct, rx_flood, rx_direct;
    uint32_t pkt_tx, pkt_rx, rx_errors;
    uint32_t tx_air_ms, rx_air_ms;
    int16_t noise_floor;             // dBm, 0 = pas encore mesuré
    uint16_t err_flags;
};

// Secret/hash de chaque canal dérivé du nom par sha256, jamais stocké dans
// les settings eux-mêmes.
class MeshcoreRepeater : public MyMesh {
public:
    MeshcoreRepeater(mesh::MainBoard& board, mesh::Radio& radio, mesh::MillisecondClock& ms,
                     mesh::RNG& rng, mesh::RTCClock& rtc, mesh::MeshTables& tables)
    : MyMesh(board, radio, ms, rng, rtc, tables) {
        _shared_mutex = xSemaphoreCreateMutex();
    };

    void begin(FILESYSTEM* fs) {
        MyMesh::begin(fs);
        loadChannelsFromSettings();
    }

    void handleCommand(uint32_t sender_timestamp, char* command, char* reply);

    // Points d'enregistrement de MeshCore (CLI, app, commande distante : tous passent par la tâche mesh) :
    // la copie EEPROM est mise à jour juste après chacun d'eux.
    void savePrefs() override;
    bool saveRegions() override;
    void saveIdentity(const mesh::LocalIdentity& new_id) override;
    // Effacement volontaire (`mesh erase`) : la copie EEPROM est effacée aussi, le répéteur repart à neuf.
    bool formatFileSystem() override;

    // Concaténation à la compilation (littéraux) : nôtre puis celui de MeshCore.
    // Sert aussi à la commande "version" du CommandHandler (une seule source).
    const char* getFirmwareVer() override { return APP_VERSION " / MC " FIRMWARE_VERSION; }
    const char* getBuildDate() override { return APP_BUILD_DATE " / MC " FIRMWARE_BUILD_DATE; }

    void loadChannelsFromSettings();

    // Écrit par la tâche mesh (onAdvertRecv), lu par la tâche cli : _shared_mutex.
    void rememberNeighbour(const uint8_t* key, const char* name, bool has_pos, int32_t lat, int32_t lon, float snr);
    // Copie le i-ème voisin ; false si case libre.
    bool getNeighbour(uint8_t index, MeshNeighbour& out);

    // publishStats() : tâche mesh seulement (lit MeshCore et la radio) ; getStats() : n'importe quelle tâche.
    void publishStats();
    void getStats(MeshStats& out);

    // Réapplique les réglages radio MeshCore (mêmes appels que MyMesh::begin) après une réinitialisation de la puce.
    void applyRadioPrefs() {
        NodePrefs* p = getNodePrefs();
        radio_driver.setParams(p->freq, p->bw, p->sf, p->cr);
        radio_driver.setTxPower(p->tx_power_dbm);
        radio_driver.setRxBoostedGainMode(p->rx_boosted_gain);
    }

    // Rechargement différé : appliqué par la tâche mesh (MeshCore non thread-safe).
    void requestChannelReload() { _reload_channels = true; }
    void requestChannelReloadApply() {
        if (_reload_channels) {
            _reload_channels = false;
            loadChannelsFromSettings();
        }
    }

protected:
    void onAdvertRecv(mesh::Packet* packet, const mesh::Identity& id, uint32_t timestamp, const uint8_t* app_data,
                      size_t app_data_len);
    // Décodage des messages de canaux désactivé, voir MeshcoreRepeater.cpp.
    // int searchChannelsByHash(const uint8_t* hash, mesh::GroupChannel dest[], int max_matches) override;
    // void onGroupDataRecv(mesh::Packet* packet, uint8_t type, const mesh::GroupChannel& channel, uint8_t* data,
    //                      size_t len) override;

private:
    MeshcoreChannelRegion* addChannel(uint8_t index, const char* name, const char* region);
    // bool getKeyFromRegion(const char* region_name, TransportKey& scope);

    MeshcoreChannelRegion channels[MAX_GROUP_CHANNELS] = {};
    volatile bool _reload_channels = false;
    MeshNeighbour _neighbours_seen[MESH_NEIGHBOURS_MAX] = {};
    MeshStats _stats = {};
    SemaphoreHandle_t _shared_mutex;  // protège _neighbours_seen et _stats
};
