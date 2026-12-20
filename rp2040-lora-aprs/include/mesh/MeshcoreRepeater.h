#pragma once

#include "ChannelDetails.h"
#include "MyMesh.h"
#include "aprs/SstvTransmitter.h"
#include "config/Settings.h"
#include "core/Version.h"

struct MeshcoreChannelRegion {
    ChannelDetails channel_details{};
    char region[31] = {'*'};
};

// Secret/hash de chaque canal dérivé du nom par sha256, jamais stocké dans
// les settings eux-mêmes.
class MeshcoreRepeater : public MyMesh {
public:
    MeshcoreRepeater(mesh::MainBoard& board, mesh::Radio& radio, mesh::MillisecondClock& ms,
                     mesh::RNG& rng, mesh::RTCClock& rtc, mesh::MeshTables& tables)
    : MyMesh(board, radio, ms, rng, rtc, tables) {};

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
    int searchChannelsByHash(const uint8_t* hash, mesh::GroupChannel dest[], int max_matches) override;
    void onGroupDataRecv(mesh::Packet* packet, uint8_t type, const mesh::GroupChannel& channel, uint8_t* data,
                         size_t len) override;

private:
    MeshcoreChannelRegion* addChannel(uint8_t index, const char* name, const char* region);
    bool getKeyFromRegion(const char* region_name, TransportKey& scope);

    MeshcoreChannelRegion channels[MAX_GROUP_CHANNELS] = {};
    volatile bool _reload_channels = false;
};
