#include "aprs/AprsEngine.h"
#include "core/Log.h"
#include "core/LockGuard.h"
#include <target.h>
#include <time.h>
#include <string.h>
#include <stdio.h>

#define TAG "APRS-ENG"

// __DATE__ = "Mmm dd yyyy" : l'année est aux indices 7..10.
#define BUILD_YEAR ((__DATE__[7] - '0') * 1000 + (__DATE__[8] - '0') * 100 + (__DATE__[9] - '0') * 10 + (__DATE__[10] - '0'))

extern AprsDispatcher aprs_dispatcher;
extern Settings settings;

AprsEngine::AprsEngine(): _event_cb(nullptr) {
  _mutex = xSemaphoreCreateRecursiveMutex();
}

bool AprsEngine::encodeAndSend(size_t size, AprsPriority priority, uint32_t delay_ms) {
  if (size == 0) {
    return false;
  }

  if (size > APRS_MAX_PACKET_SIZE - LORA_APRS_HEADER_SIZE) {
    LOG_E(TAG, "Paquet trop grand: %u", (unsigned)size);
    return false;
  }

  _raw_buf[0] = LORA_APRS_HEADER_0;
  _raw_buf[1] = LORA_APRS_HEADER_1;
  _raw_buf[2] = LORA_APRS_HEADER_2;
  memcpy(_raw_buf + LORA_APRS_HEADER_SIZE, _text_buf, size);

  LOG_T(TAG, "TX %u bytes prio=%d", (unsigned)(size + LORA_APRS_HEADER_SIZE), (int)priority);
  return aprs_dispatcher.send(_raw_buf, size + LORA_APRS_HEADER_SIZE, priority, delay_ms);
}

bool AprsEngine::sendPosition(const char* comment) {
  RecursiveLockGuard lock(_mutex);

  aprs::Position position;
  position.symbol = settings.aprs.symbol;
  position.overlay = settings.aprs.symbolTable;
  position.latitude = settings.aprs.latitude;
  position.longitude = settings.aprs.longitude;
  position.altitudeFeet = settings.aprs.altitude * 3.28084;
  position.altitudeInComment = false;

  size_t written = 0;
  aprs::Result r = aprs::encodePosition(settings.aprs.callsign, settings.aprs.destination, settings.aprs.path,
                                        position, nullptr, nullptr, comment,
                                        _text_buf, sizeof(_text_buf), &written);
  if (r != aprs::Result::Ok) {
    return false;
  }

  return encodeAndSend(written, AprsPriority::Beacon);
}

bool AprsEngine::sendWeather() {
  RecursiveLockGuard lock(_mutex);

  aprs::Weather weather;
  if (_event_cb) {
    _event_cb->fillWeatherData(weather);
  }

  // Rapport sans position ni symbole : n'écrase pas l'icône de la trame position.
  // RTC pas réglée (année < année de compilation) : on omet l'horodatage plutôt que d'envoyer une fausse date.
  aprs::Timestamp ts;
  const aprs::Timestamp* ts_ptr = nullptr;
  time_t now = (time_t)rtc_clock.getCurrentTime();
  struct tm utc;
  gmtime_r(&now, &utc);
  if (utc.tm_year + 1900 >= BUILD_YEAR) {
    ts.month = utc.tm_mon + 1;
    ts.day = utc.tm_mday;
    ts.hour = utc.tm_hour;
    ts.minute = utc.tm_min;
    ts_ptr = &ts;
  }

  size_t written = 0;
  aprs::Result r = aprs::encodeWeather(settings.aprs.callsign, settings.aprs.destination, settings.aprs.path,
                                       weather, ts_ptr, _text_buf, sizeof(_text_buf), &written);
  if (r != aprs::Result::Ok) {
    return false;
  }

  return encodeAndSend(written, AprsPriority::Beacon);
}

bool AprsEngine::sendStatus(const char* text) {
  RecursiveLockGuard lock(_mutex);

  size_t written = 0;
  aprs::Result r = aprs::encodeStatus(settings.aprs.callsign, settings.aprs.destination, settings.aprs.path,
                                      text, _text_buf, sizeof(_text_buf), &written);
  if (r != aprs::Result::Ok) {
    return false;
  }

  return encodeAndSend(written, AprsPriority::Beacon);
}

bool AprsEngine::sendStatusIfChanged(uint32_t max_interval_ms) {
  RecursiveLockGuard lock(_mutex);

  if (!_event_cb) {
    return false;
  }

  char text[64];
  text[0] = '\0';
  _event_cb->fillStatusText(text, sizeof(text));
  if (!text[0]) {
    return false;
  }

  // Premier envoi : _last_status_text est vide, donc "changed" est vrai.
  bool changed = strcmp(text, _last_status_text) != 0;

  // Le réglage peut changer à chaud : sans restart, le timer en cours continue.
  _status_timer.setInterval(max_interval_ms, false);
  if (!changed && !_status_timer.hasExpired()) {
    return false;
  }

  // Mémorisé seulement si envoyé : file TX pleine => retenté au prochain appel.
  if (!sendStatus(text)) {
    return false;
  }
  strncpy(_last_status_text, text, sizeof(_last_status_text) - 1);
  _last_status_text[sizeof(_last_status_text) - 1] = '\0';
  _status_timer.restart();
  return true;
}

bool AprsEngine::sendTelemetry() {
  RecursiveLockGuard lock(_mutex);

  aprs::Telemetry telemetry;
  telemetry.sequenceNumber = ++_telemetry_seq;

  if (_event_cb) {
    _event_cb->fillTelemetryData(telemetry);
  }

  size_t written = 0;
  aprs::Result r = aprs::encodeTelemetryData(settings.aprs.callsign, settings.aprs.destination,
                                             settings.aprs.pathTelemetry, telemetry, nullptr,
                                             _text_buf, sizeof(_text_buf), &written);
  if (r != aprs::Result::Ok) {
    return false;
  }

  return encodeAndSend(written, AprsPriority::Low);
}

bool AprsEngine::sendTelemetryParams() {
  RecursiveLockGuard lock(_mutex);

  aprs::Telemetry telemetry;
  if (_event_cb) {
    _event_cb->fillTelemetryData(telemetry);
  }

  bool ok = true;
  size_t written = 0;

  aprs::Result r = aprs::encodeTelemetryLabel(settings.aprs.callsign, settings.aprs.destination,
                                              settings.aprs.pathTelemetry, telemetry,
                                              _text_buf, sizeof(_text_buf), &written);
  ok = (r == aprs::Result::Ok) && encodeAndSend(written, AprsPriority::Low, 0);

  r = aprs::encodeTelemetryUnit(settings.aprs.callsign, settings.aprs.destination,
                                settings.aprs.pathTelemetry, telemetry,
                                _text_buf, sizeof(_text_buf), &written);
  ok = ((r == aprs::Result::Ok) && encodeAndSend(written, AprsPriority::Low, 500)) && ok;

  r = aprs::encodeTelemetryEquation(settings.aprs.callsign, settings.aprs.destination,
                                    settings.aprs.pathTelemetry, telemetry,
                                    _text_buf, sizeof(_text_buf), &written);
  ok = ((r == aprs::Result::Ok) && encodeAndSend(written, AprsPriority::Low, 1000)) && ok;

  r = aprs::encodeTelemetryBitSense(settings.aprs.callsign, settings.aprs.destination,
                                    settings.aprs.pathTelemetry, telemetry,
                                    _text_buf, sizeof(_text_buf), &written);
  ok = ((r == aprs::Result::Ok) && encodeAndSend(written, AprsPriority::Low, 1500)) && ok;

  return ok;
}

bool AprsEngine::sendMessage(const char* destination, const char* message, const char* ackToAsk) {
  RecursiveLockGuard lock(_mutex);

  aprs::Message msg;
  strncpy(msg.destination, destination, sizeof(msg.destination) - 1);
  strncpy(msg.message, message, sizeof(msg.message) - 1);
  if (ackToAsk && ackToAsk[0]) {
    strncpy(msg.ackToAsk, ackToAsk, sizeof(msg.ackToAsk) - 1);
  }

  size_t written = 0;
  aprs::Result r = aprs::encodeMessage(settings.aprs.callsign, settings.aprs.destination, settings.aprs.path,
                                       msg, _text_buf, sizeof(_text_buf), &written);
  if (r != aprs::Result::Ok) {
    return false;
  }

  return encodeAndSend(written, AprsPriority::AckMessage);
}

bool AprsEngine::sendAck(const char* destination, const char* ackId) {
  RecursiveLockGuard lock(_mutex);

  aprs::Message msg;
  strncpy(msg.destination, destination, sizeof(msg.destination) - 1);
  strncpy(msg.ackToConfirm, ackId, sizeof(msg.ackToConfirm) - 1);

  size_t written = 0;
  aprs::Result r = aprs::encodeMessage(settings.aprs.callsign, settings.aprs.destination, settings.aprs.path,
                                       msg, _text_buf, sizeof(_text_buf), &written);
  if (r != aprs::Result::Ok) {
    return false;
  }

  return encodeAndSend(written, AprsPriority::AckMessage);
}

bool AprsEngine::sendItem(const char* name, char symbol, char symbolTable,
                          const char* comment, double latitude, double longitude,
                          uint16_t altitude, bool alive) {
  RecursiveLockGuard lock(_mutex);

  aprs::ObjectItem item;
  strncpy(item.name, name, sizeof(item.name) - 1);
  item.active = alive;

  aprs::Position position;
  position.latitude = latitude;
  position.longitude = longitude;
  position.symbol = symbol;
  position.overlay = symbolTable;
  position.altitudeFeet = altitude * 3.28084;
  position.altitudeInComment = true;

  size_t written = 0;
  aprs::Result r = aprs::encodeObjectItem(settings.aprs.callsign, settings.aprs.destination, settings.aprs.path,
                                          aprs::PacketType::Item, item, position, comment,
                                          _text_buf, sizeof(_text_buf), &written);
  if (r != aprs::Result::Ok) {
    return false;
  }

  return encodeAndSend(written, AprsPriority::Beacon);
}

bool AprsEngine::sendRaw(const char* content) {
  RecursiveLockGuard lock(_mutex);

  if (!content || !content[0]) {
    return false;
  }

  size_t written = 0;
  aprs::Result r = aprs::encodeRaw(settings.aprs.callsign, settings.aprs.destination, settings.aprs.path,
                                   content, _text_buf, sizeof(_text_buf), &written);
  if (r != aprs::Result::Ok) {
    return false;
  }

  return encodeAndSend(written, AprsPriority::Beacon);
}

void AprsEngine::handleDigipeat(aprs::PacketLite& pkt) {
  if (!settings.aprs.digipeaterEnabled) {
    return;
  }

  if (strcasecmp(pkt.source, settings.aprs.callsign) == 0) {
    return;
  }

  if (!aprs::canBeDigipeated(pkt.path, sizeof(pkt.path), settings.aprs.callsign)) {
    return;
  }

  uint32_t now = millis();
  uint32_t hash = _dedup.hash(pkt);
  if (_dedup.isDuplicate(hash, now)) {
    return;
  }

  size_t written = 0;
  aprs::Result r = aprs::encodeRaw(pkt.source, pkt.destination, pkt.path[0] ? pkt.path : nullptr,
                                   pkt.content, _text_buf, sizeof(_text_buf), &written);
  if (r != aprs::Result::Ok) {
    return;
  }

  _dedup.remember(hash, now);

  // Délai aléatoire pour limiter les collisions entre digipeaters qui
  // reçoivent tous la même trame en même temps.
  uint32_t delay = random(100, 500);
  LOG_I(TAG, "Digipeat %s via %s", pkt.source, settings.aprs.callsign);
  encodeAndSend(written, AprsPriority::Digipeat, delay);
}

// Répond aux queries APRS (?APRS, ?WX, ?PING). Retourne true si la query nous
// est adressée : elle est alors consommée et ne doit pas être digipeatée.
// Les queries générales et celles destinées à d'autres stations retournent
// false pour continuer à se propager via les digipeaters.
bool AprsEngine::handleQuery(const aprs::PacketLite& pkt) {
  aprs::Query query;
  if (!aprs::decodeQuery(pkt, query)) {
    return false;
  }

  bool directed = query.destination[0] != '\0';
  if (directed && strcasecmp(query.destination, settings.aprs.callsign) != 0) {
    return false;
  }

  if (!directed) {
    unsigned long now = millis();
    if (_last_general_query_reply_ms != 0 &&
        (now - _last_general_query_reply_ms) < APRS_GENERAL_QUERY_MIN_INTERVAL_MS) {
      LOG_T(TAG, "Query générale %s ignorée (anti-flood)", query.type);
      return false;
    }
    _last_general_query_reply_ms = now;
  }

  LOG_I(TAG, "Query %s de %s (%s)", query.type, pkt.source, directed ? "dirigée" : "générale");

  if (strcasecmp(query.type, "APRS") == 0 || strcasecmp(query.type, "APRSP") == 0) {
    sendPosition(settings.aprs.comment);
  } else if (strcasecmp(query.type, "WX") == 0) {
    sendWeather();
  } else if (strcasecmp(query.type, "PING") == 0) {
    if (directed) {
      sendMessage(pkt.source, "PONG");
    }
  } else {
    LOG_D(TAG, "Query %s non supportée", query.type);
  }
  return directed;
}

void AprsEngine::onAprsPacketReceived(const uint8_t* data, uint8_t len, float rssi, float snr) {
  RecursiveLockGuard lock(_mutex);

  if (len < LORA_APRS_HEADER_SIZE + 1) {
    return;
  }
  if (data[0] != LORA_APRS_HEADER_0 || data[1] != LORA_APRS_HEADER_1 || data[2] != LORA_APRS_HEADER_2) {
    return;
  }

  // `data` n'est pas garanti NUL-terminé (bytes bruts radio) ; aprs::decode
  // attend un C-string.
  char payload[APRS_TEXT_BUFFER_SIZE];
  size_t payload_len = (size_t)len - LORA_APRS_HEADER_SIZE;
  if (payload_len >= sizeof(payload)) {
    payload_len = sizeof(payload) - 1;
  }
  memcpy(payload, data + LORA_APRS_HEADER_SIZE, payload_len);
  payload[payload_len] = '\0';

  if (!aprs::decode(payload, _rx_pkt)) {
    return;
  }

  LOG_D(TAG, "RX de %s RSSI:%.0f SNR:%.1f", _rx_pkt.source, rssi, snr);

  if (strcasecmp(_rx_pkt.source, settings.aprs.callsign) == 0) {
    return;
  }

  if (_event_cb) {
    _event_cb->onAprsFrameReceived(_rx_pkt, rssi, snr);
  }

  if (_rx_pkt.type == aprs::PacketType::Message) {
    aprs::Message message;
    if (aprs::decodeMessage(_rx_pkt, message) &&
        strcasecmp(message.destination, settings.aprs.callsign) == 0) {

      if (message.ackToConfirm[0]) {
        sendAck(_rx_pkt.source, message.ackToConfirm);
      }

      if (message.message[0] && !message.ackConfirmed[0] && !message.ackRejected[0]) {
        LOG_I(TAG, "MSG de %s: %s", _rx_pkt.source, message.message);
        if (_event_cb) {
          _event_cb->onAprsMessageReceived(_rx_pkt.source, message.message);
        }
      }
      return;
    }
  } else if (_rx_pkt.type == aprs::PacketType::Query) {
    // Une query dirigée vers nous est consommée ; les générales et celles
    // destinées à d'autres stations restent digipeatées.
    if (handleQuery(_rx_pkt)) {
      return;
    }
  }

  if (_rx_pkt.viaThirdParty) {
    // On digipeate l'enveloppe externe telle quelle : son path décide, pas celui de la trame intérieure.
    aprs::PacketLite outer;
    if (aprs::decode(_rx_pkt.raw, outer, false)) {
      handleDigipeat(outer);
    }
    return;
  }
  handleDigipeat(_rx_pkt);
}
