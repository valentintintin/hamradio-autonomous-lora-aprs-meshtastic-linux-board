#pragma once

#include <Arduino.h>

class MeshcoreRepeater;

// « version » doit tenir en entier (~130 au pire) ; le tampon de réponse MeshCore fait 161.
constexpr size_t CLI_RADIO_REPLY_MAX_LEN = 150;

class CommandHandler {
public:
  bool execute(const char* input, Print& out, bool isLocal = true);
  bool execute(const char* input, char* outBuf, size_t outLen, bool isLocal = false);

private:
  void cmdGet(const char* key, Print& out);
  void cmdSet(const char* key, const char* value, Print& out);
  void cmdSetClockDate(const char* value, Print& out);
  void cmdList(Print& out, bool isLocal);
  void cmdSave(Print& out);
  void cmdVersion(Print& out);
  void cmdJson(Print& out);
  void cmdOta(const char* args, Print& out, bool isLocal);
  void cmdDefaults(Print& out);
  void cmdHistory(const char* args, Print& out, bool isLocal);
  void cmdEventLog(const char* args, Print& out, bool isLocal);
  void cmdSendAprs(const char* content, Print& out);
  void cmdRelay(const char* args, Print& out);
  void cmdImg(const char* args, Print& out, bool isLocal);
};
