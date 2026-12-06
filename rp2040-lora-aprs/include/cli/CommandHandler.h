#pragma once

#include <Arduino.h>

class MeshcoreRepeater;

constexpr size_t CLI_RADIO_REPLY_MAX_LEN = 100;

class CommandHandler {
public:
  bool execute(const char* input, Print& out, bool isLocal = true);
  bool execute(const char* input, char* outBuf, size_t outLen, bool isLocal = false);

  bool isPrivilegedCommand(const char* cmd);

private:
  void cmdGet(const char* key, Print& out);
  void cmdSet(const char* key, const char* value, Print& out);
  void cmdSetClockDate(const char* value, Print& out);
  void cmdList(Print& out, bool isLocal);
  void cmdSave(Print& out);
  void cmdStatus(Print& out);
  void cmdVersion(Print& out);
  void cmdDefaults(Print& out);
  void cmdHistory(const char* args, Print& out, bool isLocal);
  void cmdEventLog(const char* args, Print& out, bool isLocal);
  void cmdSendAprs(const char* content, Print& out);
  void cmdImage(const char* args, Print& out, bool isLocal);
  void cmdRelay(const char* args, Print& out);
  void scheduleReboot(bool dfu, Print& out, bool isLocal);
};
