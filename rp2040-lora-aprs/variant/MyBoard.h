#pragma once

#include <Arduino.h>
#include <MeshCore.h>

#include "KeyValueStore.h"
#include "core/Reboot.h"

class MyBoard : public mesh::MainBoard {
protected:
  uint8_t startup_reason;

public:
  void begin();
  uint8_t getStartupReason() const override { return startup_reason; }

  void attachDynamicPrefs(KeyValueStore* prefs) { }  // no-op

  uint16_t getBattMilliVolts() override {
    return 0;
  }

  const char* getManufacturerName() const override { return "F4HVV"; }

  void reboot() override { rebootNow(); }

  bool startOTAUpdate(const char* id, char reply[]) override { return false; }
};
