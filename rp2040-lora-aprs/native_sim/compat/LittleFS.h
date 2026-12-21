#pragma once

#include "FS.h"

class LittleFSClass : public fs::FS {
public:
  bool begin();
  File open(const char* path, const char* mode) override;
  bool remove(const char* path) override;
  bool rename(const char* from, const char* to);  // remplace la destination, comme lfs_rename
  bool mkdir(const char* path) override;
  bool exists(const char* path) override;
  bool format() { return true; }
  bool info(FSInfo& i) { i.totalBytes = 1024 * 1024; i.usedBytes = 0; return true; }  // place libre fixe simulée
};

extern LittleFSClass LittleFS;
