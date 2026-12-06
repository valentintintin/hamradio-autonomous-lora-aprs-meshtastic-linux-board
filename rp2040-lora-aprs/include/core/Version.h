#pragma once

// Version de CE firmware. FIRMWARE_VERSION / FIRMWARE_BUILD_DATE restent ceux
// de MeshCore (définis par MyMesh.h) ; MeshcoreRepeater les concatène aux nôtres.
#ifndef APP_VERSION
  #define APP_VERSION "v0.1.0"
#endif
#ifndef APP_BUILD_DATE
  #define APP_BUILD_DATE __DATE__
#endif
