#!/bin/bash

# Pico SDK location: an already exported PICO_SDK_PATH wins, otherwise fall
# back to the usual place.
export PICO_SDK_PATH="${PICO_SDK_PATH:-$HOME/pico/pico-sdk}"

# Define the build directory relative to the script's location
SCRIPT_DIR="$(cd "$(dirname "$0")" && pwd)"
BUILD_DIR="$SCRIPT_DIR/build"

# Create the build directory if it doesn't exist
if [ ! -d "$BUILD_DIR" ]; then
    mkdir -p "$BUILD_DIR"
fi

# Navigate to the build directory
cd "$BUILD_DIR" || exit 1

# Run CMake
cmake "$SCRIPT_DIR"

# Build all targets
make -j4 || exit 1

# Generate binary files from ELF files
arm-none-eabi-objcopy -O binary pico_bootloader.elf pico_bootloader.bin
arm-none-eabi-objcopy -O binary application1.elf application1.bin
arm-none-eabi-objcopy -O binary application2.elf application2.bin

# Pose firmware_size et crc32 dans les en-têtes (le bootloader vérifie le CRC d'un slot en essai).
# Flasher ces .bin, pas les .uf2 produits par cmake (en-têtes non patchés).
python3 "$SCRIPT_DIR/ab_slot/tools/patch_header.py" application1.bin application2.bin


