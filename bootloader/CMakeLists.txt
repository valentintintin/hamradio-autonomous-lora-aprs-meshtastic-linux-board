# Minimum required version of CMake
cmake_minimum_required(VERSION 3.12)

set(PICO_NO_TOOLCHAIN_POSTPROCESS 1)
set(PICO_BOARD pico_w)

# Locate the Pico SDK, in this order: -DPICO_SDK_PATH=..., the environment,
# then the usual place.
if(NOT PICO_SDK_PATH)
    if(DEFINED ENV{PICO_SDK_PATH})
        set(PICO_SDK_PATH $ENV{PICO_SDK_PATH})
    else()
        set(PICO_SDK_PATH "$ENV{HOME}/pico/pico-sdk")
    endif()
endif()
if(NOT EXISTS "${PICO_SDK_PATH}/pico_sdk_init.cmake")
    message(FATAL_ERROR
        "No Pico SDK at ${PICO_SDK_PATH} (pico_sdk_init.cmake not found).\n"
        "Export its location:\n"
        "    export PICO_SDK_PATH=/path/to/pico-sdk\n"
        "or pass it on the command line:\n"
        "    cmake -DPICO_SDK_PATH=/path/to/pico-sdk ..")
endif()
message(STATUS "Pico SDK: ${PICO_SDK_PATH}")

# Include the Pico SDK and set up the project
include(${PICO_SDK_PATH}/pico_sdk_init.cmake)

project(pico_bootloader C CXX ASM)

# Set C/C++ standards
set(CMAKE_C_STANDARD 11)
set(CMAKE_CXX_STANDARD 17)

pico_sdk_init()

# En-têtes partagés (flash.h, slot_ctl.h…) : aussi utilisés par la bibliothèque PlatformIO ab_slot
include_directories(${CMAKE_CURRENT_SOURCE_DIR}/ab_slot/include)

add_executable(pico_bootloader
    bootloader.c          # Main application logic
)

add_executable(application1
    application1.c          # Main application logic
)
add_executable(application2
    application2.c          # Main application logic
)

pico_set_linker_script(application1 ${CMAKE_CURRENT_SOURCE_DIR}/application1_memmap.ld)
pico_set_linker_script(application2 ${CMAKE_CURRENT_SOURCE_DIR}/application2_memmap.ld)
pico_set_linker_script(pico_bootloader ${CMAKE_CURRENT_SOURCE_DIR}/bootloader_memmap.ld)

pico_enable_stdio_usb(pico_bootloader 0)

# Enable USB output, disable UART output
pico_enable_stdio_usb(application1 1)
pico_enable_stdio_usb(application2 1)
pico_enable_stdio_uart(application1 0)
pico_enable_stdio_uart(application2 0)

# Add support for extra output formats (map/bin/hex/uf2)
pico_add_extra_outputs(application1)
pico_add_extra_outputs(application2)

# Link the required libraries to the project
target_link_libraries(pico_bootloader
    pico_stdlib                    # Standard Pico SDK library
    hardware_flash                 # slot_ctl.h : réécriture des en-têtes
    hardware_watchdog
    hardware_sync
)
target_link_libraries(application1
    pico_stdlib                    # Standard Pico SDK library
)
target_link_libraries(application2
    pico_stdlib                    # Standard Pico SDK library
)
