cmake_minimum_required(VERSION 3.22)

#
# This file is generated only once,
# and is not re-generated if converter is called multiple times.
#
# User is free to modify the file as much as necessary
#

# Setup compiler settings
set(CMAKE_C_STANDARD 11)
set(CMAKE_C_STANDARD_REQUIRED ON)
set(CMAKE_C_EXTENSIONS ON)


# Define the build type
if(NOT CMAKE_BUILD_TYPE)
    set(CMAKE_BUILD_TYPE "Debug")
endif()

# Set the project name
set(CMAKE_PROJECT_NAME ActuationBoard)

# Enable compile command to ease indexing with e.g. clangd
set(CMAKE_EXPORT_COMPILE_COMMANDS TRUE)

# Core project settings
project(${CMAKE_PROJECT_NAME})
option(ENABLE_TELEMETRY "Enable the telemetry subsystem" ON)
message("Build type: " ${CMAKE_BUILD_TYPE})

# Enable CMake support for ASM and C languages
enable_language(C ASM)
option(SEDS_FIRMWARE_SIM_TEST "Enable simulator-only network observability" OFF)
if(SEDS_FIRMWARE_SIM_TEST)
    add_compile_definitions(SEDS_FIRMWARE_SIM_TEST=1)
endif()
# Hall current-sense mismatch abort (Core/Inc/current_sense_trust.h). OFF: the
# fitted Hall chains saturate (docs/hall-current-sense-audit.md).
option(AB_HALL_MISMATCH_ABORT "Abort on commanded-vs-Hall current mismatch" OFF)
if(AB_HALL_MISMATCH_ABORT)
    add_compile_definitions(AB_HALL_MISMATCH_ABORT=1)
endif()
# Simulator-only FLIGHT_STATE admission probe (never in release images).
option(FLIGHT_STATE_PROBE "Simulator-only FLIGHT_STATE admission probe" OFF)
if(FLIGHT_STATE_PROBE)
    add_compile_definitions(FLIGHT_STATE_PROBE=1)
endif()

include(FetchContent)
find_package(Python3 COMPONENTS Interpreter REQUIRED)
if(POLICY CMP0169)
    cmake_policy(SET CMP0169 OLD)
endif()

# Fetch LaunchCore's stable release and rolling SEDSNet main. Keep FetchContent
# connected so configuring picks up newly validated networking fixes.

# LaunchCore (bootloader) stays pinned to one commit. Its source is cached in
# .deps/ at the repository root (outside build/, so it survives `build.py
# clean`): with that commit already there, no network is needed.
if(NOT DEFINED SEDS_DEPS_DIR)
    set(SEDS_DEPS_DIR "${CMAKE_SOURCE_DIR}/.deps" CACHE PATH
        "Persistent cache of fetched dependency sources (SEDSnet, LaunchCore)")
endif()
set(_launchcore_tag 543945e794f554992fa5fc14d618431e30c3a11c)
set(_launchcore_cache "${SEDS_DEPS_DIR}/launchcore-${_launchcore_tag}")
if(NOT FETCHCONTENT_SOURCE_DIR_SEDSLAUNCHCORE AND EXISTS "${_launchcore_cache}/cmake/launchcore_stm32.cmake")
    set(FETCHCONTENT_SOURCE_DIR_SEDSLAUNCHCORE "${_launchcore_cache}")
endif()
FetchContent_Declare(
    sedslaunchcore
    GIT_REPOSITORY https://github.com/University-at-Buffalo-SEDS/SEDSLaunchCore.git
    GIT_TAG 543945e794f554992fa5fc14d618431e30c3a11c
    SOURCE_DIR "${_launchcore_cache}"
    GIT_SHALLOW FALSE
)
FetchContent_GetProperties(sedslaunchcore)
if(NOT sedslaunchcore_POPULATED)
    FetchContent_Populate(sedslaunchcore)
endif()
# build.py and the tools read this to find LaunchCore (signing keys, mkdelta).
set(SEDS_LAUNCHCORE_SOURCE_DIR "${sedslaunchcore_SOURCE_DIR}" CACHE INTERNAL "LaunchCore source in use")

include(cmake/launchcore_strict_api.cmake)
launchcore_require_strict_api("${sedslaunchcore_SOURCE_DIR}")
include("${sedslaunchcore_SOURCE_DIR}/cmake/launchcore_stm32.cmake")
include("${sedslaunchcore_SOURCE_DIR}/cmake/launchcore_crypto.cmake")

# LaunchCore 3.0 security model (docs/security_model.md in LaunchCore).
#   ON  (flight): the bootloader verifies an Ed25519 signature on every image it
#       installs or boots, on every provisioning record and bootloader bundle,
#       and trusts only LAUNCHCORE_SIGNING_PUBLIC_KEYS (the team key,
#       keys/seds-signing.pub). build.py signs the packaged image.
#   OFF (bench): the bootloader checks no signatures and runs signed (flight)
#       and unsigned images alike; images are packaged with --no-sign.
# Bootloader and application must agree, so this is one switch for both.
option(LAUNCHCORE_SIGNING "Signing bootloader (OFF: no-sign bench bootloader)" ON)
set(LAUNCHCORE_SIGNING_PUBLIC_KEYS "${CMAKE_SOURCE_DIR}/keys/seds-signing.pub" CACHE STRING
    "Public keys (.pub, newest first) the signing bootloader trusts; the team key unless a test overrides it")
set(LAUNCHCORE_ED25519_BACKEND "monocypher" CACHE STRING
    "Ed25519 verifier of the signing bootloader: monocypher (fast) or compact (small, ~0.6 s per check)")
set_property(CACHE LAUNCHCORE_ED25519_BACKEND PROPERTY STRINGS monocypher compact)
option(LAUNCHCORE_SIGNING_TEST_KEY
    "Simulator builds: trust a throwaway key created in the build tree instead of the team key" OFF)
if(LAUNCHCORE_SIGNING)
    set(LAUNCHCORE_SIGNING_VALUE 1)
    set(LAUNCHCORE_TRUSTED_KEYS ${LAUNCHCORE_SIGNING_PUBLIC_KEYS})
    if(LAUNCHCORE_SIGNING_TEST_KEY)
        if(NOT SEDS_FIRMWARE_SIM_TEST)
            message(FATAL_ERROR "LAUNCHCORE_SIGNING_TEST_KEY is for simulator builds only "
                                "(SEDS_FIRMWARE_SIM_TEST=ON)")
        endif()
        execute_process(
            COMMAND "${Python3_EXECUTABLE}" "${CMAKE_SOURCE_DIR}/cmake/launchcore_signing.py"
                    make-test-key --launchcore "${sedslaunchcore_SOURCE_DIR}"
                    --build-dir "${CMAKE_BINARY_DIR}"
            OUTPUT_VARIABLE LAUNCHCORE_TEST_PUBLIC_KEY
            OUTPUT_STRIP_TRAILING_WHITESPACE
            RESULT_VARIABLE LAUNCHCORE_TEST_KEY_RESULT)
        if(NOT LAUNCHCORE_TEST_KEY_RESULT EQUAL 0)
            message(FATAL_ERROR "Could not create the simulator test signing key")
        endif()
        set(LAUNCHCORE_TRUSTED_KEYS "${LAUNCHCORE_TEST_PUBLIC_KEY}")
    endif()
    foreach(LAUNCHCORE_KEY IN LISTS LAUNCHCORE_TRUSTED_KEYS)
        if(NOT LAUNCHCORE_KEY STREQUAL "${CMAKE_SOURCE_DIR}/keys/seds-signing.pub")
            message(STATUS "LaunchCore: the bootloader trusts ${LAUNCHCORE_KEY}, NOT the team key "
                           "keys/seds-signing.pub (test/simulator build; never flash it on a vehicle)")
        endif()
    endforeach()
else()
    set(LAUNCHCORE_SIGNING_VALUE 0)
    launchcore_report_no_sign("ActuationBoardBootloader")
endif()

# Hashing hardware (LaunchCore migration step 7): the G4 CRC unit computes the
# image CRC-32 in the bootloader. The G4 has no HASH
# peripheral, so SHA-256 stays in software.
launchcore_select_crc32_backend(OUT LAUNCHCORE_CRC32_BACKEND_USED
    FAMILY STM32G4
    INCLUDE_DIRS "${CMAKE_SOURCE_DIR}/Drivers/CMSIS/Device/ST/STM32G4xx/Include"
                 "${CMAKE_SOURCE_DIR}/Drivers/CMSIS/Include"
    DEFINITIONS STM32G491xx
    SOURCE_VAR LAUNCHCORE_CRC32_SOURCE)
# Both scripts come from Bootloader/board_config.h. The first 128 bytes of SRAM
# (0x20000000) are the LaunchCore boot-info block (docs/boot_info.md): a
# NOLOAD region of their own in the application script, and outside the
# bootloader's RAM (data, bss and stack) in the bootloader script. The
# bootloader writes the block at that address (LAUNCHCORE_BOOT_INFO_ADDR in
# Bootloader/launchcore_config.h); the application reads it at start-up.
launchcore_generate_slot_linker_scripts(
    BSP_CONFIG "${CMAKE_SOURCE_DIR}/Bootloader/board_config.h"
    LAYOUT_PREFIX ACTUATOR
    OUTPUT_DIRECTORY "${CMAKE_CURRENT_BINARY_DIR}/launchcore-linker"
    SLOTS A
    BOOT_INFO_REGION FIRMWARE_RAM
    BOOT_INFO_SIZE 128
    OUT_APPLICATION_SCRIPTS LAUNCHCORE_APPLICATION_LINKERS
    OUT_BOOTLOADER_SCRIPT LAUNCHCORE_BOOTLOADER_LINKER)
set(LAUNCHCORE_APPLICATION_LINKER "${LAUNCHCORE_APPLICATION_LINKERS_A}")

# Create an executable object type
add_executable(${CMAKE_PROJECT_NAME})
include(cmake/packet_store.cmake)
option(SEDSNET_COMPACT_PACKET_STORE "Use bounded SEDSnet packet stores" ON)
include(cmake/tlsf_allocator.cmake)
target_compile_definitions(${CMAKE_PROJECT_NAME} PRIVATE
    USER_VECT_TAB_ADDRESS VECT_TAB_OFFSET=0x00008200U
    FIRMWARE_USB_DEBUG_ENABLED=$<IF:$<CONFIG:Debug>,1,0>)
target_link_options(${CMAKE_PROJECT_NAME} PRIVATE
    -T "${LAUNCHCORE_APPLICATION_LINKER}"
    # The slot script has no PHDRS, so ld puts .text and the writable-flagged
    # .init_array/.fini_array into one flash segment marked read-write-execute
    # and warns; the old script labelled the same segment RX. The image bytes
    # are the same.
    -Wl,--no-warn-rwx-segments
)
# LaunchCore leaves only 472 KiB for the packaged application. Keep C sources
# size-optimized in Debug too (debug symbols remain available).
target_compile_options(${CMAKE_PROJECT_NAME} PRIVATE -Os)

# Add STM32CubeMX generated sources
add_subdirectory(cmake/stm32cubemx)
# Use the scheduler's built-in idle wait; peripheral clocks stay running.
# The Cortex-M4 assembly does not include tx_user.h, so set this on ThreadX.
target_compile_definitions(ThreadX PRIVATE TX_ENABLE_WFI)
target_compile_definitions(STM32_Drivers PRIVATE
    USER_VECT_TAB_ADDRESS VECT_TAB_OFFSET=0x00008200U)

# Link directories setup
target_link_directories(${CMAKE_PROJECT_NAME} PRIVATE
    # Add user defined library search paths
)

# Add sources to executable
target_sources(${CMAKE_PROJECT_NAME} PRIVATE
    # Add user sources here
    ${CMAKE_CURRENT_SOURCE_DIR}/Core/Src/can_bus.c
    ${CMAKE_CURRENT_SOURCE_DIR}/Core/Src/can_tx_queue.c
    "$<$<BOOL:${ENABLE_TELEMETRY}>:${CMAKE_CURRENT_SOURCE_DIR}/Core/Src/telemetry_thread.c>"
    "$<$<BOOL:${ENABLE_TELEMETRY}>:${CMAKE_CURRENT_SOURCE_DIR}/Core/Src/telemetry.c>"
    "$<$<BOOL:${ENABLE_TELEMETRY}>:${CMAKE_CURRENT_SOURCE_DIR}/Core/Src/board_crc32.c>"
    ${CMAKE_CURRENT_SOURCE_DIR}/Core/Src/telemetry_event_clock.c
    "$<$<BOOL:${ENABLE_TELEMETRY}>:${CMAKE_CURRENT_SOURCE_DIR}/Core/Src/telemetry_hooks.c>"
    ${CMAKE_CURRENT_SOURCE_DIR}/Core/Src/thread_comm.c
    ${CMAKE_CURRENT_SOURCE_DIR}/Core/Src/fill_motion.c
    ${CMAKE_CURRENT_SOURCE_DIR}/Core/Src/fill_motion_status.c
    ${CMAKE_CURRENT_SOURCE_DIR}/Core/Src/fill_bridge.c
    ${CMAKE_CURRENT_SOURCE_DIR}/Core/Src/fill_settings.c
    ${CMAKE_CURRENT_SOURCE_DIR}/Core/Src/main_task.c
    ${CMAKE_CURRENT_SOURCE_DIR}/Core/Src/safety_task.c
    "$<$<BOOL:${ENABLE_TELEMETRY}>:${CMAKE_CURRENT_SOURCE_DIR}/Core/Src/ota_stream.c>"
    ${CMAKE_CURRENT_SOURCE_DIR}/Core/Src/flight_state_cache.c
    ${CMAKE_CURRENT_SOURCE_DIR}/Core/Src/pad_compact.c
    ${CMAKE_CURRENT_SOURCE_DIR}/Core/Src/persistent_store.c
    ${CMAKE_CURRENT_SOURCE_DIR}/Drivers/spark_stuff/igniter_driver.c
    ${CMAKE_CURRENT_SOURCE_DIR}/Drivers/sol_stuff/solenoid_driver.c
    ${CMAKE_CURRENT_SOURCE_DIR}/Drivers/stepper_stuff/stepper_driver.c
)

# The application keeps the software CRC-32: it checks only metadata and
# persistent records, and LaunchCore's CRC-unit backend masks interrupts while
# it borrows the unit board_crc32.c uses for SEDSnet frames.
set(LAUNCHCORE_APP_RUNTIME_SOURCES
    "${LAUNCHCORE_CRC32_SOFTWARE_SOURCE}"
    "${sedslaunchcore_SOURCE_DIR}/bootloader/src/metadata.c"
    "${sedslaunchcore_SOURCE_DIR}/bootloader/src/persist.c"
    "${sedslaunchcore_SOURCE_DIR}/update_lib/src/delta_update.c"
    "${sedslaunchcore_SOURCE_DIR}/update_lib/src/confirm_boot.c"
    "${sedslaunchcore_SOURCE_DIR}/update_lib/src/update_status.c"
    # Reads the bootloader's boot-info block (Core/Src/board_boot_info.c).
    "${sedslaunchcore_SOURCE_DIR}/update_lib/src/boot_info_read.c"
    "${CMAKE_SOURCE_DIR}/Core/Src/board_boot_info.c"
    "${CMAKE_SOURCE_DIR}/Core/Src/launchcore_delta_format.c"
    "${sedslaunchcore_SOURCE_DIR}/bootloader/src/storage.c"
    "${CMAKE_SOURCE_DIR}/Bootloader/storage_internal_flash.c")
target_sources(${CMAKE_PROJECT_NAME} PRIVATE ${LAUNCHCORE_APP_RUNTIME_SOURCES})
# The bootloader's LaunchCore options (Bootloader/launchcore_config.h) also
# apply to the LaunchCore sources built into the application.
target_compile_definitions(${CMAKE_PROJECT_NAME} PRIVATE LAUNCHCORE_SIGNING=${LAUNCHCORE_SIGNING_VALUE}
    LAUNCHCORE_CONFIG_FILE="launchcore_config.h")
target_include_directories(${CMAKE_PROJECT_NAME} PRIVATE
    "${CMAKE_SOURCE_DIR}/Bootloader"
    "${sedslaunchcore_SOURCE_DIR}/bootloader/include"
    "${sedslaunchcore_SOURCE_DIR}/update_lib/include")

# Add include paths
target_include_directories(${CMAKE_PROJECT_NAME} PRIVATE
    # Add user defined include paths
    ${CMAKE_CURRENT_SOURCE_DIR}/Drivers/spark_stuff
    ${CMAKE_CURRENT_SOURCE_DIR}/Drivers/sol_stuff
    ${CMAKE_CURRENT_SOURCE_DIR}/Drivers/stepper_stuff
)

# Add project symbols (macros)
target_compile_definitions(${CMAKE_PROJECT_NAME} PRIVATE
    # Add user defined symbols
)

# Remove wrong libob.a library dependency when using cpp files
list(REMOVE_ITEM CMAKE_C_IMPLICIT_LINK_LIBRARIES ob)

# Add linked libraries
target_link_libraries(${CMAKE_PROJECT_NAME}
    stm32cubemx

    # Add user defined libraries
)

if(ENABLE_TELEMETRY)
# SEDSNet v4 runtime-schema networking. FetchContent copies the board-owned
# schema into the crate before Cargo runs because embedded/no_std builds bundle
# that file instead of opening a filesystem path at runtime.
set(SEDSNET_SCHEMA_FILE "${CMAKE_SOURCE_DIR}/config/sedsnet.json")
set_property(DIRECTORY APPEND PROPERTY CMAKE_CONFIGURE_DEPENDS "${SEDSNET_SCHEMA_FILE}")
set(SEDSNET_DEVICE_IDENTIFIER "AB" CACHE STRING "" FORCE)
set(SEDSNET_MAX_STACK_PAYLOAD "128" CACHE STRING "" FORCE)
set(SEDSNET_MAX_QUEUE_BUDGET "8192" CACHE STRING
    "Bounded reliable/discovery history shared with the network peer" FORCE)
set(SEDSNET_MAX_RECENT_RX_IDS "16" CACHE STRING "" FORCE)
# SEDSnet 10 per-source anti-replay window for a leaf board's sources
# (256: about 32 frames/s per source for 6 s, 72 B per source).
set(SEDSNET_ENV_RX_REPLAY_WINDOW "256" CACHE STRING "" FORCE)
# Fixed-capacity RX/TX queues (grow step 1.0): 512 bytes held only a handful
# of entries, so a station status query's reply plus its end-to-end receipt
# could find the TX queue full of entries it may not displace, and the receipt was
# refused ("priority queue saturated"); the station then retried that query
# until it exhausted. 2048 bytes matches the Valve and Gateway boards and costs
# about 3 KB of the SEDSnet pool, whose low water stays above 6 KB in the
# full-bay simulation.
set(SEDSNET_ENV_STARTING_QUEUE_SIZE "2048" CACHE STRING
    "Hold a reply and its receipt during station query bursts" FORCE)
set(SEDSNET_ENV_QUEUE_GROW_STEP "1.0" CACHE STRING "" FORCE)
set(SEDSNET_ENV_PAYLOAD_COMPRESS_THRESHOLD "30" CACHE STRING "" FORCE)
include("${CMAKE_SOURCE_DIR}/cmake/sedsnet_profile.cmake")
set(SEDSNET_TARGET "thumbv7em-none-eabihf" CACHE STRING "" FORCE)
# The firmware links only SEDSnet's C static archive. Also building the rlib
# makes Cargo skip the release-embedded LTO, which costs 24-47 KB of flash.
set(SEDSNET_CRATE_TYPE "staticlib" CACHE STRING "C-only embedded SDK artifact" FORCE)
# Generic ARMv7E-M + single-precision FPU code generation (the target default).
# Naming a CPU gives SEDSnet functions target attributes the precompiled core
# library lacks, so LTO cannot drop the panic messages, locations and core::fmt
# code behind them (about 16 KB of flash). FORCE migrates cached flags.
set(SEDSNET_ENV_RUSTFLAGS "" CACHE STRING
    "Rust code generation flags for the STM32G4 Cortex-M4" FORCE)
# SEDSnet compresses only at zstd level 1, without long-distance matching or a
# target block size. Let the SDK leave that unreachable zstd code out; frames
# are byte-identical. SDKs older than 6.0.2 ignore the setting.
set(SEDSNET_ZSTD_LEAN ON CACHE BOOL
    "Omit zstd LDM/target-block-size code SEDSnet never uses" FORCE)
# The SDK compiles zstd as fat LTO objects with this firmware's GCC. The
# release link has no -flto, but GCC's linker plugin still optimises those
# objects together at link time; frames are unchanged. SDKs older than 6.0.2
# ignore the setting.
set(SEDSNET_ZSTD_LTO ON CACHE BOOL
    "Compile SEDSnet's zstd for link-time optimisation" FORCE)
# SEDSnet 11 delta batching stays off on this board: the SDK is built
# without it and the runtime tuning sets batch_max_delay_ms = 0, so every
# frame leaves at once, as with SEDSnet 10.
set(SEDSNET_BATCH_DELTA OFF CACHE BOOL "Keep SEDSnet delta batching out" FORCE)
set(SEDSNET_BATCH_ZSTD OFF CACHE BOOL "Keep SEDSnet zstd batches out" FORCE)
set(SEDSNET_EMBEDDED_BUILD ON CACHE BOOL "" FORCE)
# SEDSnet 9 multipath scheduling learns each side's one-way latency, drain
# rate, loss and RX liveness (about 3.5 KB of flash). The sides' links are
# also declared (seds_router_set_side_link_estimate) where they are created.
set(SEDSNET_PATH_ESTIMATION ON CACHE BOOL
    "Measure link latency/rate/loss/liveness for SEDSnet multipath scheduling" FORCE)
# No packet FEC on this CAN-only board (the embedded default): the CAN link
# rarely loses frames. Repairs a peer sends are dropped.
set(SEDSNET_FEC OFF CACHE BOOL "" FORCE)
set(SEDSNET_FEC_XOR OFF CACHE BOOL "" FORCE)
set(SEDSNET_FEC_DECODE_XOR OFF CACHE BOOL "" FORCE)
set(SEDSNET_ENABLE_CRYPTOGRAPHY OFF CACHE BOOL
    "Preserve the current unencrypted CAN deployment and reduce flash/RAM use" FORCE)

include("${CMAKE_SOURCE_DIR}/cmake/sedsnet_source.cmake")

if(SEDSNET_COMPACT_PACKET_STORE AND NOT EXISTS "${SEDSNET_DIR}/src/packet_store.rs")
    message(FATAL_ERROR "Selected SEDSnet lacks the packet arena; fetch dev or supply a current dev checkout")
endif()

FetchContent_Declare(
    sedsnet
    GIT_REPOSITORY https://github.com/Rylan-Meilutis/SEDSnet.git
    GIT_TAG ${SEDSNET_GIT_REF}
    GIT_SHALLOW FALSE
    PATCH_COMMAND ${CMAKE_COMMAND}
                  -DSEDSNET_SOURCE_DIR=<SOURCE_DIR>
                  -DSEDSNET_SCHEMA_FILE=${SEDSNET_SCHEMA_FILE}
                  -DSEDSNET_CRC32_DIR=${CMAKE_SOURCE_DIR}/third_party/embedded-crc32fast
                  -P ${CMAKE_SOURCE_DIR}/cmake/prepare_sedsnet.cmake
)
FetchContent_MakeAvailable(sedsnet)
configure_file("${SEDSNET_SCHEMA_FILE}"
               "${sedsnet_SOURCE_DIR}/telemetry_config.json" COPYONLY)
# build.rs reads the schema and SEDSNET_* settings; touching it makes Cargo
# rerun it and rebuild SEDSnet. Only when those inputs (or the selected
# source) changed since this build directory last built it, not every configure.
file(SHA256 "${SEDSNET_SCHEMA_FILE}" _sedsnet_schema_sha)
get_cmake_property(_sedsnet_all_vars VARIABLES)
set(_sedsnet_inputs "${sedsnet_SOURCE_DIR}|${_sedsnet_schema_sha}")
foreach(_v IN LISTS _sedsnet_all_vars)
    if(_v MATCHES "^SEDSNET_" AND NOT _v STREQUAL "SEDSNET_DIR")
        string(APPEND _sedsnet_inputs "|${_v}=${${_v}}")
    endif()
endforeach()
string(SHA256 _sedsnet_inputs_sha "${_sedsnet_inputs}")
set(_sedsnet_stamp "${CMAKE_BINARY_DIR}/sedsnet-inputs.sha256")
set(_sedsnet_stamp_old "")
if(EXISTS "${_sedsnet_stamp}")
    file(READ "${_sedsnet_stamp}" _sedsnet_stamp_old)
endif()
if(NOT _sedsnet_stamp_old STREQUAL _sedsnet_inputs_sha)
    file(TOUCH "${sedsnet_SOURCE_DIR}/build.rs")
    file(WRITE "${_sedsnet_stamp}" "${_sedsnet_inputs_sha}")
endif()
target_link_libraries(${CMAKE_PROJECT_NAME} sedsnet::sedsnet)
add_dependencies(${CMAKE_PROJECT_NAME} sedsnet_build)
endif()
set(TELEMETRY_TIMESYNC_MASTER_PRIO "-1" CACHE STRING "Timesync source priority. Values < 0 make this board a consumer; values >= 0 make it a source with that priority." FORCE)

# LaunchCore bootloader. The board port is kept in this repository while the
# bootloader implementation and image tools come from the fetched upstream.
set(LAUNCHCORE_CORE_SOURCES
    app_install.c
    boot_select.c
    bootloader_update.c
    bundle.c
    delta.c
    image_validate.c
    metadata.c
    persist.c
    provision.c
    provision_install.c
    recovery_install.c
    sha256.c
    signing_auth.c
    signing_policy.c
)
list(TRANSFORM LAUNCHCORE_CORE_SOURCES
     PREPEND "${sedslaunchcore_SOURCE_DIR}/bootloader/src/")

# The bootloader's thermal protection needs LaunchCore's STM32G4 driver
# (added in LaunchCore 3.4.0; the pin is 4.2.0).
set(ACTUATOR_G4_THERMAL_SOURCE
    "${sedslaunchcore_SOURCE_DIR}/bootloader/drivers/stm32g4/stm32g4_thermal.c")
if(NOT EXISTS "${ACTUATOR_G4_THERMAL_SOURCE}")
    message(FATAL_ERROR "LaunchCore at ${sedslaunchcore_SOURCE_DIR} has no STM32G4 thermal driver "
        "(bootloader/drivers/stm32g4/stm32g4_thermal.c): the actuator board bootloader needs a newer LaunchCore")
endif()

add_executable(ActuationBoardBootloader
    ${LAUNCHCORE_CORE_SOURCES}
    "${LAUNCHCORE_CRC32_SOURCE}"
    "${sedslaunchcore_SOURCE_DIR}/bootloader/src/main.c"
    "${sedslaunchcore_SOURCE_DIR}/bootloader/src/boot_jump.c"
    # HAL_GetTick() (Bootloader/platform.c): a real millisecond clock.
    "${sedslaunchcore_SOURCE_DIR}/bootloader/drivers/cortex_m/dwt_tick.c"
    "${CMAKE_SOURCE_DIR}/Bootloader/platform.c"
    "${sedslaunchcore_SOURCE_DIR}/bootloader/src/recovery.c"
    "${sedslaunchcore_SOURCE_DIR}/bootloader/src/recovery_lcrp.c"
    "${CMAKE_SOURCE_DIR}/Bootloader/recovery_transport.c"
    "${sedslaunchcore_SOURCE_DIR}/bootloader/src/storage.c"
    "${CMAKE_SOURCE_DIR}/Bootloader/storage_internal_flash.c"
    # Thermal protection (Bootloader/launchcore_config.h, LaunchCore docs/thermal.md).
    "${sedslaunchcore_SOURCE_DIR}/bootloader/src/thermal.c"
    "${sedslaunchcore_SOURCE_DIR}/bootloader/src/thermal_boot.c"
    "${ACTUATOR_G4_THERMAL_SOURCE}"
    # Boot-info handoff to the application (LaunchCore docs/boot_info.md).
    "${sedslaunchcore_SOURCE_DIR}/bootloader/src/boot_info.c"
    "${CMAKE_SOURCE_DIR}/Core/Src/system_stm32g4xx.c"
    "${CMAKE_SOURCE_DIR}/Drivers/STM32G4xx_HAL_Driver/Src/stm32g4xx_hal_flash.c"
    "${CMAKE_SOURCE_DIR}/Drivers/STM32G4xx_HAL_Driver/Src/stm32g4xx_hal_flash_ex.c"
    "${CMAKE_SOURCE_DIR}/startup_stm32g491xx.s"
)
target_include_directories(ActuationBoardBootloader PRIVATE
    "${CMAKE_SOURCE_DIR}/Bootloader"
    "${CMAKE_SOURCE_DIR}/Core/Inc"
    "${CMAKE_SOURCE_DIR}/Drivers/CMSIS/Include"
    "${CMAKE_SOURCE_DIR}/Drivers/CMSIS/Device/ST/STM32G4xx/Include"
    "${CMAKE_SOURCE_DIR}/Drivers/STM32G4xx_HAL_Driver/Inc"
    "${sedslaunchcore_SOURCE_DIR}/bootloader/include"
)
# Recovery: LaunchCore's LCRP core over the board's UART4 transport. Board
# options live in Bootloader/launchcore_config.h.
option(ACTUATOR_RECOVERY_LISTEN_WINDOW
    "Listen 300 ms on UART4 for a recovery host after every reset (delays every boot)" OFF)
target_compile_definitions(ActuationBoardBootloader PRIVATE
    USE_HAL_DRIVER
    STM32G491xx
    LAUNCHCORE_CONFIG_FILE="launchcore_config.h"
    LAUNCHCORE_STM32G4_HW=1
    ACTUATOR_RECOVERY_LISTEN_WINDOW=$<BOOL:${ACTUATOR_RECOVERY_LISTEN_WINDOW}>
    # The bootloader's storage driver may write the provisioning page.
    ACTUATOR_STORAGE_WRITES_PROVISION=1
)
if(LAUNCHCORE_SIGNING)
    launchcore_enable_signing(TARGET ActuationBoardBootloader
        KEYS ${LAUNCHCORE_TRUSTED_KEYS}
        BACKEND ${LAUNCHCORE_ED25519_BACKEND})
else()
    target_compile_definitions(ActuationBoardBootloader PRIVATE LAUNCHCORE_SIGNING=0)
endif()
target_link_options(ActuationBoardBootloader PRIVATE
    -T "${LAUNCHCORE_BOOTLOADER_LINKER}"
    -Wl,-Map=ActuationBoardBootloader.map
    -Wl,--gc-sections
    -Wl,--print-memory-usage
    # Keep the signing-mode marker ("LAUNCHCORE-SIGNING-ED25519" or
    # "LAUNCHCORE-NO-SIGN-BENCH-BUILD") so `strings` on the binary tells them apart.
    -Wl,--undefined=launchcore_signing_marker
)
target_link_libraries(ActuationBoardBootloader m)

set(LAUNCHCORE_APP_VERSION "1.0.0" CACHE STRING
    "Version stored in the packaged LaunchCore application image")
# Every address below comes from Bootloader/board_config.h, which the linker
# scripts are generated from too.
set(ACTUATOR_BSP_CONFIG "${CMAKE_SOURCE_DIR}/Bootloader/board_config.h")
foreach(ACTUATOR_LAYOUT_NAME IN ITEMS
        LAUNCHCORE_INTERNAL_FLASH_BASE LAUNCHCORE_INTERNAL_FLASH_SIZE LAUNCHCORE_BOOTLOADER_SIZE
        LAUNCHCORE_FLASH_ERASE_SIZE ACTUATOR_SLOT_A_BASE ACTUATOR_SLOT_A_SIZE
        ACTUATOR_VECTOR_TABLE ACTUATOR_DELTA_SIZE ACTUATOR_METADATA0_BASE ACTUATOR_METADATA1_BASE)
    _launchcore_read_layout_define("${ACTUATOR_BSP_CONFIG}" ${ACTUATOR_LAYOUT_NAME} ${ACTUATOR_LAYOUT_NAME})
endforeach()
math(EXPR ACTUATOR_HEADER_SIZE "${ACTUATOR_VECTOR_TABLE} - ${ACTUATOR_SLOT_A_BASE}" OUTPUT_FORMAT HEXADECIMAL)
math(EXPR ACTUATOR_FIRMWARE_CAPACITY "${ACTUATOR_SLOT_A_SIZE} - ${ACTUATOR_HEADER_SIZE}")
math(EXPR ACTUATOR_VECTOR_OFFSET "${ACTUATOR_VECTOR_TABLE} - ${LAUNCHCORE_INTERNAL_FLASH_BASE}")
if(NOT ACTUATOR_VECTOR_OFFSET EQUAL 33280)  # 0x8200
    message(FATAL_ERROR "VECT_TAB_OFFSET (0x00008200U above) must match ACTUATOR_VECTOR_TABLE")
endif()
set(ACTUATOR_APP_BIN "${CMAKE_CURRENT_BINARY_DIR}/${CMAKE_PROJECT_NAME}.bin")
set(ACTUATOR_APP_IMAGE
    "${CMAKE_CURRENT_BINARY_DIR}/${CMAKE_PROJECT_NAME}.launchcore.img")
set(ACTUATOR_BOOTLOADER_BIN
    "${CMAKE_CURRENT_BINARY_DIR}/ActuationBoardBootloader.bin")
set(ACTUATOR_FACTORY_IMAGE
    "${CMAKE_CURRENT_BINARY_DIR}/${CMAKE_PROJECT_NAME}.factory.bin")
# Signing builds package the image unsigned ("not yet signed"); build.py signs
# it with the key tools and rebuilds factory-image, which then picks up the
# signed image. No-sign builds label the image as unsigned on purpose.
if(LAUNCHCORE_SIGNING)
    set(ACTUATOR_IMAGE_SIGN_ARGS)
else()
    set(ACTUATOR_IMAGE_SIGN_ARGS --no-sign)
endif()

add_custom_command(TARGET ${CMAKE_PROJECT_NAME} POST_BUILD
    COMMAND ${CMAKE_OBJCOPY} -O binary $<TARGET_FILE:${CMAKE_PROJECT_NAME}>
            "${ACTUATOR_APP_BIN}"
    COMMAND "${Python3_EXECUTABLE}" "${sedslaunchcore_SOURCE_DIR}/tools/mkimage.py"
            --input "${ACTUATOR_APP_BIN}"
            --output "${ACTUATOR_APP_IMAGE}"
            --elf $<TARGET_FILE:${CMAKE_PROJECT_NAME}>
            --slot-base "${ACTUATOR_SLOT_A_BASE}"
            --vector-table "${ACTUATOR_VECTOR_TABLE}"
            --header-size "${ACTUATOR_HEADER_SIZE}"
            --check-vectors error
            --version "${LAUNCHCORE_APP_VERSION}"
            --xip
            ${ACTUATOR_IMAGE_SIGN_ARGS}
    BYPRODUCTS "${ACTUATOR_APP_BIN}" "${ACTUATOR_APP_IMAGE}"
    VERBATIM
)
add_custom_command(TARGET ActuationBoardBootloader POST_BUILD
    COMMAND ${CMAKE_OBJCOPY} -O binary $<TARGET_FILE:ActuationBoardBootloader>
            "${ACTUATOR_BOOTLOADER_BIN}"
    BYPRODUCTS "${ACTUATOR_BOOTLOADER_BIN}"
    VERBATIM
)
add_custom_command(
    OUTPUT "${ACTUATOR_FACTORY_IMAGE}"
    COMMAND "${Python3_EXECUTABLE}" "${sedslaunchcore_SOURCE_DIR}/tools/mkfactory.py"
            --bootloader "${ACTUATOR_BOOTLOADER_BIN}"
            --bootloader-base "${LAUNCHCORE_INTERNAL_FLASH_BASE}"
            --app "${ACTUATOR_APP_IMAGE}"
            --app-base "${ACTUATOR_SLOT_A_BASE}"
            --metadata-base "${ACTUATOR_METADATA0_BASE}"
            # Both metadata pages in full (metadata1 erased): flashing the
            # factory image clears an older record in either page.
            --metadata1-base "${ACTUATOR_METADATA1_BASE}"
            --metadata-size "${LAUNCHCORE_FLASH_ERASE_SIZE}"
            --output "${ACTUATOR_FACTORY_IMAGE}"
    DEPENDS ${CMAKE_PROJECT_NAME} ActuationBoardBootloader
            "${ACTUATOR_APP_IMAGE}" "${ACTUATOR_BOOTLOADER_BIN}"
    VERBATIM
)
add_custom_target(factory-image ALL DEPENDS "${ACTUATOR_FACTORY_IMAGE}")
launchcore_add_memory_report(
    NAME launchcore-memory-report
    BOOTLOADER_TARGET ActuationBoardBootloader
    APPLICATION_TARGET ${CMAKE_PROJECT_NAME}
    BOOTLOADER_BINARY "${ACTUATOR_BOOTLOADER_BIN}"
    FIRMWARE_BINARY "${ACTUATOR_APP_BIN}"
    BOOTLOADER_CAPACITY "${LAUNCHCORE_BOOTLOADER_SIZE}"
    FIRMWARE_CAPACITY "${ACTUATOR_FIRMWARE_CAPACITY}"
    TOTAL_FLASH_SIZE "${LAUNCHCORE_INTERNAL_FLASH_SIZE}")
add_dependencies(factory-image launchcore-memory-report)

set(LAUNCHCORE_DELTA_BASE_IMAGE "" CACHE FILEPATH
    "Previously installed .launchcore.img used to generate a reversible OTA delta")
if(LAUNCHCORE_DELTA_BASE_IMAGE)
    set(ACTUATOR_DELTA_IMAGE
        "${CMAKE_CURRENT_BINARY_DIR}/${CMAKE_PROJECT_NAME}.launchcore.delta")
    add_custom_command(
        OUTPUT "${ACTUATOR_DELTA_IMAGE}"
        COMMAND "${Python3_EXECUTABLE}" "${sedslaunchcore_SOURCE_DIR}/tools/mkdelta.py"
                --base "${LAUNCHCORE_DELTA_BASE_IMAGE}"
                --target "${ACTUATOR_APP_IMAGE}"
                --output "${ACTUATOR_DELTA_IMAGE}"
                --erase-size "${LAUNCHCORE_FLASH_ERASE_SIZE}"
                --slot-size "${ACTUATOR_SLOT_A_SIZE}"
                --delta-slot-size "${ACTUATOR_DELTA_SIZE}"
        DEPENDS ${CMAKE_PROJECT_NAME} "${LAUNCHCORE_DELTA_BASE_IMAGE}"
        VERBATIM)
    add_custom_target(delta-image DEPENDS "${ACTUATOR_DELTA_IMAGE}")
endif()

# Option defaults to ON

# Print its state for debugging
message(STATUS "Telemetry enabled: ${ENABLE_TELEMETRY}")

# Define or undefine the macro globally
if(ENABLE_TELEMETRY)
    add_compile_definitions(TELEMETRY_ENABLED)
else()
    # Not defined → disabled
endif()

# SEDS CoreLib v0.1.1, pinned by commit (docs/corelib.md). After SEDSnet and
# the TELEMETRY_ENABLED definition, so CoreLib builds with the same flags.
include(cmake/seds_corelib_fetch.cmake)

# Board-owned progress watchdog; deliberately independent of SEDSnet.
option(ENABLE_BOARD_WATCHDOG "Enable independent hardware watchdog with task progress gating" ON)
target_sources(${CMAKE_PROJECT_NAME} PRIVATE ${CMAKE_SOURCE_DIR}/Core/Src/board_watchdog.c)
target_sources(${CMAKE_PROJECT_NAME} PRIVATE "$<$<BOOL:${ENABLE_TELEMETRY}>:${CMAKE_SOURCE_DIR}/Core/Src/board_health.c>")
target_sources(${CMAKE_PROJECT_NAME} PRIVATE "${CMAKE_SOURCE_DIR}/Core/Src/launch_exchange.c")
target_sources(${CMAKE_PROJECT_NAME} PRIVATE "${CMAKE_SOURCE_DIR}/Core/Src/launch_link.c")
target_sources(${CMAKE_PROJECT_NAME} PRIVATE "$<$<BOOL:${ENABLE_TELEMETRY}>:${CMAKE_SOURCE_DIR}/Core/Src/launch_network.c>")
target_compile_definitions(${CMAKE_PROJECT_NAME} PRIVATE BOARD_WATCHDOG_ENABLE=$<BOOL:${ENABLE_BOARD_WATCHDOG}>)

# Retained board-local abort; deliberately outside the generic network stack.
target_sources(${CMAKE_PROJECT_NAME} PRIVATE ${CMAKE_SOURCE_DIR}/Core/Src/board_abort_latch.c)

# Low-rate internal die temperature; no separate telemetry stream.
target_sources(${CMAKE_PROJECT_NAME} PRIVATE ${CMAKE_SOURCE_DIR}/Core/Src/board_temperature.c
    Core/Src/igniter_sense.c)

# Board-owned explicit manual recovery: strict singleton target, primary-source
# validation and verified persistent stale-command floor; SDK remains generic.
target_sources(${CMAKE_PROJECT_NAME} PRIVATE
    ${CMAKE_SOURCE_DIR}/Core/Src/board_recovery_wire.c
    ${CMAKE_SOURCE_DIR}/Core/Src/board_recovery_boot.c
    ${CMAKE_SOURCE_DIR}/Core/Src/board_bootstrap_storage.c
        Core/Src/bootstrap_marker.c
    ${CMAKE_SOURCE_DIR}/Core/Src/board_recovery_floor.c
    "$<$<BOOL:${ENABLE_TELEMETRY}>:${CMAKE_SOURCE_DIR}/Core/Src/board_recovery_transport.c>")
