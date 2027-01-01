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
set(CMAKE_PROJECT_NAME Valve_Board26)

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
# Simulator-only FLIGHT_STATE admission probe (never in release images).
option(FLIGHT_STATE_PROBE "Simulator-only FLIGHT_STATE admission probe" OFF)
if(FLIGHT_STATE_PROBE)
    add_compile_definitions(FLIGHT_STATE_PROBE=1)
endif()

# Bench valve control over the debug probe (tools/valve_swd_ui.py). A RAM
# mailbox only SWD can write; requests go through the normal command path.
option(VALVE_SWD_CONTROL "Bench valve control over SWD (tools/valve_swd_ui.py)" ON)
if(VALVE_SWD_CONTROL)
    add_compile_definitions(VALVE_SWD_CONTROL=1)
endif()

# Create an executable object type
add_executable(${CMAKE_PROJECT_NAME})
include(cmake/packet_store.cmake)
option(SEDSNET_COMPACT_PACKET_STORE "Use bounded SEDSnet packet stores" ON)
include(cmake/tlsf_allocator.cmake)
target_compile_definitions(${CMAKE_PROJECT_NAME} PRIVATE
    USER_VECT_TAB_ADDRESS VECT_TAB_OFFSET=0x00008200U)
target_link_options(${CMAKE_PROJECT_NAME} PRIVATE
    -T "${CMAKE_SOURCE_DIR}/STM32G491XX_FLASH.ld")
# Place input sections by alignment, largest first, so the gaps between
# 4-byte and 2-byte aligned sections disappear (about 350 B of flash). Only
# the order of sections changes: every section keeps its alignment and its
# code, as in FlightComputer26's release link. Application only; the
# bootloader's layout is unchanged.
if(CMAKE_C_COMPILER_ID STREQUAL "GNU")
    target_link_options(${CMAKE_PROJECT_NAME} PRIVATE -Wl,--sort-section=alignment)
endif()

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

# add driver headers to include path
target_include_directories(${CMAKE_PROJECT_NAME} PRIVATE
    # Add user defined include paths
    ${CMAKE_CURRENT_SOURCE_DIR}/Drivers/Servo
    ${CMAKE_CURRENT_SOURCE_DIR}/Drivers/Solenoid
    ${CMAKE_CURRENT_SOURCE_DIR}/Drivers/Pressure
    ${CMAKE_CURRENT_SOURCE_DIR}/Core/Inc/Drivers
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
    ${CMAKE_CURRENT_SOURCE_DIR}/Core/Src/flight_state_cache.c
    ${CMAKE_CURRENT_SOURCE_DIR}/Core/Src/pad_compact.c
    ${CMAKE_CURRENT_SOURCE_DIR}/Core/Src/persistent_store.c
    "$<$<BOOL:${ENABLE_TELEMETRY}>:${CMAKE_CURRENT_SOURCE_DIR}/Core/Src/telemetry_hooks.c>"
    ${CMAKE_CURRENT_SOURCE_DIR}/Core/Src/thread_comm.c
    ${CMAKE_CURRENT_SOURCE_DIR}/Core/Src/main_thread.c
    ${CMAKE_CURRENT_SOURCE_DIR}/Core/Src/data_acq_thread.c
    ${CMAKE_CURRENT_SOURCE_DIR}/Core/Src/valve_sensors.c
    ${CMAKE_CURRENT_SOURCE_DIR}/Core/Src/overpressure.c
    ${CMAKE_CURRENT_SOURCE_DIR}/Core/Src/vent_countdown.c
    ${CMAKE_CURRENT_SOURCE_DIR}/Core/Src/post_launch_vent_rule.c
    "$<$<BOOL:${ENABLE_TELEMETRY}>:${CMAKE_CURRENT_SOURCE_DIR}/Core/Src/pressure_sd.c>"
    ${CMAKE_CURRENT_SOURCE_DIR}/Core/Src/power_i2c_recovery.c
    ${CMAKE_CURRENT_SOURCE_DIR}/Core/Src/safety_thread.c
    ${CMAKE_CURRENT_SOURCE_DIR}/Drivers/Servo/servo_driver.c
    ${CMAKE_CURRENT_SOURCE_DIR}/Drivers/Solenoid/solenoid_driver.c
    ${CMAKE_CURRENT_SOURCE_DIR}/Drivers/Pressure/pressure_transducer_driver.c
    ${CMAKE_CURRENT_SOURCE_DIR}/Core/Src/Drivers/ltc2990.c
)

# Add include paths
target_include_directories(${CMAKE_PROJECT_NAME} PRIVATE
    # Add user defined include paths
    ${CMAKE_CURRENT_SOURCE_DIR}/Drivers/Servo
    ${CMAKE_CURRENT_SOURCE_DIR}/Drivers/Solenoid
    ${CMAKE_CURRENT_SOURCE_DIR}/Drivers/Pressure
    ${CMAKE_CURRENT_SOURCE_DIR}/Core/Inc/Drivers
)

# Add project symbols (macros)
target_compile_definitions(${CMAKE_PROJECT_NAME} PRIVATE
    # Add user defined symbols
    CAN_BUS_RX_RING_DEPTH=48
    CAN_BUS_REASM_SLOTS=3
    CAN_BUS_REASM_MAX_BYTES=1024
    FIRMWARE_USB_DEBUG_ENABLED=$<IF:$<CONFIG:Debug>,1,0>
)

# These are the three console writers. tlsf_board.c includes the vendored allocator.
set_property(SOURCE Core/Src/telemetry.c Core/Src/telemetry_hooks.c Core/Src/tlsf_board.c
    APPEND PROPERTY COMPILE_OPTIONS
    "$<$<CONFIG:Release>:-include>"
    "$<$<CONFIG:Release>:${CMAKE_CURRENT_SOURCE_DIR}/Core/Inc/release_no_printf.h>")

# Remove wrong libob.a library dependency when using cpp files
list(REMOVE_ITEM CMAKE_C_IMPLICIT_LINK_LIBRARIES ob)

# Add linked libraries
target_link_libraries(${CMAKE_PROJECT_NAME}
    stm32cubemx

    # Add user defined libraries
)


# SEDSNet v4
set(SEDSNET_DEVICE_IDENTIFIER "VB" CACHE STRING "" FORCE)
set(SEDSNET_MAX_STACK_PAYLOAD "128" CACHE STRING "" FORCE)
set(SEDSNET_MAX_QUEUE_BUDGET "8192" CACHE STRING
    "Bound transient packet storage to fit the Valve board pool" FORCE)
# SEDSnet 12.0 refuses any SEDSNET_FAIR_ADMISSION definition (fair admission
# is gone; every build drops by the same keep-rank order). Drop the entry
# older build directories cached so they configure without a clean.
unset(SEDSNET_FAIR_ADMISSION CACHE)
set(SEDSNET_MAX_RECENT_RX_IDS "16" CACHE STRING "" FORCE)
# SEDSnet 10 per-source anti-replay window for a leaf board's sources
# (256: about 32 frames/s per source for 6 s, 72 B per source).
set(SEDSNET_ENV_RX_REPLAY_WINDOW "256" CACHE STRING "" FORCE)
set(SEDSNET_ENV_RELIABLE_MAX_PENDING "8" CACHE STRING "" FORCE)
set(SEDSNET_ENV_RELIABLE_MAX_RETURN_ROUTES "8" CACHE STRING "" FORCE)
set(SEDSNET_ENV_RELIABLE_MAX_END_TO_END_PENDING "8" CACHE STRING "" FORCE)
set(SEDSNET_ENV_RELIABLE_MAX_END_TO_END_ACK_CACHE "8" CACHE STRING "" FORCE)
set(SEDSNET_ENV_STARTING_QUEUE_SIZE "2048" CACHE STRING
    "Fit concurrent power, pressure and protected log reports within the queue budget" FORCE)
set(SEDSNET_ENV_QUEUE_GROW_STEP "1.0" CACHE STRING "" FORCE)
set(SEDSNET_ENV_PAYLOAD_COMPRESS_THRESHOLD "30" CACHE STRING "" FORCE)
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
if(ENABLE_TELEMETRY)
    include(cmake/sedsnet_fetch.cmake)
    # Transmit compression is off (telemetry.c), so SEDSnet's ZSTD_compress
    # call goes to a stub and the zstd compressor (about 28 KB) drops out.
    # See Core/Src/zstd_compress_off.c. The link fails if any compressor
    # symbol is still in the ELF (cmake/check_no_zstd_compressor.py).
    target_sources(${CMAKE_PROJECT_NAME} PRIVATE
        ${CMAKE_SOURCE_DIR}/Core/Src/zstd_compress_off.c)
    target_link_options(${CMAKE_PROJECT_NAME} PRIVATE -Wl,--wrap=ZSTD_compress)
    string(REGEX REPLACE "objcopy$" "nm" _vb_nm "${CMAKE_OBJCOPY}")
    add_custom_command(TARGET ${CMAKE_PROJECT_NAME} POST_BUILD
        COMMAND "${Python3_EXECUTABLE}"
                "${CMAKE_SOURCE_DIR}/cmake/check_no_zstd_compressor.py"
                "${_vb_nm}" $<TARGET_FILE:${CMAKE_PROJECT_NAME}>
        VERBATIM)
endif()

# Option defaults to ON
set(TELEMETRY_TIMESYNC_MASTER_PRIO "-1" CACHE STRING "Timesync source priority. Values < 0 make this board a consumer; values >= 0 make it a source with that priority." FORCE)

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

set(LAUNCHCORE_DEVICE_DEFINE STM32G491xx)
set(LAUNCHCORE_CMSIS_DEVICE_DIR "${CMAKE_SOURCE_DIR}/Drivers/CMSIS/Device/ST/STM32G4xx/Include")
set(LAUNCHCORE_HAL_INCLUDE_DIR "${CMAKE_SOURCE_DIR}/Drivers/STM32G4xx_HAL_Driver/Inc")
set(LAUNCHCORE_SYSTEM_SOURCE "${CMAKE_SOURCE_DIR}/Core/Src/system_stm32g4xx.c")
set(LAUNCHCORE_STARTUP_SOURCE "${CMAKE_SOURCE_DIR}/startup_stm32g491xx.s")
set(LAUNCHCORE_FLASH_SOURCES
    "${CMAKE_SOURCE_DIR}/Drivers/STM32G4xx_HAL_Driver/Src/stm32g4xx_hal_flash.c"
    "${CMAKE_SOURCE_DIR}/Drivers/STM32G4xx_HAL_Driver/Src/stm32g4xx_hal_flash_ex.c")
set(LAUNCHCORE_APP_SLOT_BASE 0x08008000)
set(LAUNCHCORE_APP_VECTOR_TABLE 0x08008200)
set(LAUNCHCORE_METADATA0_BASE 0x0807E000)
set(LAUNCHCORE_DELTA_SIZE 0x00006000)
include(cmake/launchcore_stm32.cmake)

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
target_sources(${CMAKE_PROJECT_NAME} PRIVATE ${CMAKE_SOURCE_DIR}/Core/Src/board_temperature.c)

# The bootloader's boot-info block (LaunchCore docs/boot_info.md): thermal
# report read once at start-up, information only.
target_sources(${CMAKE_PROJECT_NAME} PRIVATE ${CMAKE_SOURCE_DIR}/Core/Src/board_boot_info.c)

# Warning texts without newlib's snprintf (about 1.7 KB of flash).
target_sources(${CMAKE_PROJECT_NAME} PRIVATE ${CMAKE_SOURCE_DIR}/Core/Src/board_text.c)

# Board-owned explicit manual recovery: strict singleton target, primary-source
# validation and verified persistent stale-command floor; SDK remains generic.
target_sources(${CMAKE_PROJECT_NAME} PRIVATE
    ${CMAKE_SOURCE_DIR}/Core/Src/board_recovery_wire.c
    ${CMAKE_SOURCE_DIR}/Core/Src/board_recovery_boot.c
    ${CMAKE_SOURCE_DIR}/Core/Src/board_bootstrap_storage.c
        Core/Src/bootstrap_marker.c
    ${CMAKE_SOURCE_DIR}/Core/Src/board_recovery_floor.c
    "$<$<BOOL:${ENABLE_TELEMETRY}>:${CMAKE_SOURCE_DIR}/Core/Src/board_recovery_transport.c>")
