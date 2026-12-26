#pragma once

/* LaunchCore build options for the valve board (LAUNCHCORE_CONFIG_FILE). The
 * bootloader and the application's LaunchCore sources both include it. */

/* Bootloader version (LaunchCore config.h): a bundle carrying a newer one is
 * installed, and the boot-info block reports it. Boards before LaunchCore 4 ran
 * the default, 1. Raise it with every bootloader release. */
/* 2 was LaunchCore 4.0.0; 3 is 4.1.0 (flash ECC handling in the bootloader). */
#define LAUNCHCORE_BOOTLOADER_VERSION 3u

/* One bootloader, no first stage (LaunchCore 4 requires saying so; see
 * docs/two_bootloader_copies.md there). Two copies do not fit: the bootloader
 * is about 24 KiB of the 32 KiB region, a 2 KiB first stage plus two copies
 * would need about 52 KiB, and slot A has no room to give. */
#define LAUNCHCORE_BOOTLOADER_COPIES 0

/* Thermal protection (LaunchCore docs/thermal.md, STM32G4 driver): the
 * bootloader slows the chip from 80 C, holds it at or below 90 C and speeds
 * up again at or below 75 C, with pause steps only (no clock change: HCLK also
 * clocks the UART/FDCAN). At 100 C it powers down: marker in TAMP->BKP23R,
 * Standby, the IWDG restarts it about every 4 s, and it goes straight back
 * down while still at or above 95 C. Boots and installs are never deferred. */
#ifndef LAUNCHCORE_THERMAL
#define LAUNCHCORE_THERMAL 1
#endif
#define LAUNCHCORE_THERMAL_POWER_DOWN 1
#define LAUNCHCORE_THERMAL_CLOCK_STEPS 1u
#define LAUNCHCORE_THERMAL_HOT_DC 800
#define LAUNCHCORE_THERMAL_LIMIT_DC 900
#define LAUNCHCORE_THERMAL_COOL_DC 750
#define LAUNCHCORE_THERMAL_CRITICAL_DC 1000
#define LAUNCHCORE_THERMAL_RESTART_DC 950

/* Boot-info handoff (LaunchCore docs/boot_info.md), version 1.1 with the
 * thermal fields: written just before the jump into the 128 bytes at the
 * start of SRAM (0x20000000) that both linker scripts reserve as
 * LAUNCHCORE_BOOT_INFO (__launchcore_boot_info_start). The application reads
 * it at start-up (Core/Src/board_boot_info.c). */
#define LAUNCHCORE_BOOT_INFO_ENABLE 1
#define LAUNCHCORE_BOOT_INFO_THERMAL_FIELDS 1
