#pragma once

/* LaunchCore build options for the valve board bootloader (LAUNCHCORE_CONFIG_FILE). */

/* Thermal protection (LaunchCore docs/thermal.md, STM32G4 driver): the
 * bootloader slows the chip from 90 C, holds it at or below 100 C and speeds
 * up again at or below 85 C, with pause steps only (no clock change: HCLK also
 * clocks the UART/FDCAN). At 115 C it powers down: marker in TAMP->BKP23R,
 * Standby, the IWDG restarts it about every 4 s, and it goes straight back
 * down while still at or above 105 C. Boots and installs are never deferred. */
#ifndef LAUNCHCORE_THERMAL
#define LAUNCHCORE_THERMAL 1
#endif
#define LAUNCHCORE_THERMAL_POWER_DOWN 1
#define LAUNCHCORE_THERMAL_CLOCK_STEPS 1u
#define LAUNCHCORE_THERMAL_HOT_DC 900
#define LAUNCHCORE_THERMAL_LIMIT_DC 1000
#define LAUNCHCORE_THERMAL_COOL_DC 850
#define LAUNCHCORE_THERMAL_CRITICAL_DC 1150
#define LAUNCHCORE_THERMAL_RESTART_DC 1050
