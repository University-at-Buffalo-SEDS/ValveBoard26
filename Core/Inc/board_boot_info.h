#ifndef BOARD_BOOT_INFO_H
#define BOARD_BOOT_INFO_H
#include <stddef.h>
#include <stdint.h>

/* The bootloader's boot-info block (LaunchCore docs/boot_info.md, version 1.1)
 * as this board keeps it: read once at start-up, before anything else runs.
 * Information only: no output, launch, abort, link-loss or watchdog decision
 * reads it. */

/* board_boot_info_t.valid */
#define BOARD_BOOT_INFO_VALID 1u   /* a block with a good CRC was found */
#define BOARD_BOOT_INFO_THERMAL 2u /* it has the 1.1 thermal fields, from a bootloader running thermal protection */

typedef struct {
    uint8_t valid;          /* BOARD_BOOT_INFO_* */
    uint8_t status;         /* launchcore_boot_info_status_t of the read */
    uint8_t thermal_flags;  /* LAUNCHCORE_THERMAL_FLAG_*; 0 unless BOARD_BOOT_INFO_THERMAL */
    uint8_t thermal_step;   /* slow-down step when the bootloader finished */
    uint8_t thermal_steps;  /* steps of the bootloader's model, 0 = not reported */
    int16_t temp_dc;        /* last chip temperature, tenths of a degree C; INT16_MIN = unreadable */
    int16_t max_dc;         /* hottest reading in the bootloader; INT16_MIN = none */
    uint32_t bootloader_version;
    uint32_t reset_reason;  /* RCC->CSR as the bootloader read it */
} board_boot_info_t;

/* Validate `capacity` bytes at `src` with LaunchCore's reader and keep the
 * fields above. Anything wrong (cold RAM, debugger load, CRC) leaves
 * "nothing known": valid 0, temperatures INT16_MIN. */
void board_boot_info_parse(const void *src, size_t capacity, board_boot_info_t *out);
/* main(): read the block the linker scripts reserve (LAUNCHCORE_BOOT_INFO).
 * No waits, no peripherals. */
void board_boot_info_capture(void);
/* What board_boot_info_capture() found. */
const board_boot_info_t *board_boot_info(void);

/* 1 when the bootloader reports a restart after a thermal power-down, or a
 * chip at or above its slow-down point: the one boot warning is due. */
uint8_t board_boot_info_warning_due(const board_boot_info_t *info);
/* The warning text, e.g. "Valve Board restarted after a thermal power-down:
 * bootloader saw 96.4 C, hottest 101.0 C, slow-down step 0 of 4". Always
 * NUL-terminated; returns the length written. */
size_t board_boot_info_format_warning(const board_boot_info_t *info, const char *board,
                                      char *text, size_t size);

#define BOARD_BOOT_INFO_TEXT_MAX 128u
#endif
