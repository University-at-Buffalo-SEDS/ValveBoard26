#include "board_boot_info.h"
#include "launchcore/boot_info.h"
#include "launchcore/thermal.h"
#include <stdio.h>
#include <string.h>

/* Bootloader boot-info (LaunchCore docs/boot_info.md): the bootloader writes
 * it into the 128 no-init bytes at the start of SRAM just before the jump;
 * both linker scripts keep everything else out of them. Read once in main(). */

static board_boot_info_t g_boot_info = {
    .temp_dc = INT16_MIN,
    .max_dc = INT16_MIN,
};

void board_boot_info_parse(const void *src, size_t capacity, board_boot_info_t *out)
{
    launchcore_boot_info_t info;
    memset(out, 0, sizeof(*out));
    out->temp_dc = INT16_MIN;
    out->max_dc = INT16_MIN;
    const launchcore_boot_info_status_t status = launchcore_boot_info_parse(src, capacity, &info);
    out->status = (uint8_t)status;
    if (status != LAUNCHCORE_BOOT_INFO_OK) return;
    out->valid = BOARD_BOOT_INFO_VALID;
    out->bootloader_version = info.bootloader_version;
    out->reset_reason = info.reset_reason;
    /* The 1.1 fields mean something only from a bootloader that ran thermal
     * protection (ACTIVE); a 1.0 block or one without it says nothing. */
    if (!launchcore_boot_info_has_field(&info, LAUNCHCORE_BOOT_INFO_SIZE_V1_1) ||
        (info.thermal_flags & LAUNCHCORE_THERMAL_FLAG_ACTIVE) == 0u) return;
    out->valid |= BOARD_BOOT_INFO_THERMAL;
    out->thermal_flags = info.thermal_flags;
    out->thermal_step = info.thermal_step;
    out->thermal_steps = info.thermal_steps;
    out->temp_dc = info.thermal_temp_dc;
    out->max_dc = info.thermal_max_dc;
}

void board_boot_info_capture(void)
{
    board_boot_info_parse(LAUNCHCORE_BOOT_INFO_LOCATION, LAUNCHCORE_BOOT_INFO_REGION_SIZE, &g_boot_info);
}

const board_boot_info_t *board_boot_info(void) { return &g_boot_info; }

uint8_t board_boot_info_warning_due(const board_boot_info_t *info)
{
    return info != NULL && (info->valid & BOARD_BOOT_INFO_THERMAL) != 0u &&
        (info->thermal_flags & (LAUNCHCORE_THERMAL_FLAG_AFTER_SHUTDOWN | LAUNCHCORE_THERMAL_FLAG_HOT)) != 0u;
}

/* "96.4 C" or "unreadable", without floating-point formatting. */
static void format_dc(char *text, size_t size, int16_t dc)
{
    if (dc == INT16_MIN) {
        (void)snprintf(text, size, "unreadable");
        return;
    }
    const int value = dc;
    const int magnitude = value < 0 ? -value : value;
    (void)snprintf(text, size, "%s%d.%d C", value < 0 ? "-" : "", magnitude / 10, magnitude % 10);
}

static size_t clamp(int written, size_t size)
{
    if (written < 0) return 0u;
    return (size_t)written < size ? (size_t)written : size - 1u;
}

size_t board_boot_info_format_warning(const board_boot_info_t *info, const char *board,
                                      char *text, size_t size)
{
    if (text == NULL || size == 0u) return 0u;
    text[0] = '\0';
    if (!board_boot_info_warning_due(info)) return 0u;
    char temp[20], max[20];
    format_dc(temp, sizeof temp, info->temp_dc);
    format_dc(max, sizeof max, info->max_dc);
    const char *what = (info->thermal_flags & LAUNCHCORE_THERMAL_FLAG_AFTER_SHUTDOWN) != 0u ?
        "restarted after a thermal power-down" : "was hot in its bootloader";
    return clamp(snprintf(text, size, "%s %s: bootloader saw %s, hottest %s, slow-down step %u of %u",
                          board != NULL ? board : "Board", what, temp, max,
                          (unsigned)info->thermal_step, (unsigned)info->thermal_steps), size);
}
