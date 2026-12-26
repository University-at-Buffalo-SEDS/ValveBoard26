#include "post_launch_vent_rule.h"

static uint64_t left(uint64_t elapsed, uint64_t wait)
{
    return elapsed >= wait ? 0U : wait - elapsed;
}

static uint64_t later(uint64_t a, uint64_t b) { return a > b ? a : b; }

uint64_t post_launch_vent_remaining_ms(uint64_t since_launch_ms, uint64_t since_start_ms,
                                       uint8_t landed, uint64_t since_landed_ms)
{
    const uint64_t guard = left(since_launch_ms, VENT_BURN_GUARD_MS);
    uint64_t wait = later(left(since_launch_ms, VENT_AFTER_LAUNCH_MS),
                          left(since_start_ms, VENT_AFTER_LINK_LOSS_MS));
    /* Told before Launch or before the countdown started: ignored. */
    if (landed && since_landed_ms <= since_launch_ms && since_landed_ms <= since_start_ms) {
        const uint64_t after_landed = left(since_landed_ms, VENT_AFTER_LANDED_MS);
        if (after_landed < wait) wait = after_landed;
    }
    return later(wait, guard);
}

uint8_t post_launch_vent_due(uint64_t since_launch_ms, uint64_t since_start_ms,
                             uint8_t landed, uint64_t since_landed_ms)
{
    return post_launch_vent_remaining_ms(since_launch_ms, since_start_ms, landed, since_landed_ms) == 0U;
}
