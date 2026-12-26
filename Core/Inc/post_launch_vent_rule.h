#ifndef POST_LAUNCH_VENT_RULE_H
#define POST_LAUNCH_VENT_RULE_H
#include <stdint.h>

/* When the post-Launch auto-vent fires. Portable core: plain inputs, no RTOS,
 * HAL, SDK or board state, so another valve board (for example the planned
 * CAN one) can take this file pair as it is.
 *
 * The vent is due at whichever comes first:
 *  - VENT_AFTER_LAUNCH_MS (4 minutes) after Launch, and at least
 *    VENT_AFTER_LINK_LOSS_MS after the countdown started (its trigger, or the
 *    last operator valve command: the operator always gets the full time), or
 *  - VENT_AFTER_LANDED_MS (5 s) after the board was told the vehicle has
 *    Landed. Landed counts only if it was told after Launch and after the
 *    countdown started (so not before the last operator valve command).
 * Never before VENT_BURN_GUARD_MS after Launch, whatever the inputs: a wrong
 * Landed cannot vent during the burn.
 *
 * All inputs are durations on one monotonic clock, in ms. */
#define VENT_AFTER_LAUNCH_MS 240000U
#define VENT_AFTER_LANDED_MS 5000U
#define VENT_BURN_GUARD_MS 60000U
#define VENT_AFTER_LINK_LOSS_MS 150000U

/* since_launch_ms: time since Launch.
 * since_start_ms: time since the countdown started.
 * landed: the board has been told Landed; since_landed_ms: time since then.
 * Returns 1 when the vent is due now. */
uint8_t post_launch_vent_due(uint64_t since_launch_ms, uint64_t since_start_ms,
                             uint8_t landed, uint64_t since_landed_ms);
/* Time left until the vent is due with the same inputs (0 when due). */
uint64_t post_launch_vent_remaining_ms(uint64_t since_launch_ms, uint64_t since_start_ms,
                                       uint8_t landed, uint64_t since_landed_ms);
#endif
