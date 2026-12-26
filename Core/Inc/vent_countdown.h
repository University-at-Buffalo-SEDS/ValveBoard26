#ifndef VENT_COUNTDOWN_H
#define VENT_COUNTDOWN_H
#include <stdint.h>
#include "post_launch_vent_rule.h"

/* Post-Launch auto-vent. Pure decision logic: no RTOS, HAL or SDK calls. The
 * main control thread owns one instance and applies the vent through the
 * shared state owner.
 *
 * After an accepted, unaborted Launch the board no longer aborts on link loss
 * and holds Dump and Vent closed, even across a reset. With nobody in control
 * that leaves a pressurized tank for the recovery crew. The countdown runs
 * while the GroundStation link is lost OR the launch continuity wire is
 * broken, and on expiry drives the Abort safe state (Vent open, Dump open,
 * Pilot off) and latches it.
 *
 * Timing, all on the board's own monotonic clock:
 *  - Link lost: no GroundStation heartbeat for VENT_LINK_LOSS_DETECT_MS (5 s;
 *    the pre-Launch heartbeat abort waits 10 s). The countdown starts at the
 *    LAST heartbeat (detection itself happens 5 s in).
 *  - Continuity broken: from the first sample of a break the safety thread
 *    has confirmed (4 consecutive samples, continuity_debounce.h).
 *  - When it fires is post_launch_vent_rule.h: 4 minutes after Launch (and at
 *    least 150 s after the countdown start), or 5 s after the board was told
 *    Landed, whichever comes first; never within 60 s of Launch, so the vent
 *    can never fire during the burn. In flight the umbilical continuity breaks
 *    at liftoff, so the countdown runs from then.
 *  - Landed is the station's FLIGHT_STATE Landed, as this board applied it
 *    (landed_ms: when the control thread first saw it).
 *  - Cancelled only when the heartbeat is present AND continuity is intact,
 *    or by an operator valve command. The deadline of a running countdown is
 *    fixed: a trigger clearing while the other persists keeps counting.
 *  - An operator valve command counts as both a heartbeat and a fresh
 *    continuity detection: if a trigger persists a new full countdown starts
 *    from the command.
 *
 * Reset after Launch: the launch marker survives in TAMP backup registers and
 * so does a small vent marker (Launch elapsed seconds, saturating at 4
 * minutes, and the vented latch). A rebooted board treats boot as its last
 * heartbeat, so with no link it vents at the later of 150 s after boot and 4
 * minutes after Launch, counted from the persisted elapsed time (a lower
 * bound of the real one). A Landed told after the reboot still vents 5 s
 * later. A vented board stays vented across a reset. */
#define VENT_LINK_LOSS_DETECT_MS 5000U
/* Persisted Launch elapsed time saturates here: later values change nothing. */
#define VENT_ELAPSED_MAX_S (VENT_AFTER_LAUNCH_MS / 1000U)
/* Report cadence while counting or vented; changes report at once. */
#define VENT_REPORT_PERIOD_MS 5000U
#define VENT_REPORT_MAX 80U

enum { VENT_CD_IDLE = 0, VENT_CD_COUNTING = 1, VENT_CD_VENTED = 2 };
enum { VENT_CD_LINK = 1U, VENT_CD_CONTINUITY = 2U };

typedef struct {
    uint8_t state;
    uint8_t triggers;      /* Triggers active at the last step. */
    uint8_t launched;      /* Launch latch seen (and not aborted). */
    uint8_t reported;      /* state|triggers<<2 last reported, 0xFF none. */
    uint32_t elapsed_base_s; /* Launch elapsed seconds at base_ms. */
    uint64_t boot_ms;      /* Stands in for the first heartbeat. */
    uint64_t base_ms;
    uint64_t start_ms;     /* Countdown start (trigger or operator command). */
    uint64_t operator_ms;  /* Last operator valve command, 0 none. */
    uint64_t deadline_ms;  /* When the vent is due, as of the last step. */
    uint64_t report_ms;    /* Last successful report. */
    uint64_t attempt_ms;   /* Last attempt. */
} vent_countdown_t;

/* Boot: launched is the retained launch latch without Abort; elapsed_s and
 * vented come from the vent marker (0 when absent or invalid). */
void vent_countdown_boot(vent_countdown_t *v, uint64_t now_ms, uint8_t launched,
                         uint32_t elapsed_s, uint8_t vented);
/* heartbeat_ms: last GroundStation heartbeat, 0 none since boot.
 * continuity_since_ms: first sample of the current break, 0 intact.
 * landed_ms: when the board was first told Landed (still Landed), 0 not. 
 * Returns 1 when the vent is due; the caller applies it and then calls
 * vent_countdown_vented (a refused effect is retried on the next step). */
uint8_t vent_countdown_step(vent_countdown_t *v, uint64_t now_ms, uint8_t launched,
                             uint64_t heartbeat_ms, uint64_t continuity_since_ms,
                             uint64_t landed_ms);
/* The vent effect was applied: latch VENTED. */
void vent_countdown_vented(vent_countdown_t *v, uint64_t now_ms);
/* An applied operator valve command: the operator has control. */
void vent_countdown_operator(vent_countdown_t *v, uint64_t now_ms);
/* A report is owed: a state or trigger change, or the periodic re-announce
 * while counting or vented. report_attempt throttles retries; report_sent
 * records the published state. */
uint8_t vent_countdown_report_due(const vent_countdown_t *v, uint64_t now_ms);
void vent_countdown_report_attempt(vent_countdown_t *v, uint64_t now_ms);
void vent_countdown_report_sent(vent_countdown_t *v, uint64_t now_ms);
uint32_t vent_countdown_remaining_ms(const vent_countdown_t *v, uint64_t now_ms);
/* Launch elapsed seconds to persist, saturated at VENT_ELAPSED_MAX_S. */
uint32_t vent_countdown_elapsed_s(const vent_countdown_t *v, uint64_t now_ms);
/* "Valve Board auto-vent in 145 s: link lost [L145]"; codes L link, K
 * continuity, B both (value: remaining s), V vented (value: trigger mask),
 * X cancelled. */
uint32_t vent_countdown_format_report(const vent_countdown_t *v, uint64_t now_ms,
                                      char *out, uint32_t size);
#endif
