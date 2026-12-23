#ifndef LINK_OUTAGE_HOLD_H
#define LINK_OUTAGE_HOLD_H
/* Planned link outage hold (docs/link-outage-hold.md). Before the station
 * takes the fill link down on purpose (a Pico-Fi Install), it asks this board
 * to confirm it is at rest and hold its link-loss abort. The board accepts only
 * at rest, judged by its own state, where that abort does not trip anyway: the
 * hold changes no rule or output; it is the board's at-rest confirmation, a
 * defined end and its reports. Answer: UMBILICAL_STATUS [LINK_HOLD_REPORT_ID, code].
 * RAM only: a reset or power cycle always ends it. It ends when the station
 * link returns, after LINK_HOLD_LIMIT_MS, when the board leaves rest, or on
 * CMD_LINK_HOLD_CANCEL. ABORT, overpressure, thermal protection and the Valve
 * Board's continuity abort are never held. Same codes on both boards. */
#define CMD_LINK_HOLD 18U         /* Command byte: hold the link-loss abort. */
#define CMD_LINK_HOLD_CANCEL 19U  /* Command byte: end the hold now. */
#define LINK_HOLD_REPORT_ID 18U   /* UMBILICAL_STATUS id of the hold report. */
#define LINK_HOLD_LIMIT_MS (20ULL * 60ULL * 1000ULL)
enum {
    LINK_HOLD_NONE = 0,           /* No hold (cancelled, or never held). */
    LINK_HOLD_HELD = 1,
    LINK_HOLD_ENDED_LINK_BACK = 2,
    LINK_HOLD_ENDED_EXPIRED = 3,
    LINK_HOLD_ENDED_LEFT_REST = 4,
    LINK_HOLD_REFUSED_STATE = 16, /* Not in Startup or Idle. */
    LINK_HOLD_REFUSED_ABORT = 17, /* Abort latched. */
    LINK_HOLD_REFUSED_OUTPUTS = 18, /* An output is away from its rest position. */
    LINK_HOLD_REFUSED_BUSY = 19,  /* Launch, sequence, overpressure window or recovery. */
};
#endif
