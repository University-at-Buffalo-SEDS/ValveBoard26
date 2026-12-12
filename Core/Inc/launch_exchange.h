#ifndef LAUNCH_EXCHANGE_H
#define LAUNCH_EXCHANGE_H
#include <stdbool.h>
#include <stdint.h>

/* Launch confirmation between the Valve Board (VB) and the Actuator Board (AB).
 * Same file on both boards. Pure decisions: no RTOS, HAL or SDK calls.
 *
 *   VB -> AB  COMMAND    this launch, igniter in x ms
 *   AB -> VB  ACCEPTED   accepted and igniter in y ms, or refused with a reason
 *   VB -> AB  CONFIRM    repeated until Pilot is due
 *   AB -> VB  CONFIRMED  AB's state of this launch
 *   AB -> VB  CONFIRMED  with LX_FIRED: the sequence switched the igniter on, sent at once
 *   VB -> AB  REPORT     with LX_FIRED_SEEN: VB has it; AB stops telling
 *   CANCEL is sent by either board until the other answers CANCELLED.
 *
 * AB fires only after a CONFIRM that came before the igniter was due. VB opens
 * Pilot only after AB said "armed" and then "fired" for this launch: never one without
 * the other. Without "fired" by Pilot's late limit Pilot stays closed and the igniter is
 * told to stop.
 * All times are the board's own wrapping ms tick. AB counts from VB's x, so the
 * boards need no equal clocks. */
#define LX_VERSION 1U
#define LX_SIZE 24U
#ifndef LX_PERIOD_MS
#define LX_PERIOD_MS 100U
#endif
/* AB counts from the arrival of VB's message, so its igniter is late by that delay. VB sees delay plus answer,
 * the latest time AB can switch the igniter on, and asks again above this limit. AB's "fired" says how much later
 * than its time the igniter really went on (at most LX_IGNITER_LATE_MS). Pilot waits until 5 s after both: the
 * igniter leads Pilot by 5 s on VB's clock, never shorter, longer by at most this limit plus that lateness. */
#ifndef LX_CLOCK_LIMIT_MS
#define LX_CLOCK_LIMIT_MS 250
#endif
/* Late outputs stay off: AB's igniter more than this after its time (with the limit above: 5.5 s after the press),
 * VB's Pilot more than this after its own time (10.5 s after the press). */
#define LX_IGNITER_LATE_MS 250U
#define LX_PILOT_LATE_MS 500U
/* Answers this close to AB's igniter carry the least oscillator error and are preferred. */
#define LX_RECENT_MS 1000U
/* A cancel goes out every LX_PERIOD_MS until the igniter would be off, then every second. */
#define LX_IGNITER_END_MS 10000U
/* Pilot's time seen from AB: never earlier than 5 s after its igniter time less the oscillators (1 % per board),
 * never later than VB's late limit after it. */
#define LX_PILOT_AFTER_IGNITER_MS 5000U
#define LX_PILOT_CLOCKS_MS 150U
/* An igniter that was on by hand at any time from this long before the press still counts as on. */
#define LX_BY_HAND_MS 20000U

enum { LX_COMMAND = 1, LX_ACCEPTED, LX_CONFIRM, LX_CONFIRMED, LX_CANCEL, LX_CANCELLED, LX_REPORT, LX_QUERY };
/* DENIED is proven: the igniter was never on; AB's word that it was on by hand turns it into ENDED. ENDED: Pilot never opened, the rest is not known. */
enum { LX_NONE, LX_WAITING, LX_GO, LX_DENIED, LX_ENDED, LX_PILOT_OPENED };
enum { LX_AB_UNKNOWN, LX_AB_NEVER_ARMED, LX_AB_ARMED, LX_AB_CANCELLED };
enum { LX_IGNITER_UNKNOWN, LX_IGNITER_NO, LX_IGNITER_YES };
enum { LX_OK, LX_TOO_OLD, LX_ABORT_OPERATOR, LX_ABORT_LINK, LX_ABORT_PRESSURE, LX_ABORT_CONTINUITY, LX_WRONG_STATE,
       LX_BUSY, LX_STORAGE, LX_CLOCK, LX_NO_ANSWER, LX_OTHER_VERSION, LX_RESTARTED, LX_TOO_LATE, LX_NOT_NEWER, LX_IGNITER_OFF };
/* Reason byte: high half the board, low half one of the above. */
#define LX_BY_VB 0x10U
#define LX_BY_AB 0x20U
/* Flags byte of a report: the other board has not answered this board's cancel. */
#define LX_CANCEL_OPEN 1U
/* AB -> VB: the launch sequence switched the igniter on for this launch (never by hand). */
#define LX_FIRED 2U
/* VB -> AB: VB has AB's "fired". */
#define LX_FIRED_SEEN 4U
/* AB tells "fired" again only after SEDSnet gave up delivering its last message, and only until Pilot's latest time. */

typedef struct {
    uint8_t kind, outcome, reason, ab_state, igniter;
    uint64_t stamp;      /* Launch press, epoch packed with ms */
    uint32_t boot;       /* sender's boot number */
    uint16_t igniter_in; /* ms */
    uint16_t fired_late; /* with LX_FIRED: ms from AB's igniter time to its igniter really going on */
    uint8_t flags;
} lx_message_t;

void lx_encode(const lx_message_t *m, uint8_t out[LX_SIZE]);
/* False: wrong size or kind. Another version decodes as reason LX_OTHER_VERSION. */
bool lx_decode(lx_message_t *m, const uint8_t *in, uint32_t size);

typedef struct {
    uint64_t stamp;
    uint32_t boot, ab_boot, igniter_at, pilot_at, next;
    uint16_t answer_min, answer_max; /* ms from a message to its answer, 0 before the first one */
    uint16_t late;  /* AB's igniter is at most this long after igniter_at; Pilot waits as long after pilot_at */
    bool recent;    /* late comes from an answer less than LX_RECENT_MS before AB's igniter */
    uint8_t outcome, reason, ab_state, igniter;
    bool confirmed; /* a CONFIRM may have left this board */
    bool cancel;    /* CANCEL not answered yet */
    bool ab_no;     /* AB said "igniter was never on" when this launch was over for it */
    bool fired;     /* AB said its sequence switched the igniter on for this launch */
    uint16_t fired_late; /* how late, by AB's word: Pilot waits as much longer */
} lx_vb_t;

void lx_vb_start(lx_vb_t *v, uint64_t stamp, uint32_t igniter_at, uint32_t pilot_at, uint32_t now);
void lx_vb_receive(lx_vb_t *v, const lx_message_t *m, uint32_t now, lx_message_t *answer);
/* This board stops the launch: ABORT, or its own abort before it heard "armed". */
void lx_vb_cancel(lx_vb_t *v, uint8_t reason, uint32_t now);
/* Every control pass. out->kind is 0 when nothing is due for AB. Without AB's "fired" by LX_PILOT_LATE_MS
 * after Pilot's time the launch ends with LX_BY_VB | LX_IGNITER_OFF. */
void lx_vb_service(lx_vb_t *v, uint32_t now, lx_message_t *out);
/* Pilot is due and may open. The caller opens it and then calls lx_vb_pilot_opened. */
bool lx_vb_pilot_due(const lx_vb_t *v, uint32_t now);
void lx_vb_pilot_opened(lx_vb_t *v);
/* Igniter "no" only if AB said it as its last word on this launch. */
void lx_vb_report(const lx_vb_t *v, lx_message_t *out);

typedef struct {
    uint64_t stamp, ended; /* current launch; newest launch that is over */
    uint32_t boot, igniter_at, next; /* boot 0: not known, no launch is taken */
    uint32_t hand_off_at;
    uint8_t state, igniter, reason;
    bool hand_on, hand_used; /* igniter by hand: on now; switched off at hand_off_at */
    bool over; /* the current launch can no longer start or go on */
    bool tell; /* CANCEL not answered yet */
    bool staged; /* the sequence went to the control owner with igniter_at: it no longer moves */
    bool fired, fired_tell, fired_sent; /* the sequence switched the igniter on; VB has not said that it knows; told once */
    uint16_t fired_late; /* ms after igniter_at */
    bool done; /* the launch's time is over (igniter_at + LX_IGNITER_END_MS): finished for good */
    bool gave_up; /* set by the caller before lx_ab_service: SEDSnet gave up delivering this board's last message */
} lx_ab_t;

/* The board's own checks for a new launch: 0, or the reason to refuse it. */
typedef uint8_t (*lx_admit_t)(void *context, uint64_t stamp);
/* Has this board run without a restart since that press? OVER: yes, and the press is too old to be taken now.
 * Unless NO, *age is the time since the press in ms, 0 for one from the future. */
enum { LX_SINCE_NO, LX_SINCE_YES, LX_SINCE_OVER };
/* The control owner takes or drops the igniter sequence of this stamp. arm returns true only once the owner holds it;
 * after false the owner may still take it later. disarm also drops one it has not taken yet, and may be called again,
 * also for a launch from before this board's restart. */
typedef struct {
    void *context;
    lx_admit_t admit;
    bool (*arm)(void *context, uint64_t stamp, uint32_t igniter_at);
    void (*disarm)(void *context, uint64_t stamp);
    void (*stop)(void *context, uint64_t stamp); /* disarm, but the automatic Aborts stay off */
    uint8_t (*since)(void *context, uint64_t stamp, uint32_t *age);
} lx_ab_board_t;

void lx_ab_receive(lx_ab_t *a, const lx_ab_board_t *board, const lx_message_t *m, uint32_t now, lx_message_t *answer);
/* The sequence of this stamp wants to switch the igniter on. Only after true, and under the same lock, may it do so:
 * from here on this launch says that the igniter was on. */
enum { LX_PILOT_CLOSED, LX_PILOT_MAYBE, LX_PILOT_PAST };
/* What AB can say about Pilot of an armed launch without VB. */
uint8_t lx_ab_pilot(const lx_ab_t *a, uint32_t now);
bool lx_ab_igniter_on(lx_ab_t *a, uint64_t stamp, uint32_t now);
/* The igniter of the armed launch would now come too late: the caller keeps it off and ends the launch. */
bool lx_ab_igniter_late(const lx_ab_t *a, uint32_t now);
/* Every switching by hand, at any time: before the output goes on, after it went off. */
void lx_ab_by_hand(lx_ab_t *a, bool on, uint32_t now);
/* This board stopped the launch by itself; its sequence is already off. */
void lx_ab_cancel(lx_ab_t *a, uint8_t reason, uint32_t now);
void lx_ab_service(lx_ab_t *a, uint32_t now, lx_message_t *out);
/* The station asks for this launch. Igniter "no" only if this launch can no longer fire. Changes nothing that can still start. */
void lx_ab_query(lx_ab_t *a, const lx_ab_board_t *board, uint64_t stamp, uint32_t now, lx_message_t *out);
#endif
