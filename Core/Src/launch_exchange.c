#include "launch_exchange.h"
#include <string.h>

static bool reached(uint32_t now, uint32_t at) { return (int32_t)(now - at) >= 0; }
static uint16_t until(uint32_t at, uint32_t now)
{
    return reached(now, at) ? 0U : at - now > UINT16_MAX ? UINT16_MAX : (uint16_t)(at - now);
}
static void put(uint8_t *out, uint64_t v, unsigned n) { for (unsigned i = 0U; i < n; i++) out[i] = (uint8_t)(v >> (8U * i)); }
static uint64_t get(const uint8_t *in, unsigned n)
{
    uint64_t v = 0U;
    for (unsigned i = 0U; i < n; i++) v |= (uint64_t)in[i] << (8U * i);
    return v;
}

void lx_encode(const lx_message_t *m, uint8_t out[LX_SIZE])
{
    memset(out, 0, LX_SIZE);
    out[0] = LX_VERSION; out[1] = m->kind; out[2] = m->outcome; out[3] = m->reason;
    put(out + 4, m->stamp, 8U); put(out + 12, m->boot, 4U); out[16] = m->flags; put(out + 17, m->fired_late, 2U); put(out + 20, m->igniter_in, 2U);
    out[22] = m->ab_state; out[23] = m->igniter;
}

bool lx_decode(lx_message_t *m, const uint8_t *in, uint32_t size)
{
    memset(m, 0, sizeof *m);
    if (in == NULL || size != LX_SIZE || in[1] < LX_COMMAND || in[1] > LX_QUERY) return false;
    m->kind = in[1]; m->stamp = get(in + 4, 8U); m->boot = (uint32_t)get(in + 12, 4U);
    if (in[0] != LX_VERSION) { m->reason = LX_OTHER_VERSION; return true; }
    if (in[2] > LX_PILOT_OPENED || in[22] > LX_AB_CANCELLED || in[23] > LX_IGNITER_YES) return false;
    m->outcome = in[2]; m->reason = in[3]; m->igniter_in = (uint16_t)get(in + 20, 2U);
    m->ab_state = in[22]; m->igniter = in[23]; m->flags = in[16]; m->fired_late = (uint16_t)get(in + 17, 2U);
    return true;
}

/* ---- Valve Board ---- */

void lx_vb_start(lx_vb_t *v, uint64_t stamp, uint32_t igniter_at, uint32_t pilot_at, uint32_t now)
{
    const uint32_t boot = v->boot;
    *v = (lx_vb_t){.stamp = stamp, .boot = boot, .igniter_at = igniter_at, .pilot_at = pilot_at, .next = now, .outcome = LX_WAITING};
}

/* How much later than planned AB's igniter time looks here: the way there plus the way back. */
static int32_t vb_answer(lx_vb_t *v, const lx_message_t *m, uint32_t now)
{
    const int32_t off = (int32_t)m->igniter_in - (int32_t)(v->igniter_at - now);
    const uint16_t ms = off < 1 ? 1U : off > UINT16_MAX ? UINT16_MAX : (uint16_t)off;
    if (v->answer_min == 0U || ms < v->answer_min) v->answer_min = ms;
    if (ms > v->answer_max) v->answer_max = ms;
    return off;
}

static bool vb_open(const lx_vb_t *v) { return v->outcome == LX_WAITING || v->outcome == LX_GO; }

/* Proof that the igniter was never on: no CONFIRM ever left and AB never said it was on by hand, or the AB that accepted
 * says so, without a restart and after the launch was over for it. An older "never armed" can arrive late and proves nothing. */
static bool vb_never_fired(const lx_vb_t *v, const lx_message_t *m)
{
    if (v->igniter == LX_IGNITER_YES) return false;
    if (!v->confirmed) return true;
    if (m == NULL || m->boot != v->ab_boot || m->igniter != LX_IGNITER_NO) return false;
    if (m->ab_state == LX_AB_CANCELLED) return true;
    return m->ab_state == LX_AB_NEVER_ARMED && m->kind != LX_ACCEPTED && m->reason != LX_OK;
}

static void vb_end(lx_vb_t *v, const lx_message_t *m, uint8_t reason, uint32_t now)
{
    if (vb_open(v)) {
        v->outcome = vb_never_fired(v, m) ? LX_DENIED : LX_ENDED;
        v->reason = reason;
    }
    v->cancel = true;
    v->next = now;
}

void lx_vb_cancel(lx_vb_t *v, uint8_t reason, uint32_t now)
{
    if (v->outcome == LX_NONE || v->cancel) return;
    /* After Pilot opened the cancel still turns the igniter off. */
    if (vb_open(v) || (v->outcome == LX_PILOT_OPENED && !reached(now, v->igniter_at + LX_IGNITER_END_MS)))
        vb_end(v, NULL, (uint8_t)(LX_BY_VB | reason), now);
}

static void vb_receive(lx_vb_t *v, const lx_message_t *m, uint32_t now)
{
    if (v->outcome == LX_NONE || m->stamp != v->stamp ||
        (m->kind != LX_ACCEPTED && m->kind != LX_CONFIRMED && m->kind != LX_CANCEL && m->kind != LX_CANCELLED)) return;
    if (m->reason == LX_OTHER_VERSION) { if (vb_open(v)) vb_end(v, NULL, LX_BY_VB | LX_OTHER_VERSION, now); return; }
    const bool same_boot = v->ab_boot == 0U || m->boot == v->ab_boot;
    if (same_boot && m->ab_state != LX_AB_UNKNOWN) v->ab_state = m->ab_state;
    /* Once on stays on: a late copy can be older. */
    if (m->igniter == LX_IGNITER_YES || (same_boot && m->ab_state != LX_AB_UNKNOWN && v->igniter != LX_IGNITER_YES)) v->igniter = m->igniter;
    if (m->kind == LX_CANCELLED) v->cancel = false;
    /* AB's own word that its sequence switched the igniter on for this launch: the only way to Pilot. */
    if ((m->flags & LX_FIRED) && v->confirmed && m->boot == v->ab_boot && m->ab_state == LX_AB_ARMED && !v->fired) {
        v->fired = true;
        v->fired_late = m->fired_late > LX_IGNITER_LATE_MS ? (uint16_t)LX_IGNITER_LATE_MS : m->fired_late; /* AB keeps a later igniter off */
    }
    if ((m->kind == LX_CANCEL || m->kind == LX_CANCELLED) && same_boot && m->igniter == LX_IGNITER_NO) v->ab_no = true;
    /* A later proof turns "ended" into "denied". */
    if (v->outcome == LX_ENDED && vb_never_fired(v, m)) v->outcome = LX_DENIED;
    else if (v->outcome == LX_DENIED && v->igniter == LX_IGNITER_YES) v->outcome = LX_ENDED;
    if (!vb_open(v) || m->kind == LX_CANCELLED) return;

    if (m->kind == LX_CANCEL) { vb_end(v, m, m->reason, now); v->cancel = false; return; }
    if (!same_boot) { vb_end(v, m, LX_BY_AB | LX_RESTARTED, now); return; }
    if (!v->confirmed) {
        /* Ask again after a refusal that can pass; an abort or an old launch cannot. */
        if (m->reason != LX_OK) {
            v->reason = m->reason;
            if ((m->reason & 0x0FU) != LX_BUSY) vb_end(v, m, m->reason, now);
            return;
        }
        if (m->kind != LX_ACCEPTED || reached(now, v->igniter_at)) return;
        if (m->boot == 0U) { v->reason = LX_BY_AB | LX_STORAGE; return; } /* a restart could not be seen */
        const int32_t off = vb_answer(v, m, now);
        if (off > LX_CLOCK_LIMIT_MS || off < -LX_CLOCK_LIMIT_MS) { v->reason = LX_BY_VB | LX_CLOCK; return; }
        v->ab_boot = m->boot;
        v->late = off < 0 ? 0U : (uint16_t)off;
        v->recent = m->igniter_in <= LX_RECENT_MS;
        v->confirmed = true;
        v->reason = LX_OK;
        v->next = now;
        return;
    }
    if (m->igniter_in != 0U && !reached(now, v->igniter_at)) {
        /* Each answer before AB's igniter bounds its time: keep the earliest bound, the recent ones first. */
        const int32_t off = vb_answer(v, m, now);
        const uint16_t late = off < 0 ? 0U : off > LX_CLOCK_LIMIT_MS ? (uint16_t)LX_CLOCK_LIMIT_MS : (uint16_t)off;
        const bool recent = m->igniter_in <= LX_RECENT_MS;
        if (late < v->late || (recent && !v->recent)) { v->late = late; v->recent = recent; }
    }
    if (m->kind == LX_ACCEPTED) return; /* a late copy from before the CONFIRM */
    if (m->ab_state == LX_AB_ARMED) v->outcome = LX_GO;
    else vb_end(v, m, m->reason != LX_OK ? m->reason : LX_BY_AB | LX_RESTARTED, now);
}

void lx_vb_receive(lx_vb_t *v, const lx_message_t *m, uint32_t now, lx_message_t *answer)
{
    memset(answer, 0, sizeof *answer);
    const bool fired = v->fired;
    vb_receive(v, m, now);
    /* The answer says what became of Pilot, after this message. */
    if (m->kind == LX_CANCEL) *answer = (lx_message_t){.kind = LX_CANCELLED, .outcome = m->stamp == v->stamp ? v->outcome : LX_NONE, .stamp = m->stamp, .boot = v->boot};
    /* VB's word that it has "fired", so that AB stops telling: at once the first time, later in each CONFIRM; once no
     * CONFIRM goes out any more, to each "fired". Nobody answers this word. */
    else if ((m->flags & LX_FIRED) && v->fired && m->stamp == v->stamp && (!fired || !vb_open(v)))
        *answer = (lx_message_t){.kind = LX_REPORT, .outcome = v->outcome, .stamp = v->stamp, .boot = v->boot, .flags = LX_FIRED_SEEN};
}

void lx_vb_service(lx_vb_t *v, uint32_t now, lx_message_t *out)
{
    memset(out, 0, sizeof *out);
    if (!v->confirmed && v->outcome == LX_WAITING && reached(now, v->igniter_at))
        vb_end(v, NULL, v->reason != LX_OK ? v->reason : LX_BY_VB | LX_NO_ANSWER, now);
    /* Confirmed but no word from AB yet: its "fired" (which says "armed" too) is still taken until Pilot's limit. */
    if (v->outcome == LX_WAITING && reached(now, v->pilot_at + (v->confirmed ? LX_PILOT_LATE_MS : 0U))) vb_end(v, NULL, LX_BY_VB | LX_NO_ANSWER, now);
    /* Pilot not opened in time stays closed; the igniter is told to stop. */
    /* Without AB's "fired" by then it is the igniter that is missing. */
    if (v->outcome == LX_GO && reached(now, v->pilot_at + LX_PILOT_LATE_MS)) vb_end(v, NULL, LX_BY_VB | (v->fired ? LX_TOO_LATE : LX_IGNITER_OFF), now);
    if ((!vb_open(v) && !v->cancel) || !reached(now, v->next)) return;
    *out = (lx_message_t){.kind = v->cancel ? LX_CANCEL : v->confirmed ? LX_CONFIRM : LX_COMMAND, .outcome = v->outcome,
                          .reason = v->cancel ? v->reason : LX_OK, .stamp = v->stamp, .boot = v->boot, .igniter_in = until(v->igniter_at, now),
                          .flags = v->fired ? LX_FIRED_SEEN : 0U}; /* the CONFIRM, which still finds a restart of AB, also says "I have it" */
    v->next = now + (v->cancel && reached(now, v->igniter_at + LX_IGNITER_END_MS) ? 1000U : LX_PERIOD_MS);
}

bool lx_vb_pilot_due(const lx_vb_t *v, uint32_t now)
{
    return v->outcome == LX_GO && v->fired && reached(now, v->pilot_at + v->late + v->fired_late) && !reached(now, v->pilot_at + LX_PILOT_LATE_MS);
}
void lx_vb_pilot_opened(lx_vb_t *v) { if (v->outcome == LX_GO) v->outcome = LX_PILOT_OPENED; }

void lx_vb_report(const lx_vb_t *v, lx_message_t *out)
{
    *out = (lx_message_t){.kind = LX_REPORT, .outcome = v->outcome, .reason = v->reason, .ab_state = v->ab_state,
                          .igniter = v->igniter == LX_IGNITER_YES ? LX_IGNITER_YES : v->ab_no ? LX_IGNITER_NO : LX_IGNITER_UNKNOWN, .stamp = v->stamp, .boot = v->boot,
                          .flags = v->cancel ? LX_CANCEL_OPEN : 0U};
}

/* ---- Actuator Board ---- */

static void ab_answer(const lx_ab_t *a, uint8_t kind, uint32_t now, lx_message_t *out)
{
    *out = (lx_message_t){.kind = kind, .reason = a->reason, .ab_state = a->state, .igniter = a->igniter,
                          .stamp = a->stamp, .boot = a->boot, .igniter_in = until(a->igniter_at, now), .flags = a->fired ? LX_FIRED : 0U,
                          .fired_late = a->fired ? a->fired_late : 0U};
}

/* age: of the press, as far as it is known. */
static bool ab_by_hand(const lx_ab_t *a, uint32_t age, uint32_t now)
{
    return a->hand_on || (a->hand_used && (now - a->hand_off_at < LX_BY_HAND_MS || now - a->hand_off_at - LX_BY_HAND_MS < age));
}

/* A launch this board does not hold: "never" only if it has run since the press and held no newer one meanwhile. */
static uint8_t ab_not_held(const lx_ab_t *a, const lx_ab_board_t *board, uint32_t now, lx_message_t *out)
{
    uint32_t age = 0U;
    const uint8_t since = board->since(board->context, out->stamp, &age);
    const bool never = a->boot != 0U && since != LX_SINCE_NO && (a->state == LX_AB_UNKNOWN || out->stamp > a->stamp);
    out->ab_state = never ? LX_AB_NEVER_ARMED : LX_AB_UNKNOWN;
    out->igniter = ab_by_hand(a, age, now) ? LX_IGNITER_YES : never ? LX_IGNITER_NO : LX_IGNITER_UNKNOWN;
    return since;
}

/* Final for this launch and every older one. */
static void ab_end(lx_ab_t *a, uint8_t reason)
{
    if (a->state == LX_AB_ARMED) a->state = LX_AB_CANCELLED;
    a->over = true;
    if (a->reason == LX_OK) a->reason = reason;
    if (a->stamp > a->ended) a->ended = a->stamp;
}

void lx_ab_receive(lx_ab_t *a, const lx_ab_board_t *board, const lx_message_t *m, uint32_t now, lx_message_t *answer)
{
    memset(answer, 0, sizeof *answer);
    if ((m->flags & LX_FIRED_SEEN) && a->state != LX_AB_UNKNOWN && m->stamp == a->stamp) a->fired_tell = false;
    if (m->kind == LX_REPORT) return;
    if (m->kind != LX_COMMAND && m->kind != LX_CONFIRM && m->kind != LX_CANCEL && m->kind != LX_CANCELLED) return;
    if (m->kind == LX_CANCELLED) {
        if (a->state == LX_AB_UNKNOWN || m->stamp != a->stamp) return;
        a->tell = false;
        /* VB's word that Pilot never opened; otherwise the automatic Aborts stay off until the reset. */
        if (a->over && (m->outcome == LX_DENIED || m->outcome == LX_ENDED)) board->disarm(board->context, a->stamp);
        return;
    }
    const uint8_t kind = m->kind == LX_COMMAND ? LX_ACCEPTED : m->kind == LX_CONFIRM ? LX_CONFIRMED : LX_CANCELLED;
    const bool known = a->state != LX_AB_UNKNOWN && m->stamp == a->stamp;

    if (!known) {
        /* Not this board's launch: never claim what another boot may have done. */
        *answer = (lx_message_t){.kind = kind, .reason = LX_BY_AB | LX_RESTARTED, .stamp = m->stamp, .boot = a->boot,
                                  .igniter = ab_by_hand(a, 0U, now) ? LX_IGNITER_YES : LX_IGNITER_UNKNOWN};
        if (m->reason == LX_OTHER_VERSION) { answer->reason = LX_BY_AB | LX_OTHER_VERSION; return; }
        if (m->kind == LX_CANCEL) {
            if (m->stamp > a->ended) a->ended = m->stamp;
            /* This board may have restarted with the mark of that launch. After Pilot opened the mark stays. */
            if (m->outcome != LX_PILOT_OPENED) board->disarm(board->context, m->stamp);
            answer->reason = m->reason;
            (void)ab_not_held(a, board, now, answer);
            return;
        }
        if (m->stamp <= a->ended || (a->state != LX_AB_UNKNOWN && m->stamp < a->stamp)) { answer->reason = LX_BY_AB | LX_NOT_NEWER; return; }
        if (m->kind != LX_COMMAND) return;
        if (a->state == LX_AB_ARMED && !a->done && !reached(now, a->igniter_at + LX_IGNITER_END_MS)) { answer->reason = LX_BY_AB | LX_BUSY; return; }
        if (a->boot == 0U) { answer->reason = LX_BY_AB | LX_STORAGE; return; }
        const uint8_t refused = board->admit(board->context, m->stamp);
        if (refused != LX_OK) { answer->reason = (uint8_t)(LX_BY_AB | refused); return; }
        if (a->state != LX_AB_UNKNOWN) board->disarm(board->context, a->stamp);
        *a = (lx_ab_t){.stamp = m->stamp, .ended = a->ended, .boot = a->boot, .igniter_at = now + m->igniter_in,
                       .state = LX_AB_NEVER_ARMED, .igniter = ab_by_hand(a, 0U, now) ? LX_IGNITER_YES : LX_IGNITER_NO,
                       .hand_on = a->hand_on, .hand_used = a->hand_used, .hand_off_at = a->hand_off_at};
        ab_answer(a, kind, now, answer);
        return;
    }

    if (m->kind == LX_COMMAND && a->state == LX_AB_NEVER_ARMED && !a->over && !a->staged) {
        /* Each copy says "igniter in x ms" plus its delay: the earliest one is the closest. */
        const uint32_t at = now + m->igniter_in;
        if (m->igniter_in != 0U && (int32_t)(at - a->igniter_at) < 0) a->igniter_at = at;
    }
    if (m->kind == LX_CONFIRM && a->state == LX_AB_NEVER_ARMED && !a->over) {
        /* An earlier CONFIRM may have left the sequence on its way to the owner. */
        if (reached(now, a->igniter_at)) { board->disarm(board->context, a->stamp); ab_end(a, LX_BY_AB | LX_TOO_LATE); }
        else if ((a->staged = true, board->arm(board->context, a->stamp, a->igniter_at))) a->state = LX_AB_ARMED;
        else return; /* not yet held by the control owner: VB asks again */
    }
    if (m->kind == LX_CANCEL) {
        /* After Pilot opened only the igniter ends; the mark stays until the reset. */
        (m->outcome == LX_PILOT_OPENED ? board->stop : board->disarm)(board->context, a->stamp);
        if (!a->over) ab_end(a, m->reason);
        a->tell = false;
    }
    ab_answer(a, kind, now, answer);
}

uint8_t lx_ab_pilot(const lx_ab_t *a, uint32_t now)
{
    /* VB waits 5 s after the latest igniter time it can infer, and never opens more than LX_PILOT_LATE_MS late. */
    if (a->state != LX_AB_ARMED || !reached(now, a->igniter_at + LX_PILOT_AFTER_IGNITER_MS - LX_PILOT_CLOCKS_MS)) return LX_PILOT_CLOSED;
    return reached(now, a->igniter_at + LX_PILOT_AFTER_IGNITER_MS + LX_PILOT_LATE_MS + LX_PILOT_CLOCKS_MS) ? LX_PILOT_PAST : LX_PILOT_MAYBE;
}

bool lx_ab_igniter_late(const lx_ab_t *a, uint32_t now) { return reached(now, a->igniter_at + LX_IGNITER_LATE_MS); }

bool lx_ab_igniter_on(lx_ab_t *a, uint64_t stamp, uint32_t now)
{
    if (a->state != LX_AB_ARMED || a->over || a->stamp != stamp) return false;
    a->igniter = LX_IGNITER_YES;
    /* Told at once, with how late the igniter came: VB keeps the 5 s from the real switch-on. */
    a->fired = a->fired_tell = true;
    a->fired_late = reached(now, a->igniter_at) ? until(now, a->igniter_at) : 0U;
    return true;
}

void lx_ab_by_hand(lx_ab_t *a, bool on, uint32_t now)
{
    if (on && a->state != LX_AB_UNKNOWN && !a->over) a->igniter = LX_IGNITER_YES;
    if (!on && a->hand_on) { a->hand_used = true; a->hand_off_at = now; }
    a->hand_on = on;
}

void lx_ab_cancel(lx_ab_t *a, uint8_t reason, uint32_t now)
{
    if (a->state == LX_AB_UNKNOWN || a->over) return;
    ab_end(a, (uint8_t)(LX_BY_AB | reason));
    a->tell = true;
    a->next = now;
}

void lx_ab_service(lx_ab_t *a, uint32_t now, lx_message_t *out)
{
    memset(out, 0, sizeof *out);
    /* The launch's time is over: finished for good, so that no tick comparison with its times can turn round later. */
    if (a->state != LX_AB_UNKNOWN && !a->done && reached(now, a->igniter_at + LX_IGNITER_END_MS)) {
        a->done = a->over = true;
        if (a->stamp > a->ended) a->ended = a->stamp;
    }
    if (a->tell) {
        if (!reached(now, a->next)) return;
        ab_answer(a, LX_CANCEL, now, out);
        a->next = now + (a->done ? 1000U : LX_PERIOD_MS);
        return;
    }
    /* "Fired": once at once, again only after SEDSnet gave up delivering it, until VB's word or Pilot's latest time. */
    const bool gave_up = a->gave_up;
    a->gave_up = false;
    if (!a->fired_tell || a->over || lx_ab_pilot(a, now) == LX_PILOT_PAST || (a->fired_sent && !gave_up)) return;
    a->fired_sent = true;
    ab_answer(a, LX_CONFIRMED, now, out);
}

void lx_ab_query(lx_ab_t *a, const lx_ab_board_t *board, uint64_t stamp, uint32_t now, lx_message_t *out)
{
    if (a->state != LX_AB_UNKNOWN && stamp == a->stamp) {
        /* A CONFIRM would now be too late. */
        if (a->state == LX_AB_NEVER_ARMED && !a->over && reached(now, a->igniter_at)) { board->disarm(board->context, stamp); ab_end(a, LX_BY_AB | LX_TOO_LATE); }
        ab_answer(a, LX_REPORT, now, out);
        out->flags |= a->tell ? LX_CANCEL_OPEN : 0U;
        if (!a->over && a->igniter == LX_IGNITER_NO) out->igniter = LX_IGNITER_UNKNOWN;
        return;
    }
    *out = (lx_message_t){.kind = LX_REPORT, .reason = LX_BY_AB | LX_RESTARTED, .stamp = stamp, .boot = a->boot};
    const uint8_t since = ab_not_held(a, board, now, out);
    if (since == LX_SINCE_OVER) { if (stamp > a->ended) a->ended = stamp; out->reason = LX_BY_AB | LX_TOO_OLD; }
    if (since != LX_SINCE_OVER && stamp > a->ended && out->igniter == LX_IGNITER_NO) { out->igniter = LX_IGNITER_UNKNOWN; out->reason = LX_OK; }
}
