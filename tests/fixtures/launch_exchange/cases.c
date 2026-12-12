/* One case per review point. */
#include "launch_exchange.h"
#include <stdio.h>
#include <string.h>
#define may(a, s) lx_ab_igniter_on(a, s, 0U) /* now 0: before every igniter time here */
#define by_hand lx_ab_by_hand
static int posted, held, fails, on; static uint32_t at; static uint64_t seq;
static uint8_t admit(void *c, uint64_t s) { (void)c; (void)s; return 0; }
static bool arm(void *c, uint64_t s, uint32_t t) { (void)c; if (!held) { posted = 1; at = t; seq = s; } return held; }
static void disarm(void *c, uint64_t s) { (void)c; if (seq == s) posted = held = on = 0; }
static uint8_t ran; static uint32_t old; static uint8_t since(void *c, uint64_t s, uint32_t *age) { (void)c; (void)s; *age = old; return ran; }
static int kept; static void stop(void *c, uint64_t s) { if (seq == s) kept = 1; disarm(c, s); }
static const lx_ab_board_t B = {.admit = admit, .arm = arm, .disarm = disarm, .stop = stop, .since = since};
static void pump(lx_vb_t *v, lx_ab_t *a, uint32_t t, int lost) { lx_message_t o, r, x; lx_vb_service(v, t, &o); if (o.kind && !lost) { lx_ab_receive(a, &B, &o, t, &r); if (r.kind) lx_vb_receive(v, &r, t, &x); } lx_ab_service(a, t, &o); if (o.kind && !lost) { lx_vb_receive(v, &o, t, &x); if (x.kind) lx_ab_receive(a, &B, &x, t, &r); } }
static void check(const char *n, int ok) { printf("%s: %s\n", n, ok ? "ok" : "FAIL"); fails += !ok; }
static void clean(void) { posted = held = on = 0; seq = 0; at = 0; }
int main(void)
{
    lx_message_t r, x;
    { /* 1a: the owner takes the sequence so late that the next CONFIRM is too late */
        int bad = 0;
        for (uint32_t take = 4800; take < 5400; take += 5) for (uint32_t link = 4700; link < 5000; link += 10) {
            lx_vb_t v = {.boot = 1}; lx_ab_t a = {.boot = 1}; clean(); int fired = 0; lx_vb_start(&v, 100, 5000, 10000, 0);
            for (uint32_t t = 0; t < 16000; t++) { pump(&v, &a, t, t < link); if (posted && t >= take) { posted = 0; held = 1; } if (held && !on && t >= at && t < at + 10000U && may(&a, seq)) on = fired = 1; }
            bad += v.outcome == LX_DENIED && fired;
        }
        check("1a denied although the igniter was on", !bad); }
    { /* 1b: a CANCEL after "too late" still reaches the owner */
        lx_ab_t a = {.boot = 1}; clean(); lx_message_t m = {.kind = LX_COMMAND, .stamp = 100, .boot = 1, .igniter_in = 100}; lx_ab_receive(&a, &B, &m, 0, &r);
        m.kind = LX_CONFIRM; lx_ab_receive(&a, &B, &m, 50, &r); lx_ab_receive(&a, &B, &m, 150, &r); posted = 1; seq = 100; m.kind = LX_CANCEL; lx_ab_receive(&a, &B, &m, 160, &r); check("1b cancel drops a sequence that is still on its way", !posted && !held); }
    { /* 1c: a CONFIRM that comes too late takes back what an earlier one left on its way */
        lx_ab_t a = {.boot = 1}; clean(); lx_message_t m = {.kind = LX_COMMAND, .stamp = 100, .boot = 1, .igniter_in = 100}; lx_ab_receive(&a, &B, &m, 0, &r);
        m.kind = LX_CONFIRM; lx_ab_receive(&a, &B, &m, 50, &r); const int way = posted; lx_ab_receive(&a, &B, &m, 100, &r); check("1c too late: the sequence on its way is dropped", way && !posted && r.reason == (LX_BY_AB | LX_TOO_LATE)); }
    { /* 2: an old COMMAND does not replace a newer accepted launch */
        lx_ab_t a = {.boot = 1}; clean(); held = 1; lx_message_t m = {.kind = LX_COMMAND, .stamp = 200, .boot = 1, .igniter_in = 5000}; lx_ab_receive(&a, &B, &m, 0, &r);
        m.stamp = 100; lx_ab_receive(&a, &B, &m, 10, &r); const int refused = r.reason == (LX_BY_AB | LX_NOT_NEWER); m.stamp = 200; m.kind = LX_CONFIRM; lx_ab_receive(&a, &B, &m, 20, &r); check("2 older command", refused && r.ab_state == LX_AB_ARMED); }
    { /* 3: boot number 0 */
        lx_ab_t a = {.boot = 0}; clean(); lx_message_t m = {.kind = LX_COMMAND, .stamp = 100, .boot = 1, .igniter_in = 5000}; lx_ab_receive(&a, &B, &m, 0, &r); check("3a AB with boot 0 refuses", r.reason == (LX_BY_AB | LX_STORAGE));
        lx_vb_t v = {.boot = 1}; m = (lx_message_t){.kind = LX_ACCEPTED, .stamp = 100, .igniter_in = 4990, .ab_state = LX_AB_NEVER_ARMED, .igniter = LX_IGNITER_NO}; lx_vb_start(&v, 100, 5000, 10000, 0); lx_vb_receive(&v, &m, 10, &x); check("3b VB takes no answer with boot 0", !v.confirmed);
        v = (lx_vb_t){.boot = 1}; lx_vb_start(&v, 100, 5000, 10000, 0); m.boot = 4; lx_vb_receive(&v, &m, 10, &x); m.kind = LX_CONFIRMED; m.ab_state = LX_AB_ARMED; lx_vb_receive(&v, &m, 20, &x); const int go = v.outcome == LX_GO; m.boot = 0; lx_vb_receive(&v, &m, 6000, &x); check("3c a restart to boot 0 is seen", go && v.outcome == LX_ENDED); }
    { /* 4: a cancel between the decision and the output */
        lx_ab_t a = {.boot = 1}; clean(); held = 1; lx_message_t m = {.kind = LX_COMMAND, .stamp = 100, .boot = 1, .igniter_in = 5000}; lx_ab_receive(&a, &B, &m, 0, &r); m.kind = LX_CONFIRM; lx_ab_receive(&a, &B, &m, 20, &r);
        m.kind = LX_CANCEL; lx_ab_receive(&a, &B, &m, 5000, &r); const int said_no = r.igniter == LX_IGNITER_NO, allowed = may(&a, 100); check("4 no switch-on after AB said \"no\"", !(said_no && allowed)); }
    { /* 5: by hand between accepted and armed, before the command, and at a board that never got the launch */
        lx_ab_t a = {.boot = 1}; clean(); lx_vb_t v = {.boot = 1}; lx_vb_start(&v, 100, 5000, 10000, 0); lx_message_t o; lx_vb_service(&v, 0, &o); lx_ab_receive(&a, &B, &o, 0, &r); by_hand(&a, true, 30); by_hand(&a, false, 60); lx_vb_cancel(&v, LX_ABORT_OPERATOR, 100);
        for (uint32_t t = 100; t < 400; t++) pump(&v, &a, t, 0);
        check("5a by hand after accepted", v.outcome == LX_ENDED && v.igniter == LX_IGNITER_YES);
        a = (lx_ab_t){.boot = 1}; v = (lx_vb_t){.boot = 1}; lx_vb_start(&v, 200, 5000, 10000, 0); by_hand(&a, true, 10); for (uint32_t t = 100; t < 300; t++) pump(&v, &a, t, 0); lx_vb_cancel(&v, LX_ABORT_OPERATOR, 300); for (uint32_t t = 300; t < 600; t++) pump(&v, &a, t, 0); check("5b by hand before the command", v.outcome == LX_ENDED);
        a = (lx_ab_t){.boot = 1}; v = (lx_vb_t){.boot = 1}; lx_vb_start(&v, 300, 5000, 10000, 0); by_hand(&a, true, 10); by_hand(&a, false, 900); for (uint32_t t = 0; t < 7000; t++) pump(&v, &a, t, t < 6000); check("5c by hand, AB never got the launch", v.outcome == LX_ENDED);
        ran = LX_SINCE_OVER; a = (lx_ab_t){.boot = 1}; lx_message_t m = {.kind = LX_CANCEL, .stamp = 400, .boot = 1}; by_hand(&a, true, 50000); by_hand(&a, false, 50100); old = 25000; lx_ab_receive(&a, &B, &m, 74000, &r); const int yes = r.igniter == LX_IGNITER_YES; lx_ab_query(&a, &B, 400, 74000, &x);
        check("5d by hand after the press, link back 23 s later", yes && x.igniter == LX_IGNITER_YES); old = 2000; lx_ab_receive(&a, &B, &m, 74000, &r); check("5e by hand 22 s before the press does not count", r.igniter == LX_IGNITER_NO); old = 0; ran = 0; }
    { /* 6: AB's final "no", and only that, reaches the station */
        lx_ab_t a = {.boot = 1}; lx_vb_t v = {.boot = 1}; clean(); ran = LX_SINCE_YES; lx_vb_start(&v, 100, 5000, 10000, 0);
        for (uint32_t t = 0; t < 5500; t++) pump(&v, &a, t, 1);
        lx_vb_report(&v, &r); const int open = r.outcome == LX_DENIED && r.igniter == LX_IGNITER_UNKNOWN && r.flags == LX_CANCEL_OPEN;
        for (uint32_t t = 5500; t < 7000; t++) pump(&v, &a, t, 0);
        lx_vb_report(&v, &r); check("6a AB never heard of the launch: \"no\" after its answer", open && r.igniter == LX_IGNITER_NO && r.ab_state == LX_AB_NEVER_ARMED && !r.flags);
        a = (lx_ab_t){.boot = 2}; v = (lx_vb_t){.boot = 1}; ran = LX_SINCE_NO; lx_vb_start(&v, 200, 5000, 10000, 0); for (uint32_t t = 0; t < 7000; t++) pump(&v, &a, t, t < 5500);
        lx_vb_report(&v, &r); check("6b AB restarted after the press: not known", r.igniter == LX_IGNITER_UNKNOWN && !r.flags);
        /* AB accepts, says "no" so far, arms, fires unseen and restarts */
        v = (lx_vb_t){.boot = 1}; lx_vb_start(&v, 300, 5000, 10000, 0); lx_message_t m = {.kind = LX_ACCEPTED, .stamp = 300, .boot = 1, .igniter_in = 4990, .ab_state = LX_AB_NEVER_ARMED, .igniter = LX_IGNITER_NO}; lx_vb_receive(&v, &m, 10, &x);
        m = (lx_message_t){.kind = LX_CONFIRMED, .stamp = 300, .boot = 2, .reason = LX_BY_AB | LX_RESTARTED}; lx_vb_receive(&v, &m, 7000, &x); m.kind = LX_CANCELLED; lx_vb_receive(&v, &m, 7100, &x);
        lx_vb_report(&v, &r); check("6c an earlier \"no\" is not repeated after a restart", r.outcome == LX_ENDED && r.igniter == LX_IGNITER_UNKNOWN);
        a = (lx_ab_t){.boot = 1}; clean(); ran = LX_SINCE_YES; lx_ab_query(&a, &B, 400, 0, &r); const int early = r.igniter == LX_IGNITER_UNKNOWN;
        m = (lx_message_t){.kind = LX_COMMAND, .stamp = 400, .boot = 1, .igniter_in = 5000}; lx_ab_receive(&a, &B, &m, 0, &r); const int taken = r.reason == LX_OK; lx_ab_query(&a, &B, 400, 4999, &r); const int still = r.igniter == LX_IGNITER_UNKNOWN;
        posted = 1; seq = 400; lx_ab_query(&a, &B, 400, 5000, &r); const int no = r.igniter == LX_IGNITER_NO && !posted; m.kind = LX_CONFIRM; held = 1; lx_ab_receive(&a, &B, &m, 5000, &x); check("6d the station asks AB: \"no\" only when it is final", early && taken && still && no && x.ab_state == LX_AB_NEVER_ARMED && !may(&a, 400));
        a = (lx_ab_t){.boot = 1}; ran = LX_SINCE_OVER; lx_ab_query(&a, &B, 500, 0, &r); m.kind = LX_COMMAND; m.stamp = 500; lx_ab_receive(&a, &B, &m, 1, &x); check("6e asked after 5 s for a launch it never got", r.igniter == LX_IGNITER_NO && r.ab_state == LX_AB_NEVER_ARMED && x.reason != LX_OK);
        a = (lx_ab_t){.boot = 1, .state = LX_AB_NEVER_ARMED, .stamp = 600, .over = true}; lx_ab_query(&a, &B, 550, 0, &r); check("6f an older launch than the one it holds: not known", r.igniter == LX_IGNITER_UNKNOWN); }
    { /* 7: AB restarted with the mark of a launch: VB's cancel for that stamp reaches the owner, unless Pilot opened */
        lx_ab_t a = {.boot = 2}; clean(); ran = LX_SINCE_NO; held = 1; seq = 100; lx_message_t m = {.kind = LX_CANCEL, .stamp = 90, .boot = 1, .outcome = LX_ENDED}; lx_ab_receive(&a, &B, &m, 10, &r); const int other = held;
        m.stamp = 100; m.outcome = LX_PILOT_OPENED; lx_ab_receive(&a, &B, &m, 20, &r); const int opened = held; m.outcome = LX_ENDED; lx_ab_receive(&a, &B, &m, 30, &r);
        check("7 cancel after a restart", other && opened && !held && r.kind == LX_CANCELLED && r.igniter == LX_IGNITER_UNKNOWN); }
    { /* 8: a cancel after Pilot opened ends the igniter only; the mark goes with VB's word that Pilot stayed closed */
        lx_ab_t a = {.boot = 1, .state = LX_AB_ARMED, .stamp = 100, .igniter_at = 5000}; clean(); kept = 0; held = 1; seq = 100; lx_message_t m = {.kind = LX_CANCEL, .stamp = 100, .boot = 1, .outcome = LX_PILOT_OPENED}; lx_ab_receive(&a, &B, &m, 11000, &r); const int stopped = !held && kept;
        a = (lx_ab_t){.boot = 1, .state = LX_AB_ARMED, .stamp = 100, .igniter_at = 5000}; kept = 0; held = 1; m.outcome = LX_ENDED; lx_ab_receive(&a, &B, &m, 9000, &r); check("8a cancel after Pilot opened keeps the mark", stopped && !held && !kept);
        int good = 1; for (uint8_t o = LX_NONE; o <= LX_PILOT_OPENED; o++) { a = (lx_ab_t){.boot = 1, .state = LX_AB_ARMED, .stamp = 100, .igniter_at = 5000}; held = 1; lx_ab_cancel(&a, LX_IGNITER_OFF, 9900); m = (lx_message_t){.kind = LX_CANCELLED, .stamp = 100, .boot = 1, .outcome = o}; lx_ab_receive(&a, &B, &m, 9950, &r); good &= held == !(o == LX_DENIED || o == LX_ENDED) && !a.tell; }
        check("8b AB's cancel: the mark goes only if Pilot never opened", good);
        lx_vb_t v = {.boot = 1}; m = (lx_message_t){.kind = LX_CANCEL, .stamp = 100, .boot = 1}; lx_vb_receive(&v, &m, 0, &r); const int none = r.kind == LX_CANCELLED && r.outcome == LX_NONE; lx_vb_start(&v, 100, 5000, 10000, 0); v.confirmed = true; v.ab_boot = 1; v.outcome = LX_GO; lx_vb_receive(&v, &m, 9000, &r); const int ended = r.outcome == LX_ENDED;
        lx_vb_start(&v, 100, 5000, 10000, 0); v.outcome = LX_GO; lx_vb_pilot_opened(&v); lx_vb_receive(&v, &m, 10001, &r); const int opened = r.outcome == LX_PILOT_OPENED; m.stamp = 99; lx_vb_receive(&v, &m, 10002, &r); check("8c VB's answer says what became of Pilot", none && ended && opened && r.outcome == LX_NONE); }
    { /* 8d: Pilot's time seen from AB, for igniter off by hand without VB */
        lx_ab_t a = {.state = LX_AB_ARMED, .igniter_at = 5000};
        const uint32_t early = 10000U - LX_PILOT_CLOCKS_MS, past = 10000U + LX_PILOT_LATE_MS + LX_PILOT_CLOCKS_MS;
        check("8d Pilot's time seen from AB", lx_ab_pilot(&a, early - 1U) == LX_PILOT_CLOSED && lx_ab_pilot(&a, early) == LX_PILOT_MAYBE && lx_ab_pilot(&a, past - 1U) == LX_PILOT_MAYBE && lx_ab_pilot(&a, past) == LX_PILOT_PAST);
        a.state = LX_AB_NEVER_ARMED; check("8d a launch that was never armed has no Pilot", lx_ab_pilot(&a, 10600) == LX_PILOT_CLOSED); }
    { /* 9: igniter time and Pilot. AB's time stays the one its sequence got; Pilot waits 5 s after the latest igniter VB can infer */
        lx_ab_t a = {.boot = 1}; clean(); lx_message_t m = {.kind = LX_COMMAND, .stamp = 100, .boot = 1, .igniter_in = 4800}; lx_ab_receive(&a, &B, &m, 200, &r); /* igniter at 5000 */
        m.kind = LX_CONFIRM; lx_ab_receive(&a, &B, &m, 300, &r); const uint32_t staged = at; /* posted, not held yet */
        m.kind = LX_COMMAND; m.igniter_in = 4850; lx_ab_receive(&a, &B, &m, 100, &r); /* an older, faster copy */
        check("9a a COMMAND copy after the sequence was staged does not move the igniter", posted && staged == 5000 && a.igniter_at == 5000 && r.igniter_in == 4900);
        lx_vb_t v = {.boot = 1}; lx_vb_start(&v, 100, 5000, 10000, 0); m = (lx_message_t){.kind = LX_ACCEPTED, .stamp = 100, .boot = 1, .igniter_in = 4900, .ab_state = LX_AB_NEVER_ARMED, .igniter = LX_IGNITER_NO};
        lx_vb_receive(&v, &m, 200, &x); /* AB's igniter at most 100 ms late */
        m.kind = LX_CONFIRMED; m.ab_state = LX_AB_ARMED; m.igniter_in = 4500; lx_vb_receive(&v, &m, 540, &x); /* 40 ms */
        m.igniter_in = 600; lx_vb_receive(&v, &m, 4470, &x); /* recent: 70 ms, replaces the older bound */
        m.igniter_in = 300; lx_vb_receive(&v, &m, 4740, &x); /* recent: 40 ms */
        v.fired = true; /* AB said "fired" (case 11) */
        check("9b Pilot 5 s after the latest igniter time", v.outcome == LX_GO && v.late == 40 && !lx_vb_pilot_due(&v, 10039) && lx_vb_pilot_due(&v, 10040));
        v = (lx_vb_t){.boot = 1}; lx_vb_start(&v, 100, 5000, 10000, 0); m = (lx_message_t){.kind = LX_ACCEPTED, .stamp = 100, .boot = 1, .igniter_in = 4960, .ab_state = LX_AB_NEVER_ARMED, .igniter = LX_IGNITER_NO};
        lx_vb_receive(&v, &m, 300, &x); /* 260 ms */ check("9c an answer above the limit is not taken", !v.confirmed && v.reason == (LX_BY_VB | LX_CLOCK)); }
    { /* 10: late outputs stay off. AB: igniter more than LX_IGNITER_LATE_MS after its time; VB: Pilot more than LX_PILOT_LATE_MS after its time */
        lx_ab_t a = {.boot = 1, .state = LX_AB_ARMED, .stamp = 100, .igniter_at = 5000};
        const int in_time = !lx_ab_igniter_late(&a, 5000 + LX_IGNITER_LATE_MS - 1); const int late = lx_ab_igniter_late(&a, 5000 + LX_IGNITER_LATE_MS);
        check("10a igniter late", in_time && late && LX_IGNITER_LATE_MS + LX_CLOCK_LIMIT_MS <= 500);
        lx_vb_t v = {.boot = 1}; lx_message_t o; lx_vb_start(&v, 100, 5000, 10000, 0); v.confirmed = true; v.ab_boot = 1; v.outcome = LX_GO; v.late = 30; v.fired = true; /* AB said "fired": Pilot itself is late */
        const int due = lx_vb_pilot_due(&v, 10000 + LX_PILOT_LATE_MS - 1); const int gone = !lx_vb_pilot_due(&v, 10000 + LX_PILOT_LATE_MS);
        lx_vb_service(&v, 10000 + LX_PILOT_LATE_MS, &o);
        check("10b Pilot late: stays closed, the igniter is told to stop", due && gone && v.outcome == LX_ENDED && v.reason == (LX_BY_VB | LX_TOO_LATE) && o.kind == LX_CANCEL && LX_PILOT_LATE_MS <= 500 && LX_PILOT_LATE_MS > LX_CLOCK_LIMIT_MS); }
    { /* 11: Pilot only after AB's own "fired" for this launch; never one without the other */
        lx_vb_t v; lx_message_t o, m = {.kind = LX_CONFIRMED, .stamp = 100, .boot = 1, .ab_state = LX_AB_ARMED, .igniter = LX_IGNITER_YES, .flags = LX_FIRED};
#define GO(v) (lx_vb_start(&(v), 100, 5000, 10000, 0), (v).confirmed = true, (v).ab_boot = 1, (v).outcome = LX_GO, (v).late = 30)
        GO(v); const int not_yet = !lx_vb_pilot_due(&v, 10030) && !lx_vb_pilot_due(&v, 10499); lx_vb_service(&v, 10000 + LX_PILOT_LATE_MS, &o);
        check("11a no \"fired\": Pilot stays closed, the igniter is told to stop", not_yet && v.outcome == LX_ENDED && v.reason == (LX_BY_VB | LX_IGNITER_OFF) && o.kind == LX_CANCEL);
        GO(v); lx_vb_receive(&v, &m, 5010, &x); const int acked = x.kind == LX_REPORT && (x.flags & LX_FIRED_SEEN) && x.stamp == 100;
        lx_vb_receive(&v, &m, 5050, &x); const int once = x.kind == 0; /* the next CONFIRM says it */
        lx_vb_service(&v, 5100, &o); check("11b \"fired\" in time: Pilot at its time, VB says at once and in each CONFIRM that it has it", acked && once && o.kind == LX_CONFIRM && (o.flags & LX_FIRED_SEEN) && !lx_vb_pilot_due(&v, 10029) && lx_vb_pilot_due(&v, 10030));
        int good = 1; for (uint32_t t = 10030; t < 10000 + LX_PILOT_LATE_MS; t += 7) { GO(v); good &= !lx_vb_pilot_due(&v, t); lx_vb_receive(&v, &m, t, &x); good &= lx_vb_pilot_due(&v, t); }
        check("11c \"fired\" that comes late but before the limit always opens Pilot at once", good);
        GO(v); m.stamp = 99; lx_vb_receive(&v, &m, 6000, &x); m.stamp = 100; m.boot = 2; lx_vb_receive(&v, &m, 6001, &x); const int other = !lx_vb_pilot_due(&v, 10100);
        GO(v); m.boot = 1; m.flags = 0; lx_vb_receive(&v, &m, 6000, &x); check("11d \"fired\" of another launch or boot, or \"igniter yes\" alone, opens nothing", other && !lx_vb_pilot_due(&v, 10100));
        lx_ab_t a = {.boot = 1}; clean(); held = 1; m = (lx_message_t){.kind = LX_COMMAND, .stamp = 100, .boot = 1, .igniter_in = 5000}; lx_ab_receive(&a, &B, &m, 0, &r); m.kind = LX_CONFIRM; lx_ab_receive(&a, &B, &m, 20, &r);
        lx_ab_service(&a, 5000, &o); const int quiet = o.kind == 0 && !(r.flags & LX_FIRED); const int on_ok = may(&a, 100); lx_ab_service(&a, 5000, &o);
        const int told = on_ok && o.kind == LX_CONFIRMED && (o.flags & LX_FIRED) && o.stamp == 100;
        /* delivered or still on its way, answered or not: no repeat; only SEDSnet's giving up brings one */
        int resent = 0; for (uint32_t t = 5001; t < 7000; t++) { lx_ab_service(&a, t, &o); resent += o.kind != 0; }
        const int waits = 1; a.gave_up = true; lx_ab_service(&a, 7000, &o); const int again = o.kind == LX_CONFIRMED && (o.flags & LX_FIRED) && !a.gave_up;
        m = (lx_message_t){.kind = LX_REPORT, .stamp = 100, .boot = 1, .flags = LX_FIRED_SEEN}; lx_ab_receive(&a, &B, &m, 7400, &r); int after = 0; for (uint32_t t = 7400; t < 9000; t++) { lx_ab_service(&a, t, &o); after += o.kind != 0; }
        check("11e AB tells \"fired\" at once, again only after delivery gave up, never after VB's word", quiet && told && !resent && waits && again && r.kind == 0 && !after);
        a = (lx_ab_t){.boot = 1}; m = (lx_message_t){.kind = LX_COMMAND, .stamp = 200, .boot = 1, .igniter_in = 5000}; by_hand(&a, true, 0); lx_ab_receive(&a, &B, &m, 10, &r); by_hand(&a, false, 20); m.kind = LX_CONFIRM; lx_ab_receive(&a, &B, &m, 30, &r);
        lx_ab_service(&a, 6000, &o); check("11f the igniter by hand is no \"fired\"", r.igniter == LX_IGNITER_YES && !(r.flags & LX_FIRED) && o.kind == 0);
        a = (lx_ab_t){.boot = 1}; m.kind = LX_COMMAND; m.stamp = 300; lx_ab_receive(&a, &B, &m, 0, &r); m.kind = LX_CONFIRM; lx_ab_receive(&a, &B, &m, 10, &r); (void)may(&a, 300); lx_ab_cancel(&a, LX_ABORT_OPERATOR, 5001);
        lx_ab_service(&a, 5001, &o); check("11g after AB's own cancel only the cancel goes out", o.kind == LX_CANCEL);
        m = (lx_message_t){.kind = LX_CANCELLED, .stamp = 300, .boot = 1, .outcome = LX_ENDED}; lx_ab_receive(&a, &B, &m, 5002, &r); lx_ab_service(&a, 6000, &o); check("11g and then nothing", o.kind == 0);
#undef GO
    }
    { /* 12: review 2026-12-12 */
        lx_vb_t v; lx_message_t o, m = {.kind = LX_CONFIRMED, .stamp = 100, .boot = 1, .ab_state = LX_AB_ARMED, .igniter = LX_IGNITER_YES, .flags = LX_FIRED};
        int good = 1;
        for (uint32_t t = 9990; t < 10000 + LX_PILOT_LATE_MS; t += 37) { /* AB's "armed" answers all lost; its "fired" comes at t */
            lx_vb_start(&v, 100, 5000, 10000, 0); v.confirmed = true; v.ab_boot = 1; v.late = 30;
            for (uint32_t s = 5000; s < t; s += 10) lx_vb_service(&v, s, &o);
            lx_vb_receive(&v, &m, t, &x); good &= v.outcome == LX_GO && lx_vb_pilot_due(&v, t > 10030 ? t : 10030); }
        check("12a \"fired\" in time opens Pilot also when no \"armed\" came before", good);
        lx_vb_start(&v, 100, 5000, 10000, 0); v.confirmed = true; v.ab_boot = 1; for (uint32_t s = 5000; s <= 10000 + LX_PILOT_LATE_MS; s += 10) lx_vb_service(&v, s, &o);
        check("12a no word at all: ended at Pilot's limit", v.outcome == LX_ENDED);
        /* AB's control task ran 240 ms late over the igniter: "fired" says so, Pilot waits as much longer */
        lx_ab_t a = {.boot = 1}; clean(); held = 1; lx_message_t c = {.kind = LX_COMMAND, .stamp = 100, .boot = 1, .igniter_in = 5000}; lx_ab_receive(&a, &B, &c, 0, &r); c.kind = LX_CONFIRM; lx_ab_receive(&a, &B, &c, 20, &r);
        (void)lx_ab_igniter_on(&a, 100, 5240); lx_ab_service(&a, 5240, &o); const int says = o.fired_late == 240;
        uint8_t buf[LX_SIZE]; lx_encode(&o, buf); lx_message_t d; const int wire = lx_decode(&d, buf, LX_SIZE) && d.fired_late == 240;
        lx_vb_start(&v, 100, 5000, 10000, 0); v.confirmed = true; v.ab_boot = 1; v.outcome = LX_GO; v.late = 30; lx_vb_receive(&v, &d, 5300, &x);
        check("12b a late igniter: Pilot 5 s after it, never sooner", says && wire && !lx_vb_pilot_due(&v, 10269) && lx_vb_pilot_due(&v, 10270));
        lx_vb_start(&v, 100, 5000, 10000, 0); v.confirmed = true; v.ab_boot = 1; v.outcome = LX_GO; m.boot = 2; lx_vb_receive(&v, &m, 6000, &x);
        check("12c a \"fired\" VB does not take gets no word", !v.fired && x.kind == 0); m.boot = 1;
        a = (lx_ab_t){.boot = 1}; clean(); held = 1; c.kind = LX_COMMAND; lx_ab_receive(&a, &B, &c, 0, &r); c.kind = LX_CONFIRM; lx_ab_receive(&a, &B, &c, 20, &r); (void)lx_ab_igniter_on(&a, 100, 5000); lx_ab_service(&a, 5000, &o);
        const uint32_t past = 5000 + LX_PILOT_AFTER_IGNITER_MS + LX_PILOT_LATE_MS + LX_PILOT_CLOCKS_MS;
        a.gave_up = true; lx_ab_service(&a, past - 1, &o); const int before = o.kind == LX_CONFIRMED; a.gave_up = true; lx_ab_service(&a, past, &o);
        check("12d no \"fired\" repeats after Pilot's latest time", before && o.kind == 0);
        /* after a launch the board does not stay "running" forever: 25 days on, a new Launch and the hand work as normal */
        a = (lx_ab_t){.boot = 1}; clean(); held = 1; c.kind = LX_COMMAND; lx_ab_receive(&a, &B, &c, 0, &r); c.kind = LX_CONFIRM; lx_ab_receive(&a, &B, &c, 20, &r); (void)lx_ab_igniter_on(&a, 100, 5000);
        for (uint32_t t = 5000; t <= 5000 + LX_IGNITER_END_MS; t += 10) lx_ab_service(&a, t, &o);
        const int over = a.over && a.done; const uint32_t later = 5000U + 2147483648U + 100U;
        lx_ab_by_hand(&a, true, later); const int hand = a.igniter == LX_IGNITER_YES && a.fired; lx_ab_by_hand(&a, false, later + 10);
        c = (lx_message_t){.kind = LX_COMMAND, .stamp = 200, .boot = 1, .igniter_in = 5000}; lx_ab_receive(&a, &B, &c, later + 20, &r);
        check("12e a finished launch is over for good", over && hand && r.reason == LX_OK && a.stamp == 200); }
    printf("%d failed\n", fails); return fails != 0;
}
