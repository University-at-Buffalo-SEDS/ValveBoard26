/* Random launches: loss, delay, repeats, wrong order, cuts, resets, aborts on either board, igniter on or off by hand, drift,
 * and the control task of either board standing still at any moment. The receiving task goes on meanwhile. */
#include "launch_exchange.h"
#include <assert.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
typedef struct { uint32_t at; uint8_t b[LX_SIZE]; } Pkt;
static Pkt q[2][512]; static int nq[2]; static uint64_t sd; static unsigned rnd(unsigned n) { sd ^= sd << 13; sd ^= sd >> 7; sd ^= sd << 17; return (unsigned)(sd % n); }
static uint32_t T; static int cut_from, cut_to, loss, dup, maxd; static uint32_t tickV, tickA; static double fV, fA, aV, aA;
static lx_vb_t V; static lx_ab_t A; static int posted, seq, ign, everon, aborted; static uint32_t ign_at; static uint64_t seqstamp, abstart;
static void send(int to, const lx_message_t *m) { if (!m->kind) return; for (int c = 0; c <= (int)(rnd(100) < (unsigned)dup); c++) { if ((int)T >= cut_from && (int)T < cut_to) return; if (rnd(100) < (unsigned)loss) continue; assert(nq[to] < 512); Pkt *p = &q[to][nq[to]++]; p->at = T + 2 + rnd((unsigned)maxd); lx_encode(m, p->b); } }
static uint8_t admit(void *c, uint64_t s) { (void)c; return T > 5000 ? LX_TOO_OLD : aborted ? LX_ABORT_LINK : s < abstart ? LX_RESTARTED : 0; }
static bool arm(void *c, uint64_t s, uint32_t at) { (void)c; if (aborted) return false; if (seq && seqstamp == s) return true; posted = 1; seqstamp = s; ign_at = at; return false; } /* the control task takes it later */
static void disarm(void *c, uint64_t s) { (void)c; if (seqstamp == s) posted = seq = ign = 0; }
static uint8_t since(void *c, uint64_t s, uint32_t *age) { (void)c; *age = T; return s < abstart ? LX_SINCE_NO : T > 5000 ? LX_SINCE_OVER : LX_SINCE_YES; }
static const lx_ab_board_t B = {.admit = admit, .arm = arm, .disarm = disarm, .stop = disarm, .since = since};
static unsigned long n[12], denied_no; static int trace; static lx_message_t o_;
static void launch(unsigned long id, int fault) {
    memset(q, 0, sizeof q); nq[0] = nq[1] = 0; T = 0; const uint32_t bootV = V.boot ? V.boot : 1, bootA = A.boot ? A.boot : 1; V = (lx_vb_t){.boot = bootV}; /* AB keeps its memory of older launches */
    A.boot = bootA; posted = seq = ign = everon = aborted = 0; abstart = 0; loss = fault ? (int)rnd(4) * 20 : 0; dup = fault ? (int)rnd(30) : 0; maxd = fault ? 1 + (int)rnd(rnd(4) ? 400 : 2500) * (rnd(3) == 0) : 3; if (maxd < 1) maxd = 1;
    cut_from = cut_to = -1; if (fault && rnd(2)) { cut_from = (int)rnd(10500); cut_to = cut_from + (int)rnd(12000); }
    const int keep_loss = loss, keep_maxd = maxd, keep_to = cut_to;
    fV = 1 + ((int)rnd(21) - 10) / 1000.0; fA = 1 + ((int)rnd(21) - 10) / 1000.0;
    int ev = fault ? (int)rnd(9) : 0; int hand = 0, hand_counts = 0; const uint32_t hand_for = 1 + rnd(5000);
    /* control task standing still: short anywhere, long up to the watchdog, or around 5 s and 10 s */
    uint32_t hf[2] = {~0u, ~0u}, ht[2] = {0, 0}; if (fault) for (int b = 0; b < 2; b++) if (rnd(3) == 0) { const unsigned k = rnd(3); hf[b] = k == 0 ? rnd(12000) : k == 1 ? 4000 + rnd(1200) : 9000 + rnd(1200); ht[b] = hf[b] + (rnd(2) ? rnd(300) : rnd(15400)); }
    int late = 0, said_no = 0; const uint32_t ask = fault ? rnd(40000) : 39999, when = rnd(14000), start = rnd(fault ? 4000 : 300); int cause = 0; const uint64_t stamp = (uint64_t)id * 100000u + 1; int pilot = -1, on = -1, started = 0, off_by_rule = 0; uint32_t vabort = 0; int pilot_without = 0, report_late = 0;
    for (T = 0; T < 40000; T++) { aV += fV; aA += fA; tickV = (uint32_t)(uint64_t)aV; tickA = (uint32_t)(uint64_t)aA; lx_message_t m, o; if (T > 20000) { cut_to = -1; loss = 0; maxd = 3; }
        if (!started && T >= start && !(ev == 2 && T > when)) { started = 1; lx_vb_start(&V, stamp, tickV + 5000 - T, tickV + 10000 - T, tickV); }
        if (ev && T == when) { cause = ev;
            if (ev == 1) { posted = seq = ign = 0; A = (lx_ab_t){.boot = A.boot + 1}; abstart = stamp + T; } /* AB reset */
            if (ev == 2) { V = (lx_vb_t){.boot = V.boot + 1}; }                                  /* VB reset */
            if (ev == 3) { lx_vb_cancel(&V, LX_ABORT_OPERATOR, tickV); vabort = T; }             /* ABORT heard by VB only */
            if (ev == 4) { posted = seq = ign = 0; aborted = 1; lx_ab_cancel(&A, LX_ABORT_OPERATOR, tickA); } /* heard by AB only */
            if (ev == 5 && A.state != LX_AB_ARMED) { aborted = 1; lx_ab_cancel(&A, LX_ABORT_LINK, tickA); } /* AB's own abort, off once armed */
            if (ev == 6 && V.outcome == LX_WAITING) { lx_vb_cancel(&V, LX_ABORT_LINK, tickV); vabort = T; } /* VB's own abort, off once GO */
            if (ev == 7 && (seq || posted)) { posted = seq = ign = 0; lx_ab_cancel(&A, LX_IGNITER_OFF, tickA); }
            if (ev == 8) { hand = 1; hand_counts = started && A.ended < stamp; lx_ab_by_hand(&A, true, tickA); } }
        if (hand && T == when + hand_for) { hand = 0; lx_ab_by_hand(&A, false, tickA); }
        const int runV = !(T >= hf[0] && T < ht[0]), runA = !(T >= hf[1] && T < ht[1]);    /* igniter off by hand */
        for (int s = 0; s < 2; s++) for (int i = 0; i < nq[s];) if (q[s][i].at <= T) { Pkt p = q[s][i]; q[s][i] = q[s][--nq[s]]; assert(lx_decode(&m, p.b, LX_SIZE)); if (trace) printf("%u %s hears kind %u state %u reason %02x\n", T, s ? "AB" : "VB", m.kind, m.ab_state, m.reason); if (s) { lx_ab_receive(&A, &B, &m, tickA, &o); send(0, &o); } else { lx_vb_receive(&V, &m, tickV, &o); send(1, &o); } } else i++;
        if (runA && posted && rnd(3) == 0) { posted = 0; seq = 1; }
        /* as launch_link.c: a late igniter stays off and ends the launch */
        if (runA && seq && !ign && A.state == LX_AB_ARMED && !A.over && A.stamp == seqstamp && lx_ab_igniter_late(&A, tickA)) { lx_ab_cancel(&A, LX_TOO_LATE, tickA); posted = seq = 0; }
        if (runA && seq && !ign && (int32_t)(tickA - ign_at) >= 0 && (int32_t)(tickA - ign_at) < 10000 && lx_ab_igniter_on(&A, seqstamp, tickA)) { ign = 1; if (on < 0) on = (int)T; everon = 1; if (tickA - ign_at > 20) late = 1; }
        if (runA && seq && (int32_t)(tickA - ign_at) >= 10000) { seq = ign = 0; off_by_rule = 1; }
        if (runV) { lx_vb_service(&V, tickV, &o); send(1, &o); } if (runA) { lx_ab_service(&A, tickA, &o); send(0, &o); }
        if (runV && lx_vb_pilot_due(&V, tickV)) { pilot = (int)T; pilot_without = !ign; report_late = (int32_t)(tickV - V.pilot_at) > (int32_t)V.late + (int32_t)V.fired_late + 1; lx_vb_pilot_opened(&V); }
        if (T == ask || T == 39999) { lx_ab_query(&A, &B, stamp, tickA, &o); if (o.igniter == LX_IGNITER_NO) said_no = 1; } /* the station asks AB */
        if (started && V.stamp == stamp) { lx_vb_report(&V, &o); if (o.igniter == LX_IGNITER_NO) said_no = 1; }
        if (said_no && everon) { printf("launch %lu event %d at %u: \"igniter no\" is wrong at %u\n", id, ev, when, T); exit(1); }
        /* ABORT at VB, link good: igniter off at once (50 ms) */
        if (vabort && !fault) assert(T < vabort + 50 || !ign);
        if (V.outcome == LX_DENIED && everon) { printf("launch %lu event %d at %u: DENIED although the igniter was on\n", id, ev, when); exit(1); } }
    if (V.outcome == LX_DENIED && cause != 1 && cause != 2 && cause != 8) { lx_vb_report(&V, &o_); if (o_.igniter != LX_IGNITER_NO || o_.flags) { printf("launch %lu event %d: denied, AB answered, but no final \"no\"\n", id, ev); exit(1); } n[0] += 0; denied_no++; }
    if (said_no && hand_counts) { printf("launch %lu at %u: \"igniter no\" although it was on by hand\n", id, when); exit(1); }
    if (V.outcome == LX_DENIED && hand_counts) { printf("launch %lu at %u: DENIED although the igniter was on by hand\n", id, when); exit(1); }
    const int hungA = hf[1] != ~0u && ht[1] > hf[1], hungV = hf[0] != ~0u && ht[0] > hf[0]; if (pilot > 10150) n[8]++; if (late) n[9]++;
    if (pilot >= 0 && pilot_without && cause != 1 && cause != 4 && cause != 7 && (hungA || hungV)) { n[on > pilot ? 10 : 11]++; n[4]--; }
    const int told = keep_loss == 0 && keep_maxd <= 3 && when < 9700 && (cut_from < 0 || keep_to <= (int)when || cut_from >= 9950 || (keep_to < 9700)); /* the link was good long enough for AB to tell VB */
    if (pilot >= 0 && pilot_without && (cause == 1 || cause == 4 || cause == 7) && told && !hungA && !hungV) { printf("launch %lu event %d at %u: AB could tell, Pilot opened all the same\n", id, ev, when); exit(1); }
    if (pilot >= 0 && on < 0 && cause != 1 && cause != 4 && cause != 7 && !hungA && !hungV) { printf("launch %lu event %d at %u: Pilot without igniter\n", id, ev, when); exit(1); }
    if (pilot >= 0 && pilot_without) { n[cause == 1 ? 5 : cause == 7 ? 6 : cause == 4 ? 7 : 4]++; if (cause != 1 && cause != 7 && cause != 4 && !hungA && !hungV) { printf("launch %lu event %d at %u: igniter off when Pilot opened\n", id, ev, when); exit(1); } }
    if (V.cancel || A.tell) { if (ev != 2 && ev != 1) { printf("launch %lu event %d: cancel never answered\n", id, ev); exit(1); } }
    if (V.outcome == LX_WAITING || V.outcome == LX_GO) { printf("launch %lu: left open\n", id); exit(1); }
    /* Igniter to Pilot: 5 s on the Valve Board's clock, up to LX_CLOCK_LIMIT_MS longer; boards 1 % apart. Never shorter, also when a
     * control task stood still (AB's "fired" says how late it fired). AB's "fired" that came after that time opens Pilot on its
     * arrival, at most LX_PILOT_LATE_MS after Pilot's time; a Valve Board that stood still may open later. */
    if (pilot >= 0 && on >= 0 && (pilot - on < 5000 - 150 || (!hungV && pilot - on > 5000 + (report_late ? (int)LX_PILOT_LATE_MS : LX_CLOCK_LIMIT_MS) + 150))) { printf("launch %lu event %d at %u: igniter %d Pilot %d\n", id, ev, when, on, pilot); exit(1); }
    if (on > 5000 + LX_CLOCK_LIMIT_MS + 150 && !hungA) { printf("launch %lu event %d at %u: igniter at %d\n", id, ev, when, on); exit(1); }
    if (!fault) { if (pilot < 0 || on < 0 || abs(on - 5000) > 120 || abs(pilot - 10000) > 110 || V.outcome != LX_PILOT_OPENED) { printf("launch %lu: good launch lost or off: igniter %d Pilot %d\n", id, on, pilot); exit(1); } }
    if (ign || seq) { printf("launch %lu: igniter still on\n", id); exit(1); } (void)off_by_rule;
    n[on >= 0 ? pilot >= 0 ? 0 : 2 : pilot >= 0 ? 3 : 1]++; }
int main(int c, char **v) { sd = 88172645463325252ull ^ (c > 2 ? strtoull(v[2], 0, 0) * 2654435761u : 0); aV = 4294000000.0; aA = 4293000000.0; const unsigned long N = strtoul(v[1], 0, 0); (void)c;
    for (unsigned long i = 1; i <= N; i++) launch(i, 0); printf("no fault: %lu launches, both %lu\n", N, n[0]); memset(n, 0, sizeof n);
    for (unsigned long i = N + 1; i <= 11 * N; i++) launch(i, 1);
    printf("faults: %lu launches: both %lu, neither %lu, igniter only %lu, Pilot only %lu\n  igniter already off when Pilot opened: AB restarted and silent %lu, off by hand and silent %lu, ABORT at AB only and silent %lu\n  a control task stood still: Pilot late %lu, igniter late %lu, Pilot before the igniter %lu, Pilot with the igniter off or never on %lu\n", 10 * N, n[0], n[1], n[2], n[3], n[5], n[6], n[7], n[8], n[9], n[10], n[11]); return 0; }
