/* Launches over a link with a given time from a message to its answer, changing or not, with loss.
 * Boards 1 % apart, the Launch taken at once. Each line: launches that went through, latest igniter, shortest and longest lead.
 * The lead is 5 s on the Valve Board's clock, never shorter, longer by at most LX_CLOCK_LIMIT_MS; above that limit the launch is denied. */
#include "launch_exchange.h"
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
typedef struct { int at, to; lx_message_t m; } Pkt;
static Pkt q[512]; static int nq; static unsigned sd = 1;
static int rnd(int n) { sd = sd * 1103515245u + 12345u; return (int)((sd >> 16) % (unsigned)n); }
static bool held; static uint32_t due; static int total, change, loss, T;
static uint8_t admit(void *c, uint64_t s) { (void)c; (void)s; return 0; }
static bool arm(void *c, uint64_t s, uint32_t at) { (void)c; (void)s; held = true; due = at; return true; }
static void disarm(void *c, uint64_t s) { (void)c; (void)s; held = false; }
static uint8_t since(void *c, uint64_t s, uint32_t *age) { (void)c; (void)s; *age = (uint32_t)T; return LX_SINCE_YES; }
static const lx_ab_board_t B = {.admit = admit, .arm = arm, .disarm = disarm, .stop = disarm, .since = since};
static void send(int to, const lx_message_t *m)
{
    if (!m->kind || rnd(100) < loss || nq == 512) return;
    q[nq++] = (Pkt){T + (change ? rnd(total / 2 + 1) : total / 2), to, *m};
}
int main(void)
{
    static const int times[] = {2, 20, 50, 100, 200, 300, 400, 480, 500, 600, 1000, 2000};
    int bad = 0;
    for (unsigned i = 0; i < sizeof times / sizeof *times; i++) for (change = 0; change < 2; change++) for (loss = 0; loss <= 60; loss += 20) {
        int through = 0, alone = 0, latest = 0, lead = 99999, longest = 0, shown = 0; total = times[i];
        const int N = 400;
        for (int n = 0; n < N; n++) {
            lx_vb_t v = {.boot = 1}; lx_ab_t a = {.boot = 1}; lx_message_t o; int on = -1, pilot = -1; nq = 0; held = false;
            const double fv = n & 1 ? 1.01 : 0.99, fa = n & 2 ? 1.01 : 0.99;
            lx_vb_start(&v, 100, 5000, 10000, 0);
            for (T = 0; T < 12000; T++) {
                const uint32_t tv = (uint32_t)(T * fv), ta = (uint32_t)(T * fa);
                for (int k = 0; k < nq;) if (q[k].at <= T) { const Pkt p = q[k]; q[k] = q[--nq];
                    if (p.to) { lx_ab_receive(&a, &B, &p.m, ta, &o); send(0, &o); } else { lx_vb_receive(&v, &p.m, tv, &o); send(1, &o); } } else k++;
                lx_vb_service(&v, tv, &o); send(1, &o); lx_ab_service(&a, ta, &o); send(0, &o);
                if (held && on < 0 && (int32_t)(ta - due) >= 0 && lx_ab_igniter_on(&a, 100, ta)) on = T;
                if (pilot < 0 && lx_vb_pilot_due(&v, tv)) { pilot = T; lx_vb_pilot_opened(&v); }
            }
            if (pilot >= 0 && on < 0) { printf("Pilot without igniter\n"); return 1; }
            through += pilot >= 0; alone += pilot < 0 && on >= 0; if (on > latest) latest = on; if (pilot >= 0 && pilot - on < lead) lead = pilot - on; if (pilot >= 0 && pilot - on > longest) longest = pilot - on;
            if (v.answer_max > shown) shown = v.answer_max;
        }
        printf("answer %s%4d ms, loss %2d %%: %3d of %d through, igniter alone %d, latest igniter %4d, lead %4d to %4d, longest answer shown %d\n",
               change ? "up to " : "always", times[i], loss, through, N, alone, latest, through ? lead : 0, longest, shown);
        /* 1 % per board: up to about 150 ms over 5 s in either direction */
        if (latest > 5000 + LX_CLOCK_LIMIT_MS + 150 || (through && (lead < 5000 - 150 || longest > 5000 + LX_CLOCK_LIMIT_MS + 150))) bad = 1;
        if (alone) bad = 1;
        if (loss <= 20 && times[i] <= 200 && through != N) bad = 1;
        if (!change && times[i] > LX_CLOCK_LIMIT_MS + 150 && through) bad = 1; /* always slower than the limit and the clocks: denied */
    }
    printf(bad ? "FAIL\n" : "ok\n"); return bad;
}
