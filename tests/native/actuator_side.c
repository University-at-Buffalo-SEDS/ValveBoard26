/* The Actuator Board: its half of the launch exchange with that board's age rule, over its
 * own SEDSnet router. Old after 5 s, at most 1 s ahead; without an age not yet. */
#include "launch_exchange.h"
#include "station_link.h"
static uint64_t now, igniter_at;
static lx_ab_t ab = {.boot = 7U};
static struct { lx_message_t m; uint64_t at; } inbox[4];
static unsigned waiting;
static int held;
static uint32_t due;
static int age_of(uint64_t stamp, int64_t *age)
{
    uint8_t kind = 3;
    return link_actuator_stamp_age((uint16_t)(stamp >> 48), stamp & ((UINT64_C(1) << 48) - 1U), &kind, age) == 0 && kind == 0;
}
static uint8_t admit(void *c, uint64_t stamp)
{
    int64_t age = 0; (void)c;
    if (!age_of(stamp, &age)) return LX_BUSY;
    return age > 5000 ? LX_TOO_OLD : age < -1000 ? LX_CLOCK : LX_OK;
}
static bool arm(void *c, uint64_t stamp, uint32_t at) { (void)c; (void)stamp; held = 1; due = at; return true; }
static void disarm(void *c, uint64_t stamp) { (void)c; (void)stamp; held = 0; }
static uint8_t since(void *c, uint64_t stamp, uint32_t *age)
{
    int64_t a = 0; (void)c;
    if (!age_of(stamp, &a)) return LX_SINCE_NO;
    *age = a > 0 ? (uint32_t)a : 0U;
    return a > 5000 ? LX_SINCE_OVER : LX_SINCE_YES;
}
static void send(const lx_message_t *m)
{
    uint8_t bytes[LX_SIZE];
    if (!m->kind) return;
    uint64_t ids[8]; const int n = link_exchange_pending(LINK_ACTUATOR, ids, 8);
    for (int i = 0; i < n; i++) link_exchange_complete(LINK_ACTUATOR, ids[i]);
    lx_encode(m, bytes); (void)link_exchange_send(LINK_ACTUATOR, bytes, sizeof bytes);
}
int actuator_deliver(const LinkPacket *p)
{
    if (waiting < 4 && lx_decode(&inbox[waiting].m, p->payload, (uint32_t)p->payload_len)) inbox[waiting++].at = now;
    return 0;
}
void actuator_run(uint64_t ms)
{
    static const lx_ab_board_t board = {.admit = admit, .arm = arm, .disarm = disarm, .stop = disarm, .since = since};
    lx_message_t out;
    now = ms;
    for (unsigned i = 0; i < waiting; i++) {
        const uint64_t late = now - inbox[i].at;
        inbox[i].m.igniter_in = late < inbox[i].m.igniter_in ? (uint16_t)(inbox[i].m.igniter_in - late) : 0U;
        lx_ab_receive(&ab, &board, &inbox[i].m, (uint32_t)now, &out); send(&out);
    }
    waiting = 0;
    lx_ab_service(&ab, (uint32_t)now, &out); send(&out);
    if (held && !igniter_at && (int32_t)((uint32_t)now - due) >= 0 && lx_ab_igniter_on(&ab, ab.stamp, (uint32_t)now)) igniter_at = now;
}
uint64_t actuator_igniter_at(void) { return igniter_at; }
