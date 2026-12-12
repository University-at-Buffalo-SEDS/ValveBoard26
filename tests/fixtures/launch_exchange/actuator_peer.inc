/* The Actuator Board: the same module in its other role, without delay, over the
 * production launch_link.c of this board. peer_pass() runs with every control pass. */
static lx_ab_t peer = {.boot = 7U};
static uint8_t peer_admit(void *c, uint64_t s) { (void)c; (void)s; return LX_OK; }
static bool peer_arm(void *c, uint64_t s, uint32_t at) { (void)c; (void)s; (void)at; return true; }
static void peer_disarm(void *c, uint64_t s) { (void)c; (void)s; }
static uint8_t peer_since(void *c, uint64_t s, uint32_t *age) { (void)c; (void)s; (void)age; return LX_SINCE_YES; }
static void peer_pass(void)
{
    static const lx_ab_board_t board = {.admit = peer_admit, .arm = peer_arm, .disarm = peer_disarm, .stop = peer_disarm, .since = peer_since};
    const uint32_t now = (uint32_t)tx_time_get();
    for (unsigned i = 0U; i < 4U; ++i) {
        lx_message_t out, answer, again;
        assert(launch_link_service(5U, now, &out));
        if (out.kind == 0U) break;
        lx_ab_receive(&peer, &board, &out, now, &answer);
        if (answer.kind != 0U) assert(launch_link_receive(&answer, now, &again));
    }
    /* Its sequence switches the igniter on at its time and tells this board at once ("fired"), as the real board does. */
    if (peer.state == LX_AB_ARMED && !peer.fired && (int32_t)(now - peer.igniter_at) >= 0) (void)lx_ab_igniter_on(&peer, peer.stamp, now);
    lx_message_t told, ack;
    lx_ab_service(&peer, now, &told);
    if (told.kind != 0U && launch_link_receive(&told, now, &ack) && ack.kind != 0U) lx_ab_receive(&peer, &board, &ack, now, &told);
}
