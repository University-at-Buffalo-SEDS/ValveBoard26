#include "launch_link.h"
#include "network_stamp.h"
#include "thread_comm.h"
#include "tx_api.h"
#include <string.h>

_Static_assert(TX_TIMER_TICKS_PER_SECOND == 1000, "the exchange counts ms in ticks");
#define IGNITER_LEAD_MS 5000U

static lx_vb_t g_vb;
static uint64_t g_key;  /* The launch in this board's own stamp order. */
static uint8_t g_acted; /* The outcome the state owner already knows. */
static bool g_own_change;

typedef struct {
    const lx_message_t *in;
    lx_message_t *out;
    uint32_t boot, now;
} Call;

/* On the wire: epoch in the top 16 bits, ms in the low 48. */
static uint64_t wire_stamp(uint64_t key) { return (uint64_t)network_stamp_epoch(key) << 48U | network_stamp_ms(key); }

static void accepted_locked(uint64_t key, uint32_t pilot_at)
{
    g_key = key;
    g_acted = LX_NONE;
    lx_vb_start(&g_vb, wire_stamp(key), pilot_at - IGNITER_LEAD_MS, pilot_at, (uint32_t)tx_time_get());
}

/* Every end of a launch on this board: ABORT, its own abort, a recovery. */
static void ended_locked(uint8_t cause)
{
    if (!g_own_change) lx_vb_cancel(&g_vb, cause, (uint32_t)tx_time_get());
}

static void act_locked(void)
{
    if (g_vb.outcome == LX_WAITING && g_vb.confirmed) thread_comm_launch_ready_locked(g_key);
    if (g_vb.outcome == g_acted) return;
    g_acted = g_vb.outcome;
    if (g_acted == LX_GO) {
        thread_comm_launch_ready_locked(g_key);
        if (!thread_comm_launch_confirmed_locked(g_key)) {
            lx_vb_cancel(&g_vb, LX_STORAGE, (uint32_t)tx_time_get());
            g_acted = g_vb.outcome;
        }
    }
    if (g_acted == LX_DENIED || g_acted == LX_ENDED) {
        g_own_change = true;
        thread_comm_launch_drop_locked(g_key);
        g_own_change = false;
    }
}

static void receive_locked(void *context)
{
    Call *c = context;
    lx_vb_receive(&g_vb, c->in, c->now, c->out);
    act_locked();
}

static void service_locked(void *context)
{
    Call *c = context;
    if (g_vb.boot == 0U) g_vb.boot = c->boot;
    lx_vb_service(&g_vb, c->now, c->out);
    act_locked();
}

void launch_link_init(void) { thread_comm_bind_launch_link(accepted_locked, ended_locked); }

bool launch_link_receive(const lx_message_t *m, uint32_t now, lx_message_t *answer)
{
    Call c = {m, answer, 0U, now};
    memset(answer, 0, sizeof *answer);
    return thread_comm_launch_visit(receive_locked, &c) != 0U;
}

bool launch_link_service(uint32_t boot, uint32_t now, lx_message_t *out)
{
    Call c = {NULL, out, boot, now};
    memset(out, 0, sizeof *out);
    return thread_comm_launch_visit(service_locked, &c) != 0U;
}

bool launch_link_running_locked(void) { return g_vb.outcome == LX_WAITING || g_vb.outcome == LX_GO; }
bool launch_link_pilot_due_locked(uint32_t now) { return lx_vb_pilot_due(&g_vb, now); }
void launch_link_pilot_opened_locked(void) { lx_vb_pilot_opened(&g_vb); g_acted = g_vb.outcome; }
