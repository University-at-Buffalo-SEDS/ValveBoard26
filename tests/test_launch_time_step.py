"""Launch, igniter and Pilot times across link losses and steps of the network time.

The production handlers, state owner, safety check and Launch sequence of this board
run behind real SEDSnet routers (tests/native/station_link.c): stamps, their age,
time sync, retries and delivery order are SEDSnet's."""
import os
import pathlib
import re
import subprocess
import unittest

import test_link_loss
import test_pilot_refusal
from native_sdk import prepare_native_sdk
from test_launch_abort_policy import function

ROOT = pathlib.Path(__file__).resolve().parents[1]
AGE = test_pilot_refusal.STUBS[test_pilot_refusal.STUBS.index('static uint64_t station_ms;'):]
AGE = AGE[:AGE.index('static int32_t seds_pkt_get_u8')]
STUBS = test_pilot_refusal.STUBS.replace(AGE, r"""
#include <stdio.h>
#include "station_link.h"
static uint8_t age_kind; static int64_t age_ms;
typedef struct { uint8_t state, is_reference, holding, last_step_reason; uint32_t last_sample_age_ms, last_step_age_ms; } SedsTimeSyncStatus;
static SedsResult seds_router_get_timesync_status(void *r, SedsTimeSyncStatus *s) {
    (void)r; return link_board_status(&s->state, &s->is_reference, &s->holding, &s->last_step_reason, &s->last_sample_age_ms, &s->last_step_age_ms);
}
static SedsResult seds_router_network_stamp_age_ms(void *r, uint16_t e, uint64_t t, uint8_t *k, int64_t *a) {
    (void)r; const int s = link_board_stamp_age(e, t, k, a); age_kind = *k; age_ms = *a; return s;
}
""").replace('SEDS_DT_WARNING = 7', 'SEDS_DT_WARNING = 7, SEDS_DT_ABORT = 8').replace(
    'const uint8_t *payload; size_t payload_len;', 'const uint8_t *payload; size_t payload_len, data_size; const uint32_t *endpoints; size_t num_endpoints;').replace(
    'const SedsPacketView *p) { (void)r; (void)p; return false; }', 'const SedsPacketView *p) { (void)r; (void)p; return true; }')
STUBS = STUBS.replace('static void launch_network_handle(const SedsPacketView *p) { (void)p; }\n', '')
STUBS += r"""
enum { SEDS_EP_ACTUATOR_BOARD = 1 };
typedef struct { uint64_t packet_id; uint32_t data_type; } SedsReliablePendingRow;
static unsigned sdk_full, exchanges; /* Refused sends left; queued ones. */
static int telemetry_router_enter(void) { return 1; }
static int telemetry_router_leave(void) { return 1; }
uint64_t board_recovery_boot_current(void) { return 5; }
void launch_network_handle(const SedsPacketView *packet);
static SedsResult seds_router_get_network_time_ms_with_epoch(void *r, uint64_t *t, uint16_t *e) { (void)r; return link_board_time(t, e); }
static int32_t seds_router_copy_reliable_pending(void *r, uint32_t from, SedsReliablePendingRow *rows, uint32_t size) {
    uint64_t ids[8]; (void)r; (void)from; const int n = link_exchange_pending(LINK_VALVE, ids, size < 8U ? (int)size : 8);
    for (int i = 0; i < n; i++) rows[i] = (SedsReliablePendingRow){ids[i], SEDS_DT_LAUNCH_EXCHANGE};
    return n;
}
static SedsResult seds_router_complete_reliable(void *r, uint64_t id) { (void)r; link_exchange_complete(LINK_VALVE, id); return SEDS_OK; }
/* The harness carries sender names as text; the router also matches "@addr:<n>" wire identities. */
static bool seds_router_sender_matches_station(void *r, const char *s, size_t n, const char *h, size_t hn) {
    (void)r; return s && n == hn && memcmp(s, h, hn) == 0;
}
static SedsResult seds_router_transmit_message_queue(void *r, const SedsPacketView *p) {
    (void)r; assert(p->ty == SEDS_DT_LAUNCH_EXCHANGE && p->num_endpoints == 1 && *p->endpoints == SEDS_EP_ACTUATOR_BOARD);
    if (sdk_full) { sdk_full--; return SEDS_IO; }
    const int s = link_exchange_send(LINK_VALVE, p->payload, p->payload_len); exchanges += !s; return s;
}
"""
NETWORK = re.sub(r'(?m)^#include "(?:launch_network|board_recovery_boot|launch_link|sedsnet_config|telemetry|tx_api)\.h"$|^extern .*$', '',
                 (ROOT / 'Core/Src/launch_network.c').read_text())
STUBS += 'static uint8_t board_recovery_automatic_is_stale(const SedsPacketView *p) { (void)p; return 0; }\n'

MAIN = r"""
#define UNIX UINT64_C(1794183589988)
static unsigned seed, heartbeats, launches, aborts, abort_first;
static uint64_t pressed, launch_at, abort_at, pilot_at;
static uint64_t link_jitter;
uint64_t link_delay(int board_link) {
    if (!board_link || !link_jitter) return 10;
    seed = seed * 1103515245u + 12345u; return (link_jitter < 100 ? 2 : 10) + (seed >> 16) % link_jitter;
}
int link_deliver(const LinkPacket *q) {
    const SedsPacketView p = {.ty = q->type == LINK_HEARTBEAT ? SEDS_DT_HEARTBEAT : q->type == LINK_ABORT ? SEDS_DT_ABORT :
            q->type == LINK_EXCHANGE ? SEDS_DT_LAUNCH_EXCHANGE : SEDS_DT_VALVE_COMMAND, .sender = q->sender, .sender_len = q->sender_len, .payload = q->payload, .payload_len = q->payload_len, .timestamp = q->timestamp, .time_epoch = q->time_epoch};
    if (q->type == LINK_HEARTBEAT) { heartbeats++; const int h = Heartbeat_handler(&p, 0); return h ? h : control_packet_handler(&p, 0); } /* Both endpoints. */
    if (q->type == LINK_EXCHANGE) return control_packet_handler(&p, 0);
    if (q->type == LINK_ABORT) { if (!aborts++) { abort_at = now_ms; abort_first = !launches; } return Abort_handler(&p, 0); }
    const int s = Valve_Command_handler(&p, 0);
    if (!launches++) launch_at = now_ms;
    printf("  Launch at %llu ms after the press: kind %u, age %lld ms, %s\n", (unsigned long long)(now_ms - pressed), age_kind,
           (long long)age_ms, g_accepted_launch.phase != LAUNCH_NONE ? "accepted" : s ? "try again" : "refused");
    return s;
}
static int beating = 1;
static uint64_t main_delay; /* The control thread runs this long after an acceptance. */
static void until(uint64_t ms) {
    static const uint8_t none;
    while (now_ms < ms) {
        now_ms += 10;
        if (beating && now_ms % 500 == 0) link_station_send(LINK_HEARTBEAT, &none, 0);
        link_poll(now_ms); launch_network_service(); safety_check_heartbeat(); safety_check_continuity();
        actuator_run(now_ms);
        thread_comm_msg_t m; uint32_t e;
        if (main_delay && g_accepted_launch.phase != LAUNCH_NONE) { main_delay -= main_delay < 10 ? main_delay : 10; continue; }
        service_link_refusals(); service_launch_sequence_request();
        while (thread_comm_receive_owned(&m, &e) == TX_SUCCESS) handle_command(m, e);
        if (!aborted()) service_launch_sequence();
        if (pilot_port.ODR && !pilot_at) pilot_at = now_ms;
    }
}
static void press(LinkType type) {
    static const uint8_t launch = CMD_SEQUENCE;
    static const char stop[] = "SEDS_MANUAL_ABORT_V1:K";
    if (type == LINK_COMMAND) { pressed = now_ms; link_station_send(type, &launch, 1); }
    else link_station_send(type, (const uint8_t *)stop, sizeof stop - 1);
}
/* The igniter 5 s before Pilot, or nothing at all. */
static void lead(void) {
    const uint64_t on = actuator_igniter_at();
    printf("  igniter %lld, Pilot %lld ms after the press, %u exchange messages, %u warnings\n", on ? (long long)(on - pressed) : -1LL,
           pilot_at ? (long long)(pilot_at - pressed) : -1LL, exchanges, warnings);
    if (!on && !pilot_at) return;
    /* Whatever the clocks say: 5 s, never shorter, longer only by the time AB's igniter may be late (LX_CLOCK_LIMIT_MS). */
    assert(on && pilot_at && pilot_at >= on + 4950 && pilot_at <= on + 5000 + LX_CLOCK_LIMIT_MS + 50);
}
static void step(int64_t by) {
    uint64_t t; uint16_t before, after;
    link_station_stamp(&t, &before); link_station_time((uint64_t)((int64_t)t + by)); link_station_stamp(&t, &after);
    assert(after > before);
}
int main(int argc, char **argv) { /* schema, case, state, step in s (0 none), then per case */
    assert(argc >= 6); setvbuf(stdout, 0, _IONBF, 0);
#define CASE(name) (!strcmp(argv[2], name))
    const uint8_t state = (uint8_t)atoi(argv[3]);
    const int64_t by = atoll(argv[4]) * 1000;
    const uint64_t gap = (uint64_t)atoll(argv[5]);
    TX_BYTE_POOL pool = {0};
    assert(thread_comm_init(&pool) == 0);
    (void)read_outputs; (void)prepare; (void)beat; (void)run_to; (void)tick; (void)relief; (void)pilot; (void)outputs; (void)control_packet_handler;
    board_recovery_bind_owner(recovery_read_outputs, recovery_prepare_outputs, finish);
    launch_link_init(); assert(thread_comm_bind_launch_stop(launch_stop_locked) == 0);
    boot_outputs(); pilot_port.ODR = 0;
    assert(thread_comm_set_flight_state(state) == 0);
    link_open(argv[1], UNIX);
    if (!CASE("boot")) until(20000);
    no_servo_close(); dump_servo_close();
    if (CASE("healthy")) { /* Step, gap ms later the Launch. */
        if (argc > 6) { link_jitter = (uint64_t)atoll(argv[7]); seed = (unsigned)atoi(argv[6]); until(30000 + seed * 70); }
        if (by) step(by);
        until(now_ms + gap); press(LINK_COMMAND); until(now_ms + 13000); lead();
        if (link_jitter > 100 && !pilot_at) { assert(launches && warnings == 1 && !board_launch_latch_is_set()); link_close(); return 0; }
        assert(launches && g_launch_sequence_start_count == 1 && !refusals && !warnings && !aborted());
        /* 10 s after the press as this board's network clock dates it, up to LX_CLOCK_LIMIT_MS later to keep the 5 s lead;
         * here the board's clock is up to 0.3 s behind the station's after the step. */
        assert(pilot_at >= pressed + 9900 && pilot_at <= pressed + 10500 + LX_CLOCK_LIMIT_MS);
    } else if (CASE("lost")) { /* Cut, 0.5 s later the step, the Launch 0.5 s after that, back gap ms after the press. */
        link_cut(LINK_VALVE); until(now_ms + 500); if (by) step(by);
        until(now_ms + 500); press(LINK_COMMAND); until(pressed + gap); link_cut(0); until(pressed + 30000);
        if (!launches) puts("  Launch never delivered");
        if (launches && launch_at - pressed > 5000) assert(!board_launch_latch_is_set() && !pilot_at && !g_launch_sequence_start_count);
        lead(); assert(!launches || aborted() || !warnings == !!pilot_at);
        const uint64_t opened = pilot_at; /* Under 5 s old it is a valid Launch. */
        press(LINK_ABORT); until(now_ms + 1000); assert(aborts && aborted() && pilot_at == opened); /* Also after a refusal. */
    } else if (CASE("again")) { /* After the return: a new Launch, gap ms later. */
        link_cut(LINK_VALVE); until(now_ms + 500); if (by) step(by);
        until(now_ms + 3500); link_cut(0); until(now_ms + gap); press(LINK_COMMAND); until(now_ms + 13000);
        printf("  heartbeats %u\n", heartbeats);
        assert(launches && g_launch_sequence_start_count == 1 && pilot_at && !warnings);
    } else if (CASE("back")) { /* Boards cut for a time, the step 0.5 s into it; the Launch gap ms after the return. */
        assert(argc == 8);
        const uint64_t from = now_ms;
        link_cut(atoi(argv[6])); until(from + 500); if (by) step(by);
        until(from + (uint64_t)atoll(argv[7])); link_cut(0); until(now_ms + gap); press(LINK_COMMAND); until(pressed + 20000);
        lead(); assert(aborted() || !warnings == !!pilot_at);
    } else if (CASE("abort")) { /* Cut, Launch, ABORT 1 s later, back gap ms after the Launch. */
        link_cut(LINK_VALVE); until(now_ms + 500); if (by) step(by);
        press(LINK_COMMAND); until(now_ms + 1000); press(LINK_ABORT); until(pressed + gap); link_cut(0); until(pressed + 15000);
        printf("  ABORT %s the Launch: ABORT at %lld ms, Launch at %lld ms after the press, Pilot %s\n",
               abort_first ? "before" : "after", aborts ? (long long)(abort_at - pressed) : -1LL,
               launches ? (long long)(launch_at - pressed) : -1LL, pilot_at ? "OPENED" : "never open");
        assert(!pilot_at && (aborted() || (!aborts && !launches))); /* Both given up by SEDSnet after 4.8 s. */
    } else if (CASE("boot")) { /* The board starts without network time, the old Launch is the first thing it hears. */
        link_cut(LINK_VALVE); until(500); press(LINK_COMMAND); until(pressed + gap); link_cut(0); until(pressed + 15000);
        lead(); assert(!pilot_at || launch_at <= pressed + 5000);
    } else if (CASE("slow")) { /* Boards that get the new time only vb and ab ms after the step; control thread late by main_delay. */
        assert(argc == 9);
        const uint64_t from = now_ms, at[2] = {(uint64_t)atoll(argv[6]), (uint64_t)atoll(argv[7])};
        main_delay = (uint64_t)atoll(argv[8]);
        link_hold_time(LINK_VALVE | LINK_ACTUATOR); step(by);
        while (now_ms < from + gap + 20000) {
            if (now_ms == from + gap) press(LINK_COMMAND);
            link_hold_time((now_ms < from + at[0] ? LINK_VALVE : 0) | (now_ms < from + at[1] ? LINK_ACTUATOR : 0));
            until(now_ms + 10);
        }
        lead(); assert(!warnings == !!pilot_at);
    } else if (CASE("full")) { /* This board cannot queue its next gap messages. */
        sdk_full = (unsigned)gap; press(LINK_COMMAND); until(now_ms + 20000);
        lead(); assert(warnings == !pilot_at); if (warnings) assert(strstr(warning, "not confirmed by the Actuator Board"));
    } else assert(!"case");
    link_close(); return 0;
}
"""


class LaunchTimeStepTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        sdk = prepare_native_sdk(ROOT)
        include = pathlib.Path(sdk['header']).parent
        telemetry = (ROOT / 'Core/Src/telemetry.c').read_text()
        stubs = (STUBS, *(function(telemetry, n) for n in (
            'Abort_handler',)), NETWORK)
        prefix = test_link_loss.HARNESS.split('int main(')[0]
        test_pilot_refusal.build(cls, prefix + MAIN, stubs, [
            '-I' + str(ROOT / 'tests/native'), '-idirafter', str(include), str(ROOT / 'tests/native/station_link.c'),
            os.environ.get('ACTUATOR_OBJECT') or str(ROOT / 'tests/native/actuator_side.c'),
            sdk['archive'], '-lpthread', '-lm', '-ldl'])

    def run_case(self, *args):
        with self.subTest(args=args):
            r = subprocess.run([str(self.exe), str(ROOT / 'config/sedsnet.json'), *map(str, args)],
                               capture_output=True, text=True, timeout=120)
            print(*args, '\n' + r.stdout, end='')
            self.assertEqual(r.returncode, 0, r.stdout + r.stderr)

    def test_a_launch_on_a_healthy_link_is_never_refused(self):
        for by in (0, -14400, 13680, 5):
            for gap in (0, 10, 100, 250, 490, 510, 1000, 2500, 6000):
                self.run_case('healthy', 1, by, gap)

    def test_jitter_does_not_refuse_a_launch(self):
        for seed in range(1, 21):
            self.run_case('healthy', 6, (-14400, 5)[seed % 2], seed * 37, seed, 20)

    def test_slow_answers_keep_the_lead_or_start_nothing(self):
        for jitter in (200, 400, 1500): # Per frame; four frames there and back, 250 ms allowed.
            for seed in range(1, 11):
                self.run_case('healthy', 6, (-14400, 5)[seed % 2], seed * 37, seed, jitter)

    def test_an_old_launch_after_a_loss_is_refused(self):
        for by in (0, -14400, 13680, 5): # 5 s: the old stamp can agree with the board's uncorrected clock.
            for gap in (1500, 3000, 4200, 4500, 5500, 7000, 8500):
                self.run_case('lost', 1, by, gap)

    def test_a_new_launch_after_the_return_passes(self):
        for by in (0, -14400, 5):
            self.run_case('again', 1, by, 2500)

    def test_an_abort_pressed_after_the_launch_stops_pilot(self):
        for by in (0, -14400):
            for gap in (1500, 2500, 3500, 4500, 6000):
                self.run_case('abort', 1, by, gap)

    def test_a_board_without_network_time_judges_no_launch(self):
        for gap in (100, 1500, 3000, 4500, 7000):
            self.run_case('boot', 1, 0, gap)

    def test_pilot_stays_closed_without_the_actuator_boards_word(self):
        for passes in (1, 10, 40, 100000):
            self.run_case('full', 1, 0, passes)

    def test_a_launch_right_after_the_return(self):
        for boards in (1, 3): # This board, both
            for cut in (2500, 6000, 9300):
                for by in (0, 2, 5, -14400):
                    self.run_case('back', 1, by, 10, boards, cut)

    def test_the_igniter_is_5_s_before_pilot_or_nothing_starts(self):
        for gap in (100, 3000):
            for vb in (0, gap + 300, gap + 1500, gap + 3000, gap + 4000, gap + 4600, 60000):
                for ab in (0, gap + 300):
                    for late in (0, 300):
                        self.run_case('slow', 1, -14400, gap, vb, ab, late)


if __name__ == '__main__':
    unittest.main()
