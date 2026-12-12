"""A Launch that did not go through leaves every automatic protection on, also while
the station stays in flight state Launch. A Launch confirmed by the Actuator Board
switches them off, also in the air and after a reset.

Runs the production state owner, safety checks and outputs of test_link_loss.py with
the launch exchange; the Actuator Board is the same module in its other role."""
import pathlib
import subprocess
import unittest

import test_link_loss

ROOT = pathlib.Path(__file__).resolve().parents[1]

MAIN = r"""
ULONG tx_time_get(void) { return (ULONG)now_ms; }
@LINK@
static void pilot_pass(void *c) { (void)c; if (launch_link_pilot_due_locked((uint32_t)now_ms)) launch_link_pilot_opened_locked(); }
static lx_ab_t ab = {.boot = 7};
static int held = 1, silent, deaf; /* silent: nothing from the Actuator Board arrives; deaf: nothing reaches it */
static uint8_t ab_refuses;
static uint8_t admit(void *c, uint64_t s) { (void)c; (void)s; return ab_refuses; }
static bool arm(void *c, uint64_t s, uint32_t at) { (void)c; (void)s; (void)at; return held; }
static void disarm(void *c, uint64_t s) { (void)c; (void)s; }
static uint8_t since(void *c, uint64_t s, uint32_t *age) { (void)c; (void)s; (void)age; return LX_SINCE_YES; }
static const lx_ab_board_t ab_board = {.admit = admit, .arm = arm, .disarm = disarm, .stop = disarm, .since = since};
static uint64_t next_beat;
static void to_ab(const lx_message_t *m) {
    lx_message_t answer, again;
    if (!m->kind || deaf) return;
    lx_ab_receive(&ab, &ab_board, m, (uint32_t)now_ms, &answer);
    if (answer.kind && !silent) assert(launch_link_receive(&answer, (uint32_t)now_ms, &again));
}
static void go(uint64_t ms) { /* the boards' passes every 10 ms, the station's heartbeat every 500 ms */
    while (now_ms < ms) {
        lx_message_t out, answer;
        now_ms += 10;
        if (next_beat && now_ms >= next_beat) { assert(thread_comm_note_groundstation_heartbeat(now_ms) == 0); next_beat += 500; }
        if (launch_link_service(5, (uint32_t)now_ms, &out)) to_ab(&out);
        /* the Actuator Board's sequence switches the igniter on at its time and says "fired" */
        if (ab.state == LX_AB_ARMED && !ab.fired && held && (int32_t)((uint32_t)now_ms - ab.igniter_at) >= 0) (void)lx_ab_igniter_on(&ab, ab.stamp, (uint32_t)now_ms);
        lx_ab_service(&ab, (uint32_t)now_ms, &out);
        if (out.kind && !silent) { assert(launch_link_receive(&out, (uint32_t)now_ms, &answer)); to_ab(&answer); }
        assert(thread_comm_launch_visit(pilot_pass, 0));
        safety_check_heartbeat(); safety_check_continuity();
    }
}
static void press(uint64_t stamp) { (void)thread_comm_request_network_launch_original_at(stamp, "GS", 2U, now_ms, tick(), tick); }
static void state_launch(uint64_t stamp) { assert(thread_comm_apply_network_flight_state(VALVE_FLIGHT_STATE_LAUNCH, stamp) == TX_SUCCESS); }
static unsigned relieved;
static void count(void *c) { (void)c; relieved++; }
int main(int argc, char **argv) {
    assert(argc == 4);
#define CASE(name) (!strcmp(argv[1], name))
    const uint8_t state = (uint8_t)atoi(argv[2]);
    TX_BYTE_POOL pool = {0};
    const int reset = CASE("reset_waiting") ? 1 : CASE("reset_confirmed") ? 2 : 0;
    assert(thread_comm_init(&pool) == 0);
    board_recovery_bind_owner(recovery_read_outputs, prepare, finish);
    (void)read_outputs; (void)recovery_prepare_outputs; (void)outputs; (void)beat; (void)run_to; (void)relief; (void)pilot;
    launch_link_init();
    boot_outputs(); no_servo_close(); dump_servo_close(); /* Full tank. */
    assert(thread_comm_set_flight_state(state) == 0);
    assert(thread_comm_note_groundstation_heartbeat(1) == 0); next_beat = 500; go(10000);
    int live = 0; /* the Launch went through */
    if (CASE("no_launch")) (void)0;
    else if (CASE("state_only")) state_launch(10001);
    else if (CASE("too_old")) { press(4000); state_launch(10001); }
    else if (CASE("never_answers")) { silent = deaf = 1; press(10000); state_launch(10001); }
    else if (CASE("refuses")) { ab_refuses = LX_ABORT_LINK; press(10000); state_launch(10001); }
    else if (CASE("answer_lost")) { press(10000); state_launch(10001); go(10010); silent = 1; }
    else if (CASE("fired_lost")) { press(10000); state_launch(10001); go(12000); silent = 1; } /* armed, then nothing from AB: no "fired" */
    else if (CASE("ab_stops")) { press(10000); state_launch(10001); go(12000); lx_ab_cancel(&ab, LX_IGNITER_OFF, (uint32_t)now_ms); }
    else if (CASE("confirmed") || reset) { if (reset == 1) silent = deaf = 1; press(10000); state_launch(10001); live = reset != 1; }
    else return 2;
    go(20500 + 500);
    if (reset) { /* Only the backup registers stay. */
        const uint8_t mark = launch_latch;
        RESET
        launch_latch = mark; assert(thread_comm_init(&pool) == 0);
        board_recovery_bind_owner(recovery_read_outputs, prepare, finish);
        no_servo_close(); dump_servo_close(); silent = deaf = 1;
        assert(thread_comm_note_groundstation_heartbeat(now_ms) == 0); state_launch(10002);
    }
    assert(!aborted());
    if (!strcmp(argv[3], "pressure")) {
        const uint8_t allowed = thread_comm_overpressure_effect(THREAD_COMM_OVERPRESSURE_OWN_RELIEF, count, 0);
        const uint8_t stopped_by_pressure = thread_comm_request_overpressure_abort(now_ms, 960, 9000);
        assert(thread_comm_overpressure_excluded() == live);
        assert(allowed == !live && relieved == !live && stopped_by_pressure == !live && aborted() == !live);
    } else if (!strcmp(argv[3], "link")) {
        next_beat = 0; go(now_ms + 10600); assert(aborted() == !live);
        go(now_ms + 120000); assert(aborted() == !live);
    } else if (!strcmp(argv[3], "wire")) {
        wire = 0; go(now_ms + 1000); assert(aborted() == !live);
    } else if (!strcmp(argv[3], "station")) {
        assert(thread_comm_request_automatic_abort() == !live && aborted() == !live);
    } else return 2;
    return 0;
}
"""


class LaunchProtectionTests(unittest.TestCase):
    FAILED = ('state_only', 'too_old', 'never_answers', 'refuses', 'answer_lost', 'ab_stops', 'reset_waiting', 'fired_lost')
    THROUGH = ('confirmed', 'reset_confirmed')
    CAUSES = ('pressure', 'link', 'wire', 'station')

    @classmethod
    def setUpClass(cls):
        harness = test_link_loss.HARNESS
        harness = harness[:harness.index('int main(')]
        test_link_loss.build(cls, '#include "launch_exchange.h"\n' + harness + MAIN.replace('RESET', cls.reset()).replace('@LINK@', cls.link()),
                             link=(str(ROOT / 'Core/Src/launch_exchange.c'),))

    @staticmethod
    def link():
        return (ROOT / 'Core/Src/launch_link.c').read_text()

    @staticmethod
    def reset():
        """Every variable of the state owner that is not zero after start, back to its first value."""
        return ('g_thread_comm_initialized = 0; g_thread_comm_abort = 0; memset(&g_accepted_launch, 0, sizeof g_accepted_launch); '
                'g_launch_continuity = 0; g_thread_comm_launch_sequence_pending = 0; g_safety_report_closing = 0; '
                'g_thread_comm_flight_state = VALVE_FLIGHT_STATE_STARTUP; memset(&g_vb, 0, sizeof g_vb); g_acted = 0; g_launch_mark_owned = g_launch_ready = 0;')

    def each(self, cases):
        failed = []
        for case in cases:
            for cause in self.CAUSES:
                for state in ('2', '6'):
                    r = subprocess.run([str(self.exe), case, state, cause], capture_output=True, text=True)
                    if r.returncode:
                        failed.append((case, cause, state, r.stderr.strip().splitlines()[:1]))
        self.assertEqual(failed, [])

    def test_without_a_launch_every_protection_works(self):
        self.each(('no_launch',))

    def test_a_failed_launch_leaves_every_protection_on(self):
        self.each(self.FAILED)

    def test_a_confirmed_launch_never_aborts_by_itself(self):
        self.each(self.THROUGH)


if __name__ == '__main__':
    unittest.main()
