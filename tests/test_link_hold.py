"""Planned link outage hold (link_outage_hold.h, docs/link-outage-hold.md).

Same production parts and host stubs as test_link_loss.py (safety checks,
state owner, servo driver, output readback, boot outputs); its scenarios run
there unchanged. These scenarios add the hold request through network
admission, its answer, what ends it (the network owner's pass is run after
every 10 ms safety check), and what it never holds."""
import pathlib
import re
import subprocess
import unittest

from test_link_loss import HARNESS, build

ROOT = pathlib.Path(__file__).resolve().parents[1]
LIMIT = 20 * 60 * 1000

CASES = r"""
/* The answer the network owner would publish next, then marked sent. */
static int answer(void) {
    const uint8_t report = thread_comm_outage_hold_report();
    if (!report) return -1;
    thread_comm_outage_hold_report_sent(report);
    assert(thread_comm_outage_hold_report() == 0U);
    return report & 0x7F;
}
static void request(thread_comm_msg_t cmd) { assert(thread_comm_admit_network(cmd, 0U) == TX_SUCCESS); }
static void hold(void) { request(CMD_LINK_HOLD); }
static uint8_t held(void) { return thread_comm_outage_hold(now_ms); }
/* Safety checks every 10 ms, each followed by the network owner's pass. */
static void step_to(uint64_t ms) { while (now_ms < ms) { run_to(now_ms + 10); (void)held(); } }
#define run_to step_to
static void relief_only(void *c) { (void)c; }
int main(int argc, char **argv) {
    assert(argc == 3);
#define LIMIT UINT64_C(1200000)
#define CASE(name) (!strcmp(argv[1], name))
    const uint8_t state = (uint8_t)atoi(argv[2]);
    TX_BYTE_POOL pool = {0};
    assert(thread_comm_init(&pool) == 0);
    board_recovery_bind_owner(recovery_read_outputs, prepare, finish);
    htim2.ccr[0] = htim2.ccr[1] = 1; pilot_port.ODR = 1;
    boot_outputs();
    assert(outputs() == 6U); /* Rest: Pilot closed, Vent and Dump open. */
    assert(thread_comm_set_flight_state(state) == 0);
    beat(100);
    if (CASE("not_in_startup_or_idle")) { hold(); assert(answer() == LINK_HOLD_REFUSED_STATE && !held()); return 0; }
    if (CASE("abort")) {
        assert(thread_comm_request_manual_abort() == 0); hold();
        assert(answer() == LINK_HOLD_REFUSED_ABORT && !held());
        /* Still 17 once the flight state says Aborted. */
        assert(thread_comm_set_flight_state(VALVE_FLIGHT_STATE_ABORTED) == 0);
        hold(); assert(answer() == LINK_HOLD_REFUSED_ABORT && !held()); return 0;
    }
    if (CASE("vent_closed") || CASE("dump_closed") || CASE("pilot_open")) { /* Filling, full, or a test. */
        if (CASE("vent_closed")) no_servo_close(); else if (CASE("dump_closed")) dump_servo_close(); else pilot_port.ODR = 1;
        hold(); assert(answer() == LINK_HOLD_REFUSED_OUTPUTS && !held()); return 0;
    }
    if (CASE("launch")) { /* A confirmed Launch, then the latch it leaves. */
        assert(confirmed_launch(thread_comm_request_network_launch_original_at(200, "GS", 2U, 200U, tick(), tick), 200) == TX_SUCCESS);
        hold(); assert(answer() == LINK_HOLD_REFUSED_BUSY && !held()); return 0;
    }
    if (CASE("overpressure")) {
        assert(thread_comm_overpressure_effect(THREAD_COMM_OVERPRESSURE_OWN_RELIEF, relief_only, 0));
        hold(); assert(answer() == LINK_HOLD_REFUSED_BUSY && !held()); return 0;
    }
    if (CASE("queued")) { /* A command admitted but not yet taken by the control owner. */
        assert(thread_comm_admit_network(CMD_DUMP_OPEN, 0U) == TX_SUCCESS);
        hold(); assert(answer() == LINK_HOLD_REFUSED_BUSY && !held());
        thread_comm_msg_t m; uint32_t e;
        assert(thread_comm_receive_owned(&m, &e) == TX_SUCCESS && m == CMD_DUMP_OPEN);
        hold(); assert(answer() == LINK_HOLD_HELD && held()); return 0;
    }
    if (CASE("stale")) { /* Older than the last CANCEL or the reset cutoff: no answer, no hold. */
        assert(thread_comm_admit_network(CMD_LINK_HOLD_CANCEL, 500U) == TX_SUCCESS && answer() == LINK_HOLD_NONE);
        assert(thread_comm_admit_network(CMD_LINK_HOLD, 400U) == THREAD_COMM_STALE_TIMESTAMP && answer() == -1 && !held());
        assert(thread_comm_admit_network(CMD_LINK_HOLD, 500U) == THREAD_COMM_STALE_TIMESTAMP && answer() == -1);
        assert(thread_comm_publish_command_cutoff(800U) == TX_SUCCESS);
        assert(thread_comm_admit_network(CMD_LINK_HOLD, 700U) == THREAD_COMM_STALE_TIMESTAMP && answer() == -1);
        assert(thread_comm_admit_network(CMD_LINK_HOLD, 900U) == TX_SUCCESS && answer() == LINK_HOLD_HELD && held());
        return 0;
    }
    now_ms = 200; hold(); /* The limit counts from the heartbeat at 100. */
    assert(answer() == LINK_HOLD_HELD && held() && answer() == -1);
    if (CASE("drop")) { /* The link stays away almost the whole limit: no trip, still held. */
        run_to(100 + LIMIT - 10); assert(!aborted() && outputs() == 6U && held() && answer() == -1); return 0;
    }
    if (CASE("link_back")) { /* Back after 60 s: the hold ends and the time counts from the new heartbeat. */
        run_to(60000); assert(held()); beat(60000);
        assert(answer() == LINK_HOLD_ENDED_LINK_BACK && !held());
        no_servo_close(); run_to(69990); assert(!aborted()); /* Not from the old heartbeat at 100. */
        run_to(70000); assert(aborted() && g_safety_first_abort.reason == SAFETY_ABORT_HEARTBEAT); return 0;
    }
    if (CASE("heartbeats_keep_it")) { /* Heartbeats without a loss do not end it. */
        for (uint64_t t = 600; t < 30000; t += 500) { run_to(t); beat(t); }
        assert(held() && answer() == -1); return 0;
    }
    if (CASE("expiry")) { /* At 20 min the normal rules apply at once. */
        run_to(100 + LIMIT - 10); assert(held());
        run_to(100 + LIMIT); assert(!held() && answer() == LINK_HOLD_ENDED_EXPIRED);
        assert(!aborted()); /* Untouched at Startup/Idle: no trip, as without a hold. */
        no_servo_close(); /* Link still down: a valve away from rest trips 10 s later. */
        run_to(100 + LIMIT + 9990); assert(!aborted());
        run_to(100 + LIMIT + 10000); assert(aborted() && g_safety_first_abort.reason == SAFETY_ABORT_HEARTBEAT); return 0;
    }
    if (CASE("left_rest")) { /* Any change away from rest ends it; then the normal rule. */
        run_to(5000); no_servo_close(); run_to(5010);
        assert(!held() && answer() == LINK_HOLD_ENDED_LEFT_REST);
        run_to(14990); assert(!aborted()); run_to(15000); assert(aborted()); return 0;
    }
    if (CASE("state_change")) {
        run_to(5000); assert(thread_comm_set_flight_state(VALVE_FLIGHT_STATE_FILL) == 0); run_to(5010);
        assert(!held() && answer() == LINK_HOLD_ENDED_LEFT_REST); return 0;
    }
    if (CASE("cancel")) {
        request(CMD_LINK_HOLD_CANCEL); assert(answer() == LINK_HOLD_NONE && !held()); return 0;
    }
    if (CASE("repeat_keeps_limit")) {
        run_to(600000); hold(); assert(answer() == LINK_HOLD_HELD);
        run_to(100 + LIMIT); assert(!held() && answer() == LINK_HOLD_ENDED_EXPIRED); return 0;
    }
    if (CASE("reset")) { /* A reset starts without a hold, even with RAM kept (a new process is a cold one). */
        g_thread_comm_initialized = 0U; assert(thread_comm_init(&pool) == 0);
        assert(!held() && thread_comm_outage_hold_report() == 0U); return 0;
    }
    if (CASE("abort_acts")) { /* ABORT under the hold acts at once and ends it. */
        run_to(5000); assert(thread_comm_request_manual_abort() == 0 && aborted());
        run_to(5010); assert(!held() && answer() == LINK_HOLD_ENDED_LEFT_REST); return 0;
    }
    if (CASE("continuity")) { /* The continuity abort is never held. */
        run_to(1000); wire = 0; run_to(1030); assert(!aborted());
        run_to(1040); assert(aborted() && g_safety_first_abort.reason == SAFETY_ABORT_CONTINUITY); return 0;
    }
    if (CASE("overpressure_abort")) {
        run_to(5000); assert(thread_comm_request_overpressure_abort(now_ms, 960, 9000) && aborted());
        assert(g_safety_first_abort.reason == SAFETY_ABORT_OVERPRESSURE); return 0;
    }
    return 2;
#undef CASE
}
#undef run_to
"""


class LinkHoldTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        include = f'#include "{ROOT}/tests/fixtures/launch_exchange/actuator_board.inc"\n'
        build(cls, HARNESS.replace('int main(', include + CASES + 'int link_loss_main(', 1))

    def each(self, *scenarios, states=(0, 1)):
        for scenario in scenarios:
            for state in states:
                with self.subTest(scenario=scenario, state=state):
                    subprocess.run([str(self.exe), scenario, str(state)], check=True)

    def test_refused_away_from_rest_with_the_reason(self):
        self.each('not_in_startup_or_idle', states=(2, 6, 7))
        self.each('abort', states=(1,))
        self.each('vent_closed', 'dump_closed', 'pilot_open', 'launch', 'overpressure', 'queued')

    def test_a_late_hold_after_a_cancel_or_before_the_cutoff_is_stale(self):
        self.each('stale')

    def test_accepted_at_rest_and_a_drop_does_not_trip(self):
        self.each('drop', 'heartbeats_keep_it')

    def test_link_return_ends_it_with_fresh_link_time(self):
        self.each('link_back')

    def test_twenty_minutes_end_it_and_the_normal_rules_apply(self):
        self.each('expiry', 'repeat_keeps_limit')

    def test_leaving_rest_cancel_and_reset_end_it(self):
        self.each('left_rest', 'state_change', 'cancel', 'reset')

    def test_abort_continuity_and_overpressure_are_never_held(self):
        self.each('abort_acts', 'continuity', 'overpressure_abort', states=(1,))
        self.each('abort_acts', 'overpressure_abort', states=(0,))

    def test_the_link_loss_rule_itself_is_unchanged(self):
        """At rest the rule is not armed anyway; the hold adds no gate to it."""
        owner = (ROOT / 'Core/Src/thread_comm.c').read_text()
        rule = owner[owner.index('static uint8_t link_loss_armed_locked(void)'):]
        self.assertNotIn('outage', rule[:rule.index('\n}\n')])

    def test_the_hold_is_never_stored(self):
        owner = (ROOT / 'Core/Src/thread_comm.c').read_text()
        uses = [line for line in owner.splitlines() if 'g_outage_hold_until' in line]
        self.assertTrue(uses)
        self.assertFalse([u for u in uses if re.search(r'store|backup|persist|flash', u, re.I)])
        self.assertIn('static uint64_t g_outage_hold_until;', owner)

    def test_the_command_is_answered_by_admission_never_queued(self):
        """After the handler's stale check; before admission's Abort refusal,
        so a board in Abort answers why."""
        owner = (ROOT / 'Core/Src/thread_comm.c').read_text()
        admit = owner[owner.index('UINT thread_comm_admit_network(thread_comm_msg_t msg'):]
        admit = admit[:admit.index('\n}\n')]
        hold = admit.index('outage_hold_request_locked(msg, timestamp_ms)')
        self.assertLess(hold, admit.index('g_thread_comm_abort'))
        self.assertLess(hold, admit.index('thread_comm_send_owned_nowait'))
        telemetry = (ROOT / 'Core/Src/telemetry.c').read_text()
        timesync = telemetry[telemetry.index('SedsResult telemetry_poll_timesync(void)'):]
        self.assertIn('telemetry_service_link_hold();', timesync[:timesync.index('\n}\n')])


if __name__ == '__main__':
    unittest.main()
