"""Once the board has an ABORT, a Launch pressed before it never starts or continues.

Production packet handlers, state owner and launch sequence; the SDK, time and backup
registers are host stubs. A recovery installs its cutoff as the recovery transport does."""
import subprocess
import unittest

import test_link_loss
import test_pilot_refusal as base

STUBS = base.STUBS.replace('SEDS_DT_WARNING = 7', 'SEDS_DT_WARNING = 7, SEDS_DT_ABORT = 8', 1) + r"""
static uint8_t board_recovery_automatic_is_stale(const SedsPacketView *p) { return board_recovery_command_is_stale(p); }
"""

MAIN = base.MAIN[:base.MAIN.index('int main(')] + r"""
static void abort_from(const char *text, size_t n, uint64_t stamp) {
    const SedsPacketView p = {.ty = SEDS_DT_ABORT, .sender = "GS", .sender_len = 2, .payload = (const uint8_t *)text,
                              .payload_len = n, .timestamp = stamp, .time_epoch = epoch};
    assert(Abort_handler(&p, 0) == SEDS_OK);
    pilot_port.ODR = 0; g_launch_sequence_active = 0; /* The control loop's Abort branch. */
}
/* Whether a refused one is acknowledged does not matter here. */
static void launch(uint64_t at, uint64_t stamp) {
    static const uint8_t cmd = CMD_SEQUENCE;
    const SedsPacketView p = {.ty = SEDS_DT_VALVE_COMMAND, .sender = "GS", .sender_len = 2, .payload = &cmd,
                              .payload_len = 1, .timestamp = stamp, .time_epoch = epoch};
    station_ms = at; (void)Valve_Command_handler(&p, 0); control();
}
/* FLIGHT_STATE Launch is refused in Abort. */
static void late_state(uint64_t stamp) {
    assert(thread_comm_apply_network_flight_state(VALVE_FLIGHT_STATE_LAUNCH, (uint64_t)epoch << 47 | stamp) != TX_SUCCESS);
}
/* For 15 s after it nothing may open, whatever copies of the old Launch arrive. */
static void nothing_starts(uint64_t stamp) {
    const uint32_t starts = g_launch_sequence_start_count;
    for (const uint64_t end = now_ms + 15000; now_ms < end; now_ms += 10) {
        if (now_ms % 500 == 0) { late_state(stamp); launch(T + now_ms, stamp); late_state(stamp); }
        control(); assert(!pilot_port.ODR);
    }
    assert(g_launch_sequence_start_count == starts);
}
static void recover(uint64_t stamp) {
    BoardRecoverySnapshot s;
    assert(thread_comm_publish_command_cutoff((uint64_t)epoch << 47 | stamp) == TX_SUCCESS);
    assert(board_recovery_snapshot(&s) == 0 && board_recovery_begin_prepare(1, s.abort_epoch) == 0);
    no_servo_open(); dump_servo_open(); pilot_port.ODR = 0;
    (void)board_recovery_apply_safe(1, s.abort_epoch, &s); board_recovery_execute_owned();
    assert(!aborted());
}
static void new_launch_works(void) {
    const uint32_t starts = g_launch_sequence_start_count;
    const uint64_t t = now_ms; launch(T + t, T + t);
    assert(g_launch_sequence_start_count == starts + 1);
    while (now_ms < t + 9990) { now_ms += 10; control(); assert(!pilot_port.ODR); }
    now_ms += 20; control(); assert(pilot_port.ODR);
}
int main(int argc, char **argv) {
    assert(argc == 3);
    TX_BYTE_POOL pool = {0};
    assert(thread_comm_init(&pool) == 0);
    (void)read_outputs; (void)prepare; (void)beat; (void)run_to; (void)tick; (void)relief; (void)pilot; (void)heard; (void)refused; (void)others_pass; (void)opens; (void)closes; (void)until; (void)try_again;
    board_recovery_bind_owner(recovery_read_outputs, recovery_prepare_outputs, finish);
    launch_link_init(); assert(thread_comm_bind_launch_stop(launch_stop_locked) == 0);
    boot_outputs(); pilot_port.ODR = 0;
    assert(thread_comm_set_flight_state((uint8_t)atoi(argv[2])) == 0);
    now_ms = 1000;
    const uint64_t pressed = T + 1000;
    if (CASE("plain")) { new_launch_works(); return 0; }
    if (CASE("running") || CASE("running_recovered")) launch(pressed, pressed);
    now_ms += strncmp(argv[1], "near", 4) ? 1000 : 5;
    /* The ABORT: as the app sends it, with the Launch's own stamp, or without a time. */
    static const char manual[] = "SEDS_MANUAL_ABORT_V1:K";
    if (CASE("equal_stamp")) abort_from(manual, sizeof manual - 1, pressed);
    else if (CASE("no_time")) abort_from("stop", 4, 0);
    else abort_from(manual, sizeof manual - 1, T + now_ms);
    assert(aborted());
    if (CASE("restart") || CASE("restart_recovered")) { assert(thread_comm_init(&pool) == 0); assert(aborted()); }
    if (CASE("recovered") || CASE("near_recovered") || CASE("running_recovered") || CASE("restart_recovered")) {
        now_ms += 500; recover(T + now_ms);
        nothing_starts(pressed); new_launch_works(); return 0;
    }
    if (CASE("epoch_recovered")) { /* A clock step between the two: the recovery is stamped in the new epoch. */
        epoch++; recover(500); epoch--; nothing_starts(pressed);
        return 0;
    }
    nothing_starts(pressed); nothing_starts(T + now_ms); assert(aborted());
    return 0;
}
"""


class OldLaunchAfterAbortTests(base.PilotRefusalTests):
    @classmethod
    def setUpClass(cls):
        telemetry = (base.ROOT / 'Core/Src/telemetry.c').read_text()
        main = MAIN.replace('CASE(', 'IS(').replace('#define T ', '#define IS(name) (!strcmp(argv[1], name))\n#define T ', 1)
        base.build(cls, test_link_loss.HARNESS.split('int main(')[0] + main, (STUBS, base.function(telemetry, 'Abort_handler')))

    def test_while_aborted(self):
        self.each('late', 'near', 'running', 'equal_stamp', 'no_time', 'restart', states=(2, 6))

    def test_after_a_recovery_only_a_new_launch_starts(self):
        self.each('recovered', 'near_recovered', 'running_recovered', 'restart_recovered', 'epoch_recovered', states=(2, 6))

    def test_a_launch_without_an_abort(self):
        self.each('plain', states=(2, 6))


for _name in [n for n in dir(base.PilotRefusalTests) if n.startswith('test_')]:
    setattr(OldLaunchAfterAbortTests, _name, None)  # Only the harness is shared.

if __name__ == '__main__':
    unittest.main()
