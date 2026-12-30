"""Station link lost or continuity broken before Launch.

Runs the production safety checks, state owner, servo driver, output readback,
boot outputs and recovery outputs; registers, time and the SDK are host stubs."""
import ast
import pathlib
import re
import subprocess
import tempfile
import unittest

from test_launch_abort_policy import function

ROOT = pathlib.Path(__file__).resolve().parents[1]

HARNESS = r"""
#include <string.h>
#include "safety_diagnostics.h"
#include "board_commands.h"
#include "continuity_debounce.h"
typedef struct { uint32_t arr, ccr[2]; } TIM_HandleTypeDef;
TIM_HandleTypeDef htim2 = {.arr = 19999};
#define TIM_CHANNEL_1 0
#define TIM_CHANNEL_2 1
#define __HAL_TIM_GET_AUTORELOAD(t) ((t)->arr)
#define __HAL_TIM_GET_COMPARE(t, c) ((t)->ccr[c])
#define __HAL_TIM_SET_COMPARE(t, c, v) ((t)->ccr[c] = (v))
SERVO
typedef struct { uint32_t ODR; } Port;
static Port pilot_port;
#define Solenoid_GPIO_Port (&pilot_port)
#define Solenoid_Pin 1U
static int pilot_solenoid;
static void solenoidOff(int *p) { (void)p; pilot_port.ODR = 0; }
static void pilot_valve_off(void) { solenoidOff(&pilot_solenoid); }
static uint8_t g_outputs_initialized = 1, g_aborted, g_launch_sequence_active, vented;
static uint8_t g_no_servo_open_state, g_nitrous_servo_open_state;
static void normally_open_valve_open(void) { no_servo_open(); }
static void nitrous_valve_open(void) { dump_servo_open(); }
uint8_t board_vent_marker_vented(void) { return vented; }
typedef unsigned GPIO_PinState;
#define CONTINUITY_PRESENT_STATE 1U
#define Continuity_GPIO_Port 0
#define Continuity_Pin 0
static unsigned wire = 1;
static unsigned HAL_GPIO_ReadPin(int p, int n) { (void)p; (void)n; return wire; }
static uint64_t now_ms, safety_heartbeat_missing_since_ms, safety_launch_continuity_loss_since_ms;
static uint32_t safety_heartbeat_timeout_count, safety_continuity_loss_count, safety_continuity_loss_latched_count;
static GPIO_PinState safety_last_continuity_state;
static continuity_debounce_t safety_continuity;
static uint64_t late_beat; /* Arrives between the check and its request. */
static unsigned clock_reads;
static uint64_t safety_now_ms(void) {
    if (late_beat && ++clock_reads == 2U) assert(thread_comm_note_groundstation_heartbeat(late_beat) == 0);
    return now_ms;
}
static uint64_t telemetry_event_clock_snapshot(void) { return 9000; }
PRODUCTION_PARTS
static void boot_outputs(void) { BOOT }
static uint32_t outputs(void) {
    uint32_t mask = 99; assert(recovery_read_outputs(&mask) & BOARD_RECOVERY_OUTPUTS_VALID); return mask;
}
static void beat(uint64_t ms) { now_ms = ms; for (int endpoint = 0; endpoint < 2; endpoint++) assert(thread_comm_note_groundstation_heartbeat(ms) == 0); }
static void run_to(uint64_t ms) { while (now_ms < ms) { now_ms += 10; safety_check_heartbeat(); safety_check_continuity(); } }
static uint32_t tick(void) { return (uint32_t)now_ms; }
static void relief(void *c) { (void)c; dump_servo_open(); no_servo_open(); }
static void pilot(void *open) { pilot_port.ODR = open != 0; }
static uint8_t aborted(void) { return thread_comm_get_abort(); }
int main(int argc, char **argv) {
    assert(argc == 3);
#define CASE(name) (!strcmp(argv[1], name))
    const uint8_t state = (uint8_t)atoi(argv[2]);
    const uint8_t active = state > VALVE_FLIGHT_STATE_IDLE;
    TX_BYTE_POOL pool = {0};
    assert(thread_comm_init(&pool) == 0);
    (void)read_outputs;
    board_recovery_bind_owner(recovery_read_outputs, prepare, finish);
    htim2.ccr[0] = htim2.ccr[1] = 1; pilot_port.ODR = 1;
    boot_outputs();
    assert(outputs() == 6U); /* Pilot closed, Vent and Dump open. */
    assert(thread_comm_set_flight_state(state) == 0);
    if (CASE("untouched")) {
        beat(100); run_to(10090); assert(!aborted()); run_to(60000);
        assert(aborted() == active); return 0;
    }
    if (CASE("untouched_never_heard")) { run_to(600000); assert(!aborted() && outputs() == 6U); return 0; }
    if (CASE("recovered")) { /* A recovery reset returns to the Abort position. */
        no_servo_close(); dump_servo_close(); pilot_port.ODR = 1; assert(outputs() == 1U);
        assert(recovery_prepare_outputs(state) && outputs() == 6U);
        beat(100); run_to(60000); assert(!aborted()); return 0;
    }
    if (CASE("vent_closed") || CASE("dump_closed")) {
        if (CASE("vent_closed")) no_servo_close(); else dump_servo_close();
        beat(100); run_to(10090); assert(!aborted()); run_to(10100); assert(aborted()); return 0;
    }
    no_servo_close(); dump_servo_close(); /* Filling or full. */
    if (CASE("never_heard")) { /* 10 s from the first valve that left the position. */
        no_servo_open(); dump_servo_open(); run_to(60000); assert(!aborted());
        no_servo_close(); run_to(69990); assert(!aborted()); run_to(70000); assert(aborted());
        assert(g_safety_first_abort.reason == SAFETY_ABORT_HEARTBEAT); return 0;
    }
    beat(100);
    if (CASE("link_back")) {
        run_to(10090); beat(10090); run_to(20080); assert(!aborted());
        run_to(20090); assert(aborted()); return 0;
    }
    if (CASE("reports")) {
        run_to(10100); assert(aborted() && g_safety_first_abort.reason == SAFETY_ABORT_HEARTBEAT);
        assert(g_safety_report.reason == SAFETY_ABORT_HEARTBEAT); return 0;
    }
    if (CASE("launch")) { /* Confirmed with the 10 s almost over. */
        run_to(10090); assert(!aborted());
        assert(confirmed_launch(thread_comm_request_network_launch_original_at(10090, "GS", 2U, 10090U, tick(), tick), 10090) == TX_SUCCESS);
        assert(board_launch_latch_is_set());
        assert(!thread_comm_request_local_abort(SAFETY_ABORT_HEARTBEAT, 10100, 100, state, 1, 9000, 1));
        pilot_port.ODR = 1; run_to(20000); wire = 0; run_to(60000);
        assert(thread_comm_set_flight_state(VALVE_FLIGHT_STATE_LAUNCH) == 0); run_to(200000);
        assert(!aborted() && !board_abort_latch_is_set() && outputs() == 1U); return 0;
    }
    if (CASE("pilot_open")) { /* A test with Pilot open, no Launch. */
        run_to(5000); pilot_port.ODR = 1; run_to(10090); assert(!aborted());
        run_to(10100); assert(aborted()); return 0;
    }
    if (CASE("only_pilot_open")) {
        no_servo_open(); dump_servo_open(); pilot_port.ODR = 1; run_to(10090); assert(!aborted());
        run_to(10100); assert(aborted()); return 0;
    }
    if (CASE("overpressure")) { /* The main-valve window runs to its own end. */
        run_to(9000);
        assert(thread_comm_overpressure_effect(THREAD_COMM_OVERPRESSURE_OWN_RELIEF, relief, 0));
        assert(thread_comm_overpressure_effect(THREAD_COMM_OVERPRESSURE_REFUSE_ABORT, pilot, (void *)&pilot_port));
        run_to(12000); assert(!aborted() && outputs() == 7U);
        assert(thread_comm_overpressure_effect(THREAD_COMM_OVERPRESSURE_ANY_STATE, pilot, 0));
        run_to(12010); assert(!aborted()); /* Between close and Abort. */
        assert(thread_comm_request_overpressure_abort(now_ms, 960, 9000) && aborted());
        assert(g_safety_first_abort.reason == SAFETY_ABORT_OVERPRESSURE); return 0;
    }
    if (CASE("recovery_in_window")) { /* Reset or Resync ends the window; link loss is supervised again. */
        BoardRecoverySnapshot s;
        run_to(1000);
        assert(thread_comm_overpressure_effect(THREAD_COMM_OVERPRESSURE_OWN_RELIEF, relief, 0));
        assert(thread_comm_overpressure_effect(THREAD_COMM_OVERPRESSURE_REFUSE_ABORT, pilot, (void *)&pilot_port));
        assert(board_recovery_snapshot(&s) == 0 && board_recovery_begin_prepare(1, s.abort_epoch) == 0 && aborted());
        relief(0); pilot(0);
        (void)board_recovery_apply_safe(1, s.abort_epoch, &s); board_recovery_execute_owned();
        assert(!aborted());
        thread_comm_overpressure_release(); assert(thread_comm_set_flight_state(state) == 0);
        no_servo_close(); dump_servo_close();
        beat(2000); run_to(11990); assert(!aborted()); run_to(12000); assert(aborted()); return 0;
    }
    if (CASE("relief_only")) { /* Relief without the window changes nothing. */
        assert(thread_comm_overpressure_effect(THREAD_COMM_OVERPRESSURE_OWN_RELIEF, relief, 0));
        dump_servo_close(); run_to(10090); assert(!aborted()); run_to(10100); assert(aborted()); return 0;
    }
    if (CASE("heartbeat_at_the_claim")) {
        assert(thread_comm_note_groundstation_heartbeat(10099) == 0);
        assert(!thread_comm_request_local_abort(SAFETY_ABORT_HEARTBEAT, 10100, 100, state, 1, 9000, 1));
        assert(!aborted()); return 0;
    }
    if (CASE("heartbeat_in_the_check")) {
        run_to(10090); now_ms = late_beat = 10100; safety_check_heartbeat(); late_beat = 0;
        assert(clock_reads == 2U && !aborted()); run_to(20090); assert(!aborted()); run_to(20100); assert(aborted()); return 0;
    }
    if (CASE("continuity")) {
        run_to(1000); wire = 0; run_to(1030); assert(!aborted());
        run_to(1040); assert(aborted() && g_safety_first_abort.reason == SAFETY_ABORT_CONTINUITY); return 0;
    }
    return 2;
}
"""


def build(cls, harness=HARNESS, more='', link=()):
    """Compile a harness, with more production parts, as cls.exe."""
    owner = (ROOT / 'Core/Src/thread_comm.c').read_text()
    main = (ROOT / 'Core/Src/main_thread.c').read_text()
    safety = (ROOT / 'Core/Src/safety_thread.c').read_text()
    fixture = ast.parse((ROOT / 'tests/test_board_recovery_owner.py').read_text())
    strings = [n.value for n in ast.walk(fixture)
               if isinstance(n, ast.Constant) and isinstance(n.value, str)]
    tx = next(s for s in strings if 'typedef unsigned UINT;' in s)
    code = next(s for s in strings if 'PRODUCTION' in s and 'int main(void)' in s)
    code = code[:code.index('int main(void)')].replace('PRODUCTION', owner)
    servo = ''.join((ROOT / 'Drivers/Servo' / f).read_text() for f in ('servo_driver.h', 'servo_driver.c'))
    servo = re.sub(r'(?m)^#(?:pragma once|include .*)$', '', servo)
    parts = re.search(r'#define SAFETY_HEARTBEAT_TIMEOUT_MS .*', safety).group() + '\n'
    parts += '\n'.join(function(main, n) for n in
                       ('post_launch_reset_hold', 'recovery_read_outputs', 'recovery_prepare_outputs')) + '\n'
    parts += '\n'.join(function(safety, n) for n in
                       ('safety_request_abort', 'safety_check_heartbeat', 'safety_check_continuity')) + more
    boot = main[main.index('    // Set initial valve positions'):]
    boot = boot[:boot.index('    thread_comm_msg_t msg')]
    harness = harness.replace('SERVO\n', servo, 1).replace('PRODUCTION_PARTS', parts, 1).replace('BOOT }', boot + '}', 1)
    cls.tmp = tempfile.TemporaryDirectory(prefix='link-loss-')
    cls.addClassCleanup(cls.tmp.cleanup)
    p = pathlib.Path(cls.tmp.name)
    (p / 'tx_api.h').write_text(tx)
    (p / 'test.c').write_text('#include <stdlib.h>\n#include <stdbool.h>\n' + code + harness)
    cls.exe = p / 'test'
    subprocess.run(['cc', '-std=c11', '-Wall', '-Wextra', '-Werror', '-Wno-unused-function', '-fsanitize=address,undefined',
                    '-I' + str(p), '-I' + str(ROOT / 'Core/Inc'), str(p / 'test.c'), *link, '-o', str(cls.exe)], check=True)


class LinkLossTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        build(cls, HARNESS.replace('int main(', f'#include "{ROOT}/tests/fixtures/launch_exchange/actuator_board.inc"\nint main(', 1))

    def each(self, *scenarios, states=(0, 1, 2, 6)):
        for scenario in scenarios:
            for state in states:
                with self.subTest(scenario=scenario, state=state):
                    subprocess.run([str(self.exe), scenario, str(state)], check=True)

    def test_aborts_at_10_s_and_reports(self):
        self.each('vent_closed', 'dump_closed', 'link_back', 'reports')

    def test_boot_and_recovery_leave_the_abort_position_which_never_latches_at_idle(self):
        self.each('untouched')
        self.each('recovered', states=(0, 1))

    def test_aborts_with_pilot_open_in_a_test(self):
        self.each('pilot_open', 'only_pilot_open')

    def test_a_confirmed_launch_cancels_a_running_timeout(self):
        self.each('launch')

    def test_overpressure_main_valve_window_is_not_cut_short(self):
        self.each('overpressure', 'relief_only')
        main = (ROOT / 'Core/Src/main_thread.c').read_text()
        self.assertEqual(re.findall(r'REFUSE_ABORT,(.*?)\)\)', main), ['overpressure_pilot_locked,(void*)&open'])

    def test_a_recovery_in_the_overpressure_window_keeps_link_supervision(self):
        self.each('recovery_in_window')

    def test_a_heartbeat_before_the_claim_wins(self):
        self.each('heartbeat_at_the_claim', 'heartbeat_in_the_check')

    def test_before_a_first_heartbeat_only_away_from_the_abort_position(self):
        self.each('never_heard', 'untouched_never_heard')

    def test_continuity_loss_aborts_at_once_also_at_idle(self):
        self.each('continuity', states=(1, 2, 6))


if __name__ == '__main__':
    unittest.main()
