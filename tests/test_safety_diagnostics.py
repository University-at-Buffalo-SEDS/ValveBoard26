"""Compile the production safety checks with inert time, GPIO and abort mocks."""
import pathlib
import re
import subprocess
import tempfile
import unittest

ROOT = pathlib.Path(__file__).resolve().parents[1]


class SafetyDiagnosticsTests(unittest.TestCase):
    def test_first_cause_and_heartbeat_deadline(self):
        valve = (ROOT / "Core/Src/safety_thread.c").exists()
        path = "safety_thread.c" if valve else "safety_task.c"
        source = (ROOT / "Core/Src" / path).read_text()
        names = ["safety_check_heartbeat"]
        if valve:
            names = ["safety_request_abort", "safety_check_heartbeat", "safety_check_continuity"]
        functions = "\n".join(re.search(
            r"static void " + name + r"\([^)]*\)\s*\{.*?\n\}",
            source, re.S).group() for name in names)
        code = r"""
#include <assert.h>
#include <stdint.h>
#include "safety_diagnostics.h"
volatile safety_abort_diagnostic_t g_safety_first_abort;
static uint64_t now_ms, heartbeat, safety_heartbeat_missing_since_ms;
static uint32_t aborted, allowed = 1, calls;
static uint32_t safety_heartbeat_timeout_count;
#define SAFETY_HEARTBEAT_TIMEOUT_MS 10000ULL
#define THREAD_COMM_LINK_LOST_MS 1500ULL
static inline void thread_comm_link_lost(uint64_t t) { (void)t; } /* tests/test_pilot_refusal.py */
static uint64_t telemetry_event_clock_snapshot(void){return 9000;}
static uint64_t safety_now_ms(void) { return now_ms; }
static uint64_t thread_comm_get_groundstation_heartbeat_ms(void) { return heartbeat; }
static uint32_t thread_comm_abort_allowed(void) { return allowed; }
/* The owner arms it; an untouched bay is not armed before a first heartbeat. */
static uint32_t thread_comm_heartbeat_abort_allowed(void) { return allowed && heartbeat; }
static uint32_t flight_state_now(void);
static uint32_t thread_comm_get_flight_state(void) { return flight_state_now(); }
static uint32_t suppressed;
static uint8_t thread_comm_request_local_abort(uint32_t reason,uint64_t at,uint64_t hb,uint32_t state,uint32_t detail,uint64_t utc,uint8_t heartbeat_only) {
 (void)heartbeat_only;if(aborted||suppressed)return 0;aborted=1;calls++;
 safety_record_first_abort(reason,at,hb,state,detail,0,utc);return 1;
}
"""
        if valve:
            # Count retained Abort admission, not the removed redundant notification.
            code = code.replace("aborted=1;return 1;", "aborted=1;calls++;return 1;")
            code += r"""
typedef uint32_t GPIO_PinState;
#define Continuity_GPIO_Port 0
#define Continuity_Pin 0
#define CONTINUITY_PRESENT_STATE 1
#define VALVE_FLIGHT_STATE_LAUNCH 7
#define CMD_ABORT 0
#define TX_NO_WAIT 0
static uint32_t continuity=1, safety_last_continuity_state;
static uint32_t safety_continuity_loss_count, safety_continuity_loss_latched_count;
static uint64_t safety_launch_continuity_loss_since_ms;
static uint32_t flight_state = 3, launch_latch;
static uint8_t board_launch_latch_is_set(void) { return (uint8_t)launch_latch; }
static uint32_t HAL_GPIO_ReadPin(int p, int n) { (void)p; (void)n; return continuity; }
#include "continuity_debounce.h"
static continuity_debounce_t safety_continuity;
static void safety_check_continuity(void);
/* `samples` safety-thread passes (10 ms apart) with the pin at `level`. */
static void hold(uint32_t level, unsigned samples) {
    continuity = level;
    while (samples--) { safety_check_continuity(); now_ms += 10; }
}
"""
        else:
            code += "static void main_task_force_outputs_safe_off(void) { calls++; }\n"
        if valve:
            code += "static uint32_t flight_state_now(void) { return flight_state; }\n"
        else:
            code += "static uint32_t flight_state_now(void) { return 3; }\n"
        code += functions + r"""
int main(void) {
    /* Ten minutes of regular heartbeats, including concurrent newer samples.
     * This exercises the timeout logic, not a full-system traffic soak. */
    for (uint64_t t = 1; t <= 600000; t += 10) {
        now_ms=t;
        heartbeat=(t % 30 == 1) ? t + 1 : t;
        safety_check_heartbeat();
        assert(!aborted && !g_safety_first_abort.reason);
    }
    safety_heartbeat_missing_since_ms=0; heartbeat=101; now_ms=100;
    safety_check_heartbeat(); assert(!aborted && !g_safety_first_abort.reason);
    heartbeat=100; now_ms=10099;
    safety_check_heartbeat(); assert(!aborted && !g_safety_first_abort.reason);
    now_ms=10100; safety_check_heartbeat();
    assert(aborted && calls==1);
    assert(g_safety_first_abort.reason==SAFETY_ABORT_HEARTBEAT);
    assert(g_safety_first_abort.at_ms==10100);
    assert(g_safety_first_abort.last_heartbeat_ms==100);
    now_ms=12000; safety_check_heartbeat();
    assert(g_safety_first_abort.at_ms==10100);
    safety_record_first_abort(SAFETY_ABORT_ADC_START, 9999, 0, 0, 9, 0, 12345);
    assert(g_safety_first_abort.reason==SAFETY_ABORT_HEARTBEAT);
    g_safety_first_abort=(safety_abort_diagnostic_t){0};
    safety_record_first_abort(SAFETY_ABORT_ADC_START, 9999, 0, 0, 9, 1, 12345);
    assert(g_safety_first_abort.reason==0);
    aborted=0; heartbeat=0; now_ms=10000;
    safety_heartbeat_missing_since_ms=0;
    safety_check_heartbeat(); assert(!aborted);
    now_ms=15000; safety_check_heartbeat();
"""
        if valve:
            code += r"""
    assert(!aborted); /* Preserve Valve standalone boot policy. */
    /* Glitches shorter than the debounce window never abort (Fill/Armed). */
    for (unsigned run = 1; run < CONTINUITY_DEBOUNCE_SAMPLES; run++) {
        hold(0, run); assert(!aborted && !g_safety_first_abort.reason);
        hold(1, 1); assert(!aborted);
    }
    for (unsigned i = 0; i < 1000; i++) { hold(0, 1); hold(1, 1); }
    assert(!aborted && safety_continuity_loss_latched_count == 0);
    /* A real break aborts once confirmed: CONTINUITY_DEBOUNCE_SAMPLES
     * samples, 30 ms after its first sample. */
    now_ms=15000; hold(0, CONTINUITY_DEBOUNCE_SAMPLES - 1); assert(!aborted);
    hold(0, 1);
    assert(aborted && g_safety_first_abort.reason==SAFETY_ABORT_CONTINUITY);
    assert(g_safety_first_abort.at_ms==15000 + 10 * (CONTINUITY_DEBOUNCE_SAMPLES - 1));
    assert(g_safety_first_abort.at_ms - 15000 <= 50 && g_safety_first_abort.detail==0);
    heartbeat=1; now_ms=20000; safety_check_heartbeat();
    assert(g_safety_first_abort.reason==SAFETY_ABORT_CONTINUITY);
    /* After Launch a break never aborts; it feeds the auto-vent countdown
     * from its first sample, also after a reset (latch, flight state Startup). */
    for (int retained = 0; retained < 2; retained++) {
        aborted=0; allowed=0; hold(1, CONTINUITY_DEBOUNCE_SAMPLES);
        assert(safety_launch_continuity_loss_since_ms==0);
        flight_state = retained ? 0 : 7; launch_latch = 1;
        /* A single glitch does not start the countdown. */
        now_ms=30000; hold(0, CONTINUITY_DEBOUNCE_SAMPLES - 1); hold(1, 1);
        assert(safety_launch_continuity_loss_since_ms==0);
        now_ms=40000; hold(0, CONTINUITY_DEBOUNCE_SAMPLES - 1);
        assert(safety_launch_continuity_loss_since_ms==0);
        hold(0, 1);
        assert(!aborted && safety_launch_continuity_loss_since_ms==40000);
        now_ms=45000; hold(0, 1);
        assert(safety_launch_continuity_loss_since_ms==40000);
        /* A one-sample "intact" glitch during the break keeps it counting. */
        hold(1, 1); assert(safety_launch_continuity_loss_since_ms==40000);
        hold(1, CONTINUITY_DEBOUNCE_SAMPLES);
        assert(safety_launch_continuity_loss_since_ms==0);
        now_ms=0; hold(0, CONTINUITY_DEBOUNCE_SAMPLES);
        assert(safety_launch_continuity_loss_since_ms==1);
        hold(1, CONTINUITY_DEBOUNCE_SAMPLES);
    }
    /* Before Launch with Abort not allowed (Startup): no countdown input. */
    flight_state=0; launch_latch=0; now_ms=50000; hold(0, CONTINUITY_DEBOUNCE_SAMPLES);
    assert(safety_launch_continuity_loss_since_ms==0);
    /* That break carried over into Launch counts from Launch, as before. */
    flight_state=7; launch_latch=1; now_ms=60000; hold(0, 1);
    assert(!aborted && safety_launch_continuity_loss_since_ms==60000);
    hold(1, CONTINUITY_DEBOUNCE_SAMPLES); assert(safety_launch_continuity_loss_since_ms==0);
    launch_latch=0; flight_state=3; allowed=1; continuity=1;
"""
        else:
            code += r"""
    assert(aborted);
    assert(g_safety_first_abort.reason==SAFETY_ABORT_INITIAL_HEARTBEAT);
"""
        code += r"""
    /* A rejected automatic claim must not create a false first cause/effect. */
    aborted=0;suppressed=1;safety_heartbeat_missing_since_ms=0;heartbeat=1;now_ms=30000;
    g_safety_first_abort=(safety_abort_diagnostic_t){0};
    unsigned prior_calls=calls;safety_check_heartbeat();
    assert(!aborted&&!g_safety_first_abort.reason&&calls==prior_calls);
"""
        code += "}\n"
        with tempfile.TemporaryDirectory() as tmp:
            binary = str(pathlib.Path(tmp) / "safety-checks")
            subprocess.run(["cc", "-std=c11", "-Wall", "-Wextra", "-Werror",
                            "-I", str(ROOT / "Core/Inc"), "-x", "c", "-", "-o", binary],
                           input=code, text=True, check=True)
            subprocess.run([binary], check=True)
