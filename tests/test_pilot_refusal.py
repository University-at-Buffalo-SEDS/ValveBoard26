"""A manual Pilot open sent before or during a loss of the station link.

Commands and heartbeats go through the production packet handlers, state owner,
safety check and control functions; the SDK, time and registers are host stubs."""
import pathlib
import subprocess
import unittest

import test_link_loss
from test_launch_abort_policy import function

ROOT = pathlib.Path(__file__).resolve().parents[1]
PEER = (ROOT / 'tests/fixtures/launch_exchange/actuator_peer.inc').read_text()

STUBS = r"""
#define TELEMETRY_ENABLED 1
typedef int SedsResult;
enum { SEDS_OK = 0, SEDS_BAD_ARG = -1, SEDS_IO = -9, SEDS_HANDLER_ERROR = -3 };
enum { SEDS_DT_HEARTBEAT = 106, SEDS_DT_VALVE_COMMAND = 245583120, SEDS_DT_WARNING = 7, SEDS_DT_LAUNCH_EXCHANGE = 202 };
typedef struct {
    uint32_t ty; const char *sender; size_t sender_len; const uint8_t *payload; size_t payload_len;
    uint64_t timestamp; uint16_t time_epoch;
} SedsPacketView;
#include "network_stamp.h"
#include "ground_heartbeat_owner.h"
static struct { void *r; } g_router = {(void *)1};
static uint64_t station_ms; /* Launch age: the station's clock now. */
static uint8_t age_kind;        /* 1: newer epoch than the board's, no age. */
static SedsResult seds_router_network_stamp_age_ms(void *r, uint16_t e, uint64_t t, uint8_t *k, int64_t *a) {
    (void)r; (void)e; *k = age_kind; *a = age_kind ? 0 : (int64_t)station_ms - (int64_t)t; return SEDS_OK;
}
static int no_time; /* Nothing heard since the board's start. */
typedef struct { uint8_t state, is_reference, holding, last_step_reason; uint32_t last_sample_age_ms, last_step_age_ms; } SedsTimeSyncStatus;
static SedsTimeSyncStatus time_status = {.state = 2, .last_step_age_ms = UINT32_MAX};
static SedsResult seds_router_get_timesync_status(void *r, SedsTimeSyncStatus *s) { (void)r; *s = time_status; return SEDS_OK; }
static SedsResult seds_router_get_network_time_ms_with_epoch(void *r, uint64_t *t, uint16_t *e) {
    (void)r; *t = UINT64_C(1794183589988); *e = 0; return no_time ? SEDS_IO : SEDS_OK;
}
static int32_t seds_pkt_get_u8(const SedsPacketView *p, uint8_t *v, size_t n) { (void)n; *v = p->payload[0]; return 1; }
static unsigned refusals, warnings, pilot_reports, sdk_reject;
static uint8_t reported_pilot;
static char warning[160];
static SedsResult board_recovery_refused(void) { refusals++; return SEDS_OK; }
static SedsResult board_recovery_sync_command_cutoff(void) { return SEDS_OK; }
static uint8_t board_recovery_command_is_stale(const SedsPacketView *p) { (void)p; return 0; }
static bool board_recovery_manual_stop_source_allowed(void *r, const SedsPacketView *p) { (void)r; (void)p; return false; }
static int telemetry_broadcast_abort(const char *s) { (void)s; return 0; }
static SedsResult sim_probe_heartbeat_handler(const SedsPacketView *p, void *u) { (void)p; (void)u; return SEDS_OK; }
static uint64_t telemetry_now_ms(void) { return now_ms; }
unsigned long tx_time_get(void) { return (unsigned long)now_ms; }
static uint32_t g_sim_valve_commands_received, g_sim_valve_open_seen, g_sim_groundstation_confirmation_received;
static uint32_t g_heartbeat_handler_count, g_heartbeat_handler_error_count;
static uint32_t g_sim_valve_commands_executed, g_sim_last_valve_command, g_sim_pilot_valve_state;
static uint64_t g_sim_last_valve_command_ms;
static int32_t g_sim_pilot_solenoid_result;
static uint8_t g_pilot_valve_state;
static int solenoidOn(int *p) { (void)p; pilot_port.ODR = 1; return 0; }
static SedsResult publish_umbilical_status(uint8_t id, uint8_t on) {
    assert(!g_thread_comm_state_mutex.locked);
    if (id == CMD_PILOT_OPEN) { pilot_reports++; reported_pilot = on; }
    return SEDS_OK;
}
static SedsResult log_telemetry_string_asynchronous(uint32_t ty, const char *text) {
    assert(ty == SEDS_DT_WARNING && !g_thread_comm_state_mutex.locked && strlen(text) < sizeof warning);
    if (sdk_reject) return SEDS_IO;
    warnings++; strcpy(warning, text); return SEDS_OK;
}
static uint64_t telemetry_stamp_network_ms(uint64_t k) { return k; }
static void telemetry_publish_flight_state_at(uint8_t s, uint64_t t) { (void)s; (void)t; }
static void launch_network_handle(const SedsPacketView *p) { (void)p; }
static uint8_t overpressure_refused(thread_comm_msg_t c) { (void)c; return 0; } /* tests/test_overpressure.py */
static void vent_operator_command(void) {}
static void main_thread_force_outputs_safe_off(void) { abort(); }
static thread_comm_launch_owner_t g_launch_owner;
static uint8_t g_launch_sequence_pilot_opened, g_launch_sequence_completed;
static uint32_t g_launch_manual_epoch, g_launch_sequence_start_count, g_launch_sequence_service_count;
static uint32_t g_launch_sequence_pilot_attempt_count, g_launch_sequence_finish_count;
static ULONG g_launch_sequence_last_elapsed_ticks, g_launch_sequence_start_ticks;
static ULONG g_launch_sequence_pilot_open_ticks, g_launch_sequence_last_pilot_status_ticks;
#define OVERPRESSURE_RETRY_TICKS 50U
"""

MAIN = r"""
#define T UINT64_C(1794183589988)
#define EPOCH 3U
static uint16_t epoch = EPOCH;
static void safety(void) { safety_check_heartbeat(); safety_check_continuity(); }
ACTUATOR_PEER
static void control(void) { /* One control pass. */
    thread_comm_msg_t m; uint32_t e;
    peer_pass();
    service_link_refusals(); service_launch_sequence_request();
    while (thread_comm_receive_owned(&m, &e) == TX_SUCCESS) handle_command(m, e);
    service_launch_sequence();
}
static void until(uint64_t ms) { while (now_ms < ms) { now_ms += 10; safety(); control(); } }
static void heard(uint64_t ms, uint64_t stamp) {
    until(ms);
    const SedsPacketView p = {.ty = SEDS_DT_HEARTBEAT, .sender = "GS", .sender_len = 2, .timestamp = stamp, .time_epoch = epoch};
    assert(Heartbeat_handler(&p, 0) == SEDS_OK && control_packet_handler(&p, 0) == SEDS_OK); /* Both endpoints. */
}
/* Every command is acknowledged, so SEDSnet does not retry a refused one. */
static void command(uint8_t cmd, uint64_t stamp) {
    const SedsPacketView p = {.ty = SEDS_DT_VALVE_COMMAND, .sender = "GS", .sender_len = 2,
                              .payload = &cmd, .payload_len = 1, .timestamp = stamp, .time_epoch = epoch};
    assert(Valve_Command_handler(&p, 0) == SEDS_OK); control();
}
static void try_again(uint64_t stamp) { /* Not acknowledged: SEDSnet delivers it again. */
    static const uint8_t launch = CMD_SEQUENCE;
    const SedsPacketView p = {.ty = SEDS_DT_VALVE_COMMAND, .sender = "GS", .sender_len = 2,
                              .payload = &launch, .payload_len = 1, .timestamp = stamp, .time_epoch = epoch};
    assert(Valve_Command_handler(&p, 0) == SEDS_HANDLER_ERROR); control();
}
static void refused(uint64_t stamp) {
    const unsigned r = refusals; const uint32_t odr = pilot_port.ODR;
    command(CMD_PILOT_OPEN, stamp); assert(refusals == r + 1 && pilot_port.ODR == odr);
}
static void opens(uint8_t cmd, uint64_t stamp) {
    const unsigned r = refusals;
    pilot_port.ODR = 0; command(cmd, stamp); assert(refusals == r && pilot_port.ODR == 1);
}
static inline void kept_closed(uint64_t stamp) { pilot_port.ODR = 0; command(CMD_PILOT_OPEN, stamp); assert(pilot_port.ODR == 0); }
static void closes(uint64_t stamp) { command(CMD_PILOT_CLOSE, stamp); assert(pilot_port.ODR == 0); }
/* Everything but a manual Pilot open, with a stamp from before the loss. */
static void others_pass(uint64_t old) {
    const unsigned r = refusals;
    pilot_port.ODR = 1; closes(old);
    command(CMD_NORMALLY_OPEN_CLOSE, old); command(CMD_DUMP_CLOSE, old); assert(outputs() == 0U);
    command(CMD_NORMALLY_OPEN_OPEN, old); assert(outputs() == 2U); command(CMD_DUMP_OPEN, old); assert(outputs() == 6U);
    command(CMD_NORMALLY_OPEN_CLOSE | 0x80U, old); command(CMD_DUMP_CLOSE | 0x80U, old); assert(outputs() == 0U);
    opens(CMD_PILOT_OPEN | 0x80U, old); /* Cold flow, the station's overpressure opening. */
    command(CMD_PILOT_CLOSE | 0x80U, old); assert(outputs() == 0U && refusals == r);
}
int main(int argc, char **argv) {
    assert(argc == 3);
#define CASE(name) (!strcmp(argv[1], name))
    const uint8_t state = (uint8_t)atoi(argv[2]);
    TX_BYTE_POOL pool = {0};
    assert(thread_comm_init(&pool) == 0);
    (void)read_outputs; (void)prepare; (void)beat; (void)run_to; (void)tick; (void)relief; (void)pilot;
    board_recovery_bind_owner(recovery_read_outputs, recovery_prepare_outputs, finish);
    launch_link_init(); assert(thread_comm_bind_launch_stop(launch_stop_locked) == 0);
    boot_outputs(); pilot_port.ODR = 0;
    assert(thread_comm_set_flight_state(state) == 0);
    if (CASE("boot")) { /* First seconds after a reset, the station already sending. */
        until(30); refused(T - 3000); others_pass(T - 3000);
        heard(100, T + 100); refused(T + 99); refused(T + 101);
        heard(600, T + 600); refused(T + 601);
        heard(1100, T + 1100); refused(T + 1100); opens(CMD_PILOT_OPEN, T + 1101);
        until(1200); assert(warnings >= 1 && !aborted()); return 0;
    }
    if (CASE("boot_launch")) { /* Launch has its own admission. */
        until(30); station_ms = T + 30; command(CMD_SEQUENCE, T + 20);
        assert(board_launch_latch_is_set() && !refusals);
        until(10010); assert(!pilot_port.ODR); until(10030); assert(pilot_port.ODR); return 0;
    }
    if (CASE("boot_overpressure")) {
        static const uint8_t open = CMD_PILOT_OPEN;
        assert(g_link_hold && thread_comm_overpressure_effect(THREAD_COMM_OVERPRESSURE_REFUSE_ABORT, apply_manual_valve_locked, (void *)&open));
        assert(pilot_port.ODR); return 0;
    }
    heard(100, T + 100); heard(600, T + 600); heard(1100, T + 1100);
    no_servo_close(); dump_servo_close();
    if (CASE("healthy")) { /* A test by hand, for a minute, also with a heartbeat lost now and then. */
        for (uint64_t t = 1600; t < 60000; t += 500) {
            if (t % 5000 != 1600) heard(t, T + t); else until(t);
            opens(CMD_PILOT_OPEN, T + t + 1); closes(T + t + 2);
        }
        assert(!refusals && !warnings); return 0;
    }
    if (CASE("short_gap")) { /* Less than 1.5 s is no loss. */
        until(2590); opens(CMD_PILOT_OPEN, T + 1200); heard(2590, T + 2590); opens(CMD_PILOT_OPEN, T + 1200); return 0;
    }
    if (CASE("at_the_limit")) { until(2600); refused(T + 1200); return 0; }
    if (CASE("launch") || CASE("launch_retry")) { /* Accepted, then the link is gone for 5 s. */
        station_ms = T + 1200; until(1200); command(CMD_SEQUENCE, T + 1200);
        assert(board_launch_latch_is_set());
        until(6200); assert(g_link_hold);
        if (CASE("launch_retry")) { station_ms = T + 6200; command(CMD_SEQUENCE, T + 1200); }
        heard(6200, T + 6200);
        refused(T + 1150); /* A manual open from before the loss does not open it early. */
        heard(6700, T + 6700); heard(7200, T + 7200);
        until(11190); assert(!pilot_port.ODR); until(11200); assert(pilot_port.ODR);
        until(12690); assert(pilot_port.ODR); until(12700); assert(!pilot_port.ODR);
        assert(g_launch_sequence_start_count == 1 && g_launch_sequence_completed && !aborted()); return 0;
    }
    if (CASE("after_launch")) { /* Pressed during an accepted Launch: refused; after its sequence: passes, also late. */
        station_ms = T + 1200; until(1200); command(CMD_SEQUENCE, T + 1200); assert(board_launch_latch_is_set());
        until(6000); assert(g_link_hold);
        refused(T + 1199); refused(T + 1200); /* Pressed before it: Pilot must not open ahead of the igniter. */
        /* Pressed during the launch: refused (msg219 item 2), also once the link is back; closes still pass. */
        kept_closed(T + 5900); closes(T + 5901);
        heard(6200, T + 6200); kept_closed(T + 5902); closes(T + 5903);
        until(11190); assert(!pilot_port.ODR); until(11200); assert(pilot_port.ODR); until(12700); assert(!pilot_port.ODR);
        until(20000); opens(CMD_PILOT_OPEN, T + 19000); assert(!aborted()); return 0; /* After the sequence. */
    }
    if (CASE("state_only")) { /* The station's Launch state without the Launch command is no accepted launch. */
        assert(thread_comm_apply_network_flight_state(VALVE_FLIGHT_STATE_LAUNCH, T + 1200) == TX_SUCCESS);
        until(5000); assert(g_link_hold); refused(T + 4000); return 0;
    }
    if (CASE("launch_lost")) { /* The link is lost again from before until after the opening. */
        station_ms = T + 1200; until(1200); command(CMD_SEQUENCE, T + 1200);
        until(11200); assert(g_link_hold && pilot_port.ODR && !aborted()); return 0;
    }
    if (CASE("late_launch")) { /* Pressed before the loss, arrives after it: as before this rule. */
        until(5000); station_ms = T + 5000; command(CMD_SEQUENCE, T + 1200);
        assert(board_launch_latch_is_set() && !refusals);
        until(11190); assert(!pilot_port.ODR); until(11200); assert(pilot_port.ODR); return 0;
    }
    if (CASE("later_time") || CASE("later_time_abort") || CASE("no_time")) { /* No age yet: try again, then the stamp counts. */
        const uint64_t stamp = T + 1100;
        if (CASE("no_time")) {
            for (int n = 0; n < 4; n++) { /* Unsynced, its own leader, held, an epoch taken over by name only. */
                time_status = (SedsTimeSyncStatus){.state = n ? 2 : 0, .is_reference = n == 1, .holding = n == 2,
                    .last_step_reason = n == 3 ? 7 : 4, .last_sample_age_ms = 500, .last_step_age_ms = 400};
                try_again(stamp);
            }
            time_status = (SedsTimeSyncStatus){.state = 2, .last_step_reason = 7, .last_sample_age_ms = 300, .last_step_age_ms = 400};
            no_time = 1;
        } else age_kind = 1;
        try_again(stamp); until(now_ms + 250); try_again(stamp);
        assert(!g_launch_sequence_start_count && !refusals && !warnings && !board_launch_latch_is_set());
        if (CASE("later_time_abort")) { command(CMD_ABORT, stamp + 1); until(8000); assert(aborted() && !warnings); return 0; }
        until(5000); no_time = 0; age_kind = 0; station_ms = stamp + 4900;
        command(CMD_SEQUENCE, stamp); assert(board_launch_latch_is_set());
        const uint64_t due = now_ms + 5100;
        age_kind = 1; command(CMD_SEQUENCE, stamp); /* Delivered once more, also with the state owner busy. */
        assert(thread_comm_launch_without_age(stamp, (uint32_t)now_ms) == TX_QUEUE_ERROR);
        until(due - 20); assert(!pilot_port.ODR); until(due + 20); assert(pilot_port.ODR && !warnings && !refusals && !aborted());
        return 0;
    }
    if (CASE("never_time")) { /* Reported once, then refused for good. */
        const uint64_t stamp = T + 1100, from = now_ms;
        age_kind = 1; for (int n = 0; n < 18; n++) { try_again(stamp); until(now_ms + 250); }
        until(from + 4990); assert(!warnings); until(from + 5020); assert(warnings == 1 && !refusals);
        assert(!strcmp(warning, "Valve Board refused Launch: pressed before the connection came back. "
                                "Treat the motor as live. Press ABORT, then Reset all boards."));
        command(CMD_SEQUENCE, stamp); assert(refusals == 1);
        age_kind = 0; station_ms = stamp + 4000; command(CMD_SEQUENCE, stamp); assert(refusals == 2);
        until(now_ms + 12000); assert(warnings == 1 && !g_launch_sequence_start_count && !board_launch_latch_is_set());
        return 0;
    }
    if (CASE("overpressure")) {
        static const uint8_t open = CMD_PILOT_OPEN;
        until(5000); assert(g_link_hold);
        assert(thread_comm_overpressure_effect(THREAD_COMM_OVERPRESSURE_REFUSE_ABORT, apply_manual_valve_locked, (void *)&open));
        assert(pilot_port.ODR); return 0;
    }
    if (CASE("stays_open")) { /* Pilot was open at the loss: nothing closes it, the reported state is the real one. */
        opens(CMD_PILOT_OPEN, T + 1101); until(5000); assert(pilot_port.ODR);
        const unsigned n = pilot_reports;
        refused(T + 1200); until(5010); assert(pilot_reports == n + 1 && reported_pilot == 1); closes(T + 1201); return 0;
    }
    until(5000); /* Link lost. The station pressed open at T + 3000. */
    assert(g_link_hold && !aborted());
    if (CASE("others")) {
        others_pass(T + 3000); heard(5000, T + 5000); others_pass(T + 3000);
        heard(5500, T + 5500); heard(6000, T + 6000); others_pass(T + 3000);
        command(CMD_ABORT, T + 3000); assert(aborted()); return 0;
    }
    if (CASE("abort_held")) { command(CMD_ABORT, T + 3000); assert(aborted()); return 0; }
    if (CASE("late_open") || CASE("sdk_busy")) {
        sdk_reject = CASE("sdk_busy");
        refused(T + 3000); /* Before the first heartbeat. */
        heard(5000, T + 5000); refused(T + 3000); heard(5500, T + 5500); refused(T + 3000);
        heard(6000, T + 6000);
        /* Retries keep the first stamp, as long as they come. */
        for (uint64_t t = 6100; t < 16000; t += 400) { refused(T + 3000); heard(t, T + t); }
        if (sdk_reject) { assert(!warnings); sdk_reject = 0; until(now_ms + 60); }
        assert(warnings == 1 && pilot_reports == 1 && reported_pilot == 0);
        assert(!strcmp(warning, "Valve Board refused Pilot open: sent before or during a connection loss. Press open again."));
        opens(CMD_PILOT_OPEN, T + 16000); assert(warnings == 1);
        refused(T + 3100); until(now_ms + 60); assert(warnings == 2); return 0; /* Another press, its own report. */
    }
    if (CASE("recovered")) { /* Abort, then a reset by the operator: pressed before it stays refused. */
        BoardRecoverySnapshot s;
        until(11100); assert(aborted());
        const unsigned w = warnings; command(CMD_PILOT_OPEN, T + 11000); until(now_ms + 60);
        assert(!pilot_port.ODR && warnings == w); /* Refused for the Abort, not for the link. */
        assert(board_recovery_snapshot(&s) == 0 && board_recovery_begin_prepare(state > 1 ? 1 : state, s.abort_epoch) == 0);
        no_servo_open(); dump_servo_open(); pilot_port.ODR = 0;
        (void)board_recovery_apply_safe(state > 1 ? 1 : state, s.abort_epoch, &s); board_recovery_execute_owned();
        assert(!aborted()); now_ms = 20000;
        refused(T + 11000); heard(20000, T + 20000); heard(20500, T + 20500); heard(21000, T + 21000);
        refused(T + 11000); opens(CMD_PILOT_OPEN, T + 21001); return 0;
    }
    if (CASE("queued_heartbeat")) { /* An old heartbeat comes out of a queue first. */
        heard(5000, T + 2000); refused(T + 3000); heard(5100, T + 5100); heard(5600, T + 5600); heard(6100, T + 6100);
        refused(T + 3000); opens(CMD_PILOT_OPEN, T + 6101); return 0;
    }
    if (CASE("second_loss")) { /* The link drops again while it settles. */
        heard(5000, T + 5000); until(7000); heard(7000, T + 7000); refused(T + 6000); heard(7500, T + 7500); refused(T + 7501);
        heard(8000, T + 8000); refused(T + 7900); opens(CMD_PILOT_OPEN, T + 8001); return 0;
    }
    /* Clock changes over the loss: stamps restart, jump ahead, or a new network time epoch. */
    const uint64_t S = CASE("clock_back") ? 500 : CASE("clock_forward") ? T * 10 : CASE("epoch") ? 1000 : T;
    if (CASE("no_clock")) { /* Unstamped heartbeats never end the hold or change the cutoff. */
        for (uint64_t t = 5000; t < 30000; t += 500) { heard(t, 0); refused(0); refused(T + 3000); }
        others_pass(0); command(CMD_NORMALLY_OPEN_OPEN, 0); command(CMD_DUMP_OPEN, 0);
        heard(30000, T + 30000); heard(30500, T + 30500); heard(30600, 0); heard(31000, T + 31000);
        refused(T + 30900); heard(31100, 0); refused(0); refused(T + 30900); opens(CMD_PILOT_OPEN, T + 31001); return 0;
    }
    if (CASE("same_stamp")) { /* One old heartbeat again and again is not a link. */
        for (uint64_t t = 5000; t < 30000; t += 500) { heard(t, T + 2000); refused(T + 3000); }
        return 0;
    }
    if (CASE("back_while_settling")) {
        heard(5000, T + 5000); heard(5500, T + 5500); heard(5600, 400);
        for (uint64_t t = 6000; t < 8000; t += 500) { heard(t, t - 5200); refused(t - 5199); }
        heard(8000, 2800); opens(CMD_PILOT_OPEN, 2801); return 0;
    }
    if (CASE("epoch")) epoch++;
    heard(5000, S + 5000); heard(5500, S + 5500); refused(S + 5501); heard(6000, S + 6000);
    if (CASE("later_back")) { /* Set back without a new epoch: 7500 starts the 1 s again, 8500 ends it. */
        for (uint64_t t = 6500; t < 8500; t += 500) { heard(t, t - 5500); refused(t - 5499); }
        heard(8500, 3000); opens(CMD_PILOT_OPEN, 3001);
    } else if (CASE("two_late_heartbeats")) { /* Different and advancing, between and right after new ones. */
        heard(6400, T + 2000); heard(6450, T + 2500); refused(T + 3000);
        for (uint64_t t = 6500; t < 12000; t += 500) {
            heard(t, T + t); heard(t + 100, T + 2000 + t / 100); heard(t + 400, T + 2001 + t / 100); refused(T + 3000);
        }
        heard(12400, T + 2600); heard(12900, T + 2700); refused(T + 3000); heard(12950, T + 12950); /* Two new ones lost on top. */
        refused(T + 3000); opens(CMD_PILOT_OPEN, T + 12951);
    } else if (CASE("later_epoch")) { /* Set back with a new epoch: no pause at all. */
        epoch++; opens(CMD_PILOT_OPEN, 1000); epoch--; refused(T + 3000);
    } else if (CASE("later_forward")) {
        opens(CMD_PILOT_OPEN, T * 10); heard(6500, T * 10 + 500); opens(CMD_PILOT_OPEN, T * 10 + 501); refused(T + 3000);
    } else if (CASE("late_heartbeat")) { /* Single old ones between new ones do not lower the cutoff. */
        for (uint64_t t = 6500; t < 9000; t += 500) { heard(t, T + 2000); refused(T + 3000); heard(t + 10, T + t); }
        opens(CMD_PILOT_OPEN, T + 9000);
    } else {
        assert(CASE("clock_back") || CASE("clock_forward") || CASE("epoch"));
        if (CASE("epoch")) { epoch--; refused(T + 3000); epoch++; }
        opens(CMD_PILOT_OPEN, S + 6001);
    }
    return 0;
}
"""


def build(cls, harness, stubs=(STUBS,), link=()):
    """Compile harness with the command, heartbeat and Launch functions of this board."""
    telemetry = (ROOT / 'Core/Src/telemetry.c').read_text()
    main = (ROOT / 'Core/Src/main_thread.c').read_text()
    defines = [line for line in main.splitlines() if line.startswith('#define LAUNCH_SEQUENCE_PILOT_OPEN_D')]
    assert len(defines) == 2
    parts = [stubs[0], (ROOT / 'Core/Src/launch_link.c').read_text(), *defines, '#define LAUNCH_SEQUENCE_PILOT_STATUS_PERIOD_TICKS 100U',
             next(line for line in main.splitlines() if line.endswith('LaunchStart;')),
             '#define REFUSED_NO_IGNITER 4U', 'static uint8_t g_launch_stopped;',
             next(line for line in telemetry.splitlines() if line.startswith('#define NETWORK_UTC_FLOOR_MS'))]
    parts += [function(telemetry, n) for n in (
        'launch_monotonic_tick', 'launch_clock_valid', 'admit_timed_launch', 'network_admission_result',
        'Valve_Command_handler', 'Heartbeat_handler', 'control_packet_handler')]
    parts += [*stubs[1:], 'static void apply_automatic_valve(uint8_t command);']
    parts += [function(main, n) for n in (
        'ms_to_ticks', 'launch_stop_locked', 'start_launch_sequence_locked', 'start_launch_sequence', 'service_launch_sequence_request',
        'service_launch_sequence_locked', 'service_launch_sequence', 'apply_automatic_valve',
        'apply_manual_valve_locked', 'service_link_refusals', 'handle_command')]
    test_link_loss.build(cls, harness.replace('ACTUATOR_PEER', PEER), '\n' + '\n'.join(parts), (str(ROOT / 'Core/Src/launch_exchange.c'), *link))


class PilotRefusalTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        build(cls, test_link_loss.HARNESS.split('int main(')[0] + MAIN)

    def each(self, *scenarios, states=(0, 1, 2, 6)):
        for scenario in scenarios:
            for state in states:
                with self.subTest(scenario=scenario, state=state):
                    subprocess.run([str(self.exe), scenario, str(state)], check=True)

    def test_an_open_from_before_or_during_a_loss_is_refused_and_reported_once(self):
        self.each('late_open', 'sdk_busy', 'at_the_limit', 'stays_open', 'queued_heartbeat', 'second_loss')

    def test_a_manual_open_on_a_healthy_link_passes(self):
        self.each('healthy', 'short_gap')

    def test_closes_vent_dump_abort_and_automatic_commands_pass(self):
        self.each('others', 'abort_held')

    def test_launch_opens_pilot_through_a_loss(self):
        self.each('launch', 'launch_retry', 'launch_lost', 'late_launch', 'boot_launch', states=(2, 6))

    def test_an_open_by_hand_is_refused_during_a_launch_and_passes_after_it(self):
        self.each('after_launch', 'state_only', states=(2, 6))

    def test_a_launch_without_an_age_waits_and_is_reported_if_never_admitted(self):
        self.each('later_time', 'later_time_abort', 'no_time', 'never_time', states=(1, 6))

    def test_the_overpressure_opening_passes(self):
        self.each('overpressure', 'boot_overpressure')

    def test_after_a_reset_and_after_an_abort(self):
        self.each('boot', 'recovered')

    def test_clock_changes_do_not_lock_the_operator_out(self):
        self.each('clock_back', 'clock_forward', 'epoch',
                  'later_back', 'later_epoch', 'later_forward', 'back_while_settling')

    def test_late_heartbeats_do_not_admit_an_old_open(self):
        self.each('late_heartbeat', 'two_late_heartbeats', 'same_stamp', 'no_clock')

    def test_the_control_loop_reports_before_its_abort_branch(self):
        entry = function((ROOT / 'Core/Src/main_thread.c').read_text(), 'main_thread_entry')
        loop = entry[entry.index('for (;;)'):]
        self.assertLess(loop.index('service_link_refusals();'), loop.index('if (thread_comm_get_abort() != 0U)'))


if __name__ == '__main__':
    unittest.main()
