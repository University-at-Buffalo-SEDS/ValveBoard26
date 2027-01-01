#include "persistent_store_health.h"
#include "board_watchdog.h"
// main_thread.c
#include "VB-Threads.h"
#include "tx_api.h"
#include "telemetry.h"
#include "status_report_retry.h"
#include "can_bus.h"
#include "main.h"
#include "thread_comm.h"
#include "board_abort_latch.h"
#include "board_recovery.h"
#include "board_bootstrap_storage.h"
#include "solenoid_driver.h"
#include "servo_driver.h"
#include "overpressure.h"
#include "vent_countdown.h"
#include "launch_link.h"
#include "telemetry_event_clock.h"
#include <stdbool.h>

TX_THREAD main_thread;

/* Two KiB of the former 11 KiB went to the publishing tasks (data
 * acquisition, PT SD). Control's deepest measured use was about 5.2 KiB, a
 * warning published through SEDSnet's fair-admission eviction (dropped in
 * SEDSnet 12); 9 KiB kept close to 4 KiB above it. The Release ELF's call
 * graph shows that admission path 504 B shallower without it (688 B on the
 * SEDSnet 12.0 preview), so 9 KiB keeps at least that margin. It stays
 * until the network simulation's stack probe re-measures it: the whole-graph
 * static bound (about 14.4 KiB, router paths that cannot all nest at run
 * time) cannot size it. */
#define MAIN_THREAD_STACK_SIZE (9U * 1024U)
/* GSE confirms a valve only while its newest report is at most 2 s old,
 * counted from this board's timestamp. Report twice a second so one lost,
 * late or refused report (plus transport and clock age) cannot let the
 * station's confirmation lapse; at 1 s, two periods already filled the window. */
#define UMBILICAL_STATUS_PERIOD_TICKS ((TX_TIMER_TICKS_PER_SECOND >= 2U) ? (TX_TIMER_TICKS_PER_SECOND / 2U) : 1U)
#define LAUNCH_SEQUENCE_PILOT_OPEN_DELAY_MS 10000U
_Static_assert(THREAD_COMM_LAUNCH_EFFECT_DELAY_MS == LAUNCH_SEQUENCE_PILOT_OPEN_DELAY_MS,"Launch timeline delay drift");
#define LAUNCH_SEQUENCE_PILOT_OPEN_DURATION_MS 1500U
#define LAUNCH_SEQUENCE_PILOT_STATUS_PERIOD_TICKS \
    ((TX_TIMER_TICKS_PER_SECOND >= 10U) ? (TX_TIMER_TICKS_PER_SECOND / 10U) : 1U)
#define MAIN_THREAD_MAX_COMMANDS_PER_TICK 4U
#define ABORT_STATUS_PERIOD_TICKS UMBILICAL_STATUS_PERIOD_TICKS
#define ABORT_LED_PERIOD_TICKS ((TX_TIMER_TICKS_PER_SECOND >= 2U) ? (TX_TIMER_TICKS_PER_SECOND / 2U) : 1U)


static uint8_t g_aborted = 0U; 
static uint8_t g_pilot_valve_state = 0U;
static uint8_t g_no_servo_open_state = 0U;
static uint8_t g_nitrous_servo_open_state = 0U;
static uint8_t g_launch_sequence_active = 0U;
static uint32_t g_launch_manual_epoch;
static thread_comm_launch_owner_t g_launch_owner;
static uint8_t g_launch_sequence_pilot_opened = 0U;
static uint8_t g_launch_sequence_completed = 0U;
static volatile uint8_t g_outputs_initialized = 0U;
static volatile uint32_t g_launch_sequence_start_count = 0U;
static volatile uint32_t g_launch_sequence_service_count = 0U;
static volatile uint32_t g_launch_sequence_pilot_attempt_count = 0U;
static volatile uint32_t g_launch_sequence_finish_count = 0U;
static volatile uint32_t g_launch_sequence_abort_seen_count = 0U;
volatile uint32_t g_sim_valve_commands_executed = 0U;
volatile uint32_t g_sim_last_valve_command = UINT32_MAX;
volatile uint64_t g_sim_last_valve_command_ms = 0;
volatile uint32_t g_sim_pilot_valve_state = 0U;
volatile uint32_t g_sim_valve_aborted = 0U;
volatile int32_t g_sim_pilot_solenoid_result = 0;
static volatile ULONG g_launch_sequence_last_elapsed_ticks = 0U;
static ULONG g_launch_sequence_start_ticks = 0U;
static ULONG g_launch_sequence_pilot_open_ticks = 0U;
static ULONG g_launch_sequence_last_pilot_status_ticks = 0U;
static ULONG g_abort_last_status_ticks = 0U;
static ULONG g_abort_last_led_ticks = 0U;
static ULONG main_thread_stack[MAIN_THREAD_STACK_SIZE / sizeof(ULONG)];

// Umbilical GPIO inputs 
solenoid_t pilot_solenoid = {Solenoid_GPIO_Port, Solenoid_Pin, Solenoid_GPIO_Port, Solenoid_Pin, NULL, 0, 5};



static ULONG ms_to_ticks(uint32_t ms)
{
    ULONG ticks = (ULONG)(((uint64_t)ms * (uint64_t)TX_TIMER_TICKS_PER_SECOND + 999ULL) / 1000ULL);
    return (ticks == 0U) ? 1U : ticks;
}

static void publish_all_umbilical_statuses(void){
    static uint8_t published_once = 0U;
    static ULONG last_publish_ticks = 0U;
    ULONG now = tx_time_get();

    if ((published_once != 0U) &&
        ((ULONG)(now - last_publish_ticks) < UMBILICAL_STATUS_PERIOD_TICKS))
    {
        return;
    }

    (void)publish_umbilical_status(CMD_PILOT_OPEN, g_pilot_valve_state);
    (void)publish_umbilical_status(CMD_NORMALLY_OPEN_OPEN, g_no_servo_open_state);
    (void)publish_umbilical_status(CMD_DUMP_OPEN, g_nitrous_servo_open_state);
    (void)publish_umbilical_status(CMD_SEQUENCE, g_launch_sequence_active);

    published_once = 1U;
    last_publish_ticks = now;
}

static void publish_abort_umbilical_statuses(void)
{
    (void)publish_umbilical_status(CMD_PILOT_OPEN, g_pilot_valve_state);
    (void)publish_umbilical_status(CMD_NORMALLY_OPEN_OPEN, g_no_servo_open_state);
    (void)publish_umbilical_status(CMD_DUMP_OPEN, g_nitrous_servo_open_state);
    (void)publish_umbilical_status(CMD_SEQUENCE, g_launch_sequence_active);
    g_abort_last_status_ticks = tx_time_get();
}

void pilot_valve_on(void){
    const int result = solenoidOn(&pilot_solenoid);
    g_sim_pilot_solenoid_result = (int32_t)result;
    if (result == 0) {
        g_pilot_valve_state = 1U;
        g_sim_pilot_valve_state = 1U;
    }
    /* A rejected open still needs an immediate actual-state confirmation. */
    (void)publish_umbilical_status(CMD_PILOT_OPEN, g_pilot_valve_state);
}

void pilot_valve_off(void)
{
    solenoidOff(&pilot_solenoid);
    g_pilot_valve_state = 0U;
    g_sim_pilot_valve_state = 0U;
    (void)publish_umbilical_status(CMD_PILOT_OPEN, g_pilot_valve_state);
}

static void nitrous_valve_open(void)
{
    dump_servo_open();
    g_nitrous_servo_open_state = 1U;
    (void)publish_umbilical_status(CMD_DUMP_OPEN, g_nitrous_servo_open_state);
}



static void normally_open_valve_open(void)
{
    no_servo_open();
    g_no_servo_open_state = 1U;
    (void)publish_umbilical_status(CMD_NORMALLY_OPEN_OPEN, g_no_servo_open_state);
}

/* The TAMP launch marker survives watchdog, brownout and NRST resets. After an
 * accepted, unaborted Launch a reset must not drain the tank of a burning
 * motor; only an explicit Stop, an operator valve command or the post-Launch
 * auto-vent (vent_countdown.h) opens Vent/Dump. Once auto-vented, the
 * retained vent marker keeps a reset from closing them again. */
static uint8_t post_launch_reset_hold(void)
{
    return board_launch_latch_is_set() && !board_abort_latch_is_set() && !board_vent_marker_vented();
}



/* Called under actual shared state owner. Register-only/driver bounded writes. */
static void manual_stop_apply_locked(void)
{
    g_launch_sequence_active=0U;
    g_launch_sequence_pilot_opened=0U;g_launch_sequence_pilot_open_ticks=0U;
    no_servo_open();dump_servo_open();solenoidOff(&pilot_solenoid);
    g_no_servo_open_state=g_nitrous_servo_open_state=1U;g_pilot_valve_state=0U;
    g_sim_pilot_valve_state=0U;
}

/* The launch did not go through. Called under the shared state owner. Vent and Dump stay. */
static uint8_t g_launch_stopped; /* Reported by service_link_refusals. */
static void launch_stop_locked(void)
{
    if(g_launch_sequence_pilot_opened){solenoidOff(&pilot_solenoid);g_pilot_valve_state=g_sim_pilot_valve_state=0U;}
    g_launch_sequence_active=0U;g_launch_sequence_pilot_opened=0U;g_launch_sequence_pilot_open_ticks=0U;
    g_launch_stopped=1U;
}

static void main_thread_force_outputs_safe_off(void)
{
    g_launch_sequence_active = 0U;
    g_launch_sequence_pilot_opened = 0U;
    g_launch_sequence_pilot_open_ticks = 0U;

    if (g_outputs_initialized == 0U)
    {
        return;
    }

    no_servo_open();
    dump_servo_open();
    solenoidOff(&pilot_solenoid);

    g_no_servo_open_state = 1U;
    g_nitrous_servo_open_state = 1U;
    g_pilot_valve_state = 0U;
}

typedef struct{uint32_t epoch;uint32_t now;uint8_t started;} LaunchStart;
static void start_launch_sequence_locked(void*context){
 LaunchStart*q=context;if(g_launch_sequence_active)return;
 g_launch_manual_epoch=q->epoch;
    g_launch_sequence_active = 1U;
    g_launch_sequence_pilot_opened = 0U;
    g_launch_sequence_completed = 0U;
    g_launch_sequence_start_ticks=q->now;
    g_launch_sequence_pilot_open_ticks = 0U;
    g_launch_sequence_last_pilot_status_ticks = 0U;
    g_launch_sequence_start_count++;
 q->started=1U;
}
static void start_launch_sequence(thread_comm_launch_owner_t owner)
{
    if(g_launch_sequence_active)return;
    /* INITIAL verification and mailbox acceptance already established this
     * exact owner. A SECOND storage failure cannot invent a new Abort. */
    LaunchStart request={owner.epoch,(uint32_t)tx_time_get()+(uint32_t)ms_to_ticks(THREAD_COMM_LAUNCH_EFFECT_DELAY_MS),0U};
    g_launch_owner=owner;
    if(!thread_comm_launch_begin_owned_deadline(&owner,start_launch_sequence_locked,&request,&request.now)||!request.started)return;
#ifdef TELEMETRY_ENABLED
    /* The accepted owner keeps the command's network stamp key; publish at
     * that instant on this router's current clock. */
    const uint64_t launch_timestamp_ms=telemetry_stamp_network_ms(owner.source_utc);
    if(launch_timestamp_ms!=0ULL)
        (void)telemetry_publish_flight_state_at(VALVE_FLIGHT_STATE_LAUNCH,launch_timestamp_ms);
    /* Source-zero is a local fixture boundary, never a renewed network UTC. */
#endif
    (void)publish_umbilical_status(CMD_SEQUENCE,1U);
}
static void service_launch_sequence_request(void)
{
    thread_comm_launch_owner_t owner={0};
    if(thread_comm_get_abort()!=0U||!thread_comm_take_accepted_launch(&owner))return;
    start_launch_sequence(owner);
}

static void apply_automatic_valve(uint8_t command);
static void service_launch_sequence_locked(void*context)
{
    uint8_t*events=context;
    if (g_launch_sequence_active == 0U)
    {
        return;
    }

    const ULONG now = tx_time_get();
    /* start_ticks is the immutable pilot deadline, not receipt time. */
    const ULONG elapsed = (uint32_t)now - ((uint32_t)g_launch_sequence_start_ticks-(uint32_t)ms_to_ticks(LAUNCH_SEQUENCE_PILOT_OPEN_DELAY_MS));
    g_launch_sequence_service_count++;
    g_launch_sequence_last_elapsed_ticks = elapsed;
    const ULONG pilot_open_duration_ticks =
        ms_to_ticks(LAUNCH_SEQUENCE_PILOT_OPEN_DURATION_MS);

    /* Only while the Actuator Board holds its sequence, as far as this board knows. */
    if ((g_launch_sequence_pilot_opened == 0U) && launch_link_pilot_due_locked((uint32_t)now))
    {
        g_launch_sequence_pilot_attempt_count++;
        apply_automatic_valve(CMD_PILOT_OPEN);*events|=1U;
        launch_link_pilot_opened_locked();
        g_launch_sequence_pilot_opened = 1U;
        g_launch_sequence_pilot_open_ticks = now;
        g_launch_sequence_last_pilot_status_ticks = now;
    }

    if ((g_launch_sequence_pilot_opened != 0U) &&
        ((ULONG)(now - g_launch_sequence_last_pilot_status_ticks) >=
         LAUNCH_SEQUENCE_PILOT_STATUS_PERIOD_TICKS))
    {
        *events|=1U;
        g_launch_sequence_last_pilot_status_ticks = now;
    }

    if ((g_launch_sequence_pilot_opened != 0U) &&
        ((ULONG)(now - g_launch_sequence_pilot_open_ticks) >=
         pilot_open_duration_ticks))
    {
        apply_automatic_valve(CMD_PILOT_CLOSE);*events|=1U;
        g_launch_sequence_active = 0U;
        g_launch_sequence_pilot_opened = 0U;
        g_launch_sequence_pilot_open_ticks = 0U;
        g_launch_sequence_completed = 1U;
        g_launch_sequence_finish_count++;
        *events|=2U;
    }
}
static void service_launch_sequence(void){
 uint8_t events=0U;
 (void)thread_comm_launch_effect_owned(&g_launch_owner,service_launch_sequence_locked,&events);
 if(!g_launch_sequence_active)thread_comm_launch_complete_owned(&g_launch_owner);
 if(events&1U)(void)publish_umbilical_status(CMD_PILOT_OPEN,g_pilot_valve_state);
 if(events&2U)(void)publish_umbilical_status(CMD_SEQUENCE,g_launch_sequence_active);
}

/* No SDK/status publication while the shared launch-state mutex is held. */
static void apply_automatic_valve(uint8_t command)
{
    switch (command) {
    case CMD_PILOT_OPEN:
        g_sim_pilot_solenoid_result = (int32_t)solenoidOn(&pilot_solenoid);
        if (g_sim_pilot_solenoid_result == 0) { g_pilot_valve_state = 1U; g_sim_pilot_valve_state = 1U; }
        break;
    case CMD_PILOT_CLOSE:
        solenoidOff(&pilot_solenoid); g_pilot_valve_state = 0U; g_sim_pilot_valve_state = 0U; break;
    case CMD_DUMP_CLOSE:
        dump_servo_close(); g_nitrous_servo_open_state = 0U; break;
    case CMD_DUMP_OPEN:
        dump_servo_open(); g_nitrous_servo_open_state = 1U; break;
    case CMD_NORMALLY_OPEN_CLOSE:
        no_servo_close(); g_no_servo_open_state = 0U; break;
    case CMD_NORMALLY_OPEN_OPEN:
        no_servo_open(); g_no_servo_open_state = 1U; break;
    default: break;
    }
}

static void apply_manual_valve_locked(void*context){
 const uint8_t command=*(const uint8_t*)context;
 /* Pilot open by hand is refused while a Launch runs (until Pilot's time is over); the state report says closed. */
 if(command==CMD_PILOT_OPEN&&launch_link_running_locked())return;
 apply_automatic_valve(command);
}

#ifdef VALVE_SWD_CONTROL
/* ---- Bench valve control over the debug probe (tools/valve_swd_ui.py) ----
 * The host writes `op` then bumps `request_seq` through SWD while the board
 * runs. Each main-loop tick the request becomes the same local command an
 * umbilical command would (thread_comm_send), so handle_command keeps every
 * rule: abort, overpressure refusal, store readiness, launch ownership.
 * Only physical SWD access can write it. Layout is fixed (version 1). */
#define SWD_CONTROL_MAGIC 0x31435356UL   /* "VSC1" */
enum { SWD_OP_NONE, SWD_OP_NO_OPEN, SWD_OP_NO_CLOSE, SWD_OP_DUMP_OPEN, SWD_OP_DUMP_CLOSE,
       SWD_OP_PILOT_OPEN, SWD_OP_PILOT_CLOSE, SWD_OP_COUNT };
#define SWD_RESULT_UNKNOWN_OP 0xE0UL
typedef struct {
    uint32_t magic;        /* SWD_CONTROL_MAGIC once the main thread runs */
    uint32_t version;      /* 1 */
    uint32_t request_seq;  /* host: bump after writing op */
    uint32_t op;           /* host: SWD_OP_* */
    uint32_t ack_seq;      /* board: request_seq it handled */
    uint32_t result;       /* board: thread_comm_send status (0 queued) or SWD_RESULT_UNKNOWN_OP */
    uint32_t outputs;      /* board: 1 NO open, 2 dump open, 4 pilot open, 8 aborted, 16 controls ready */
    uint32_t heartbeat;    /* board: tx_time_get() each tick */
} swd_control_t;
volatile swd_control_t g_swd_control __attribute__((used));

static void swd_control_service(void)
{
    static const thread_comm_msg_t k_ops[SWD_OP_COUNT] = {
        0U, CMD_NORMALLY_OPEN_OPEN, CMD_NORMALLY_OPEN_CLOSE, CMD_DUMP_OPEN, CMD_DUMP_CLOSE,
        CMD_PILOT_OPEN, CMD_PILOT_CLOSE };
    volatile swd_control_t *m = &g_swd_control;
    m->heartbeat = (uint32_t)tx_time_get();
    m->outputs = (g_no_servo_open_state ? 1UL : 0UL) | (g_nitrous_servo_open_state ? 2UL : 0UL) |
                 (g_pilot_valve_state ? 4UL : 0UL) | (g_aborted ? 8UL : 0UL) |
                 (persistent_store_controls_ready() ? 16UL : 0UL);
    const uint32_t seq = m->request_seq;
    if (seq == m->ack_seq) return;
    const uint32_t op = m->op;
    m->result = (op > SWD_OP_NONE && op < SWD_OP_COUNT)
        ? (uint32_t)thread_comm_send(k_ops[op], TX_NO_WAIT) : SWD_RESULT_UNKNOWN_OP;
    m->ack_seq = seq;
}

static void swd_control_init(void)
{
    g_swd_control.ack_seq = g_swd_control.request_seq;  /* nothing left over from before a reset */
    g_swd_control.version = 1U;
    g_swd_control.magic = SWD_CONTROL_MAGIC;
}
#else
static void swd_control_service(void) {}
static void swd_control_init(void) {}
#endif

/* ---- Board tank overpressure protection (control owner only) ---- */
#define OVERPRESSURE_REPORT_PERIOD_TICKS TX_TIMER_TICKS_PER_SECOND
#define OVERPRESSURE_RETRY_TICKS ((TX_TIMER_TICKS_PER_SECOND >= 20U) ? (TX_TIMER_TICKS_PER_SECOND / 20U) : 1U)
_Static_assert(TX_TIMER_TICKS_PER_SECOND <= 1000U && 1000U % TX_TIMER_TICKS_PER_SECOND == 0U, "wrapping ms clock");
static overpressure_t g_overpressure;
#ifdef TELEMETRY_ENABLED
static ULONG g_overpressure_report_ticks;
#endif
static uint8_t g_overpressure_pending; /* 1 report, 2 fault, 4 nitrogen close, 8 nitrous close, 16 AB abort, 32 untrusted */
/* Automatic-tagged ACTUATOR_COMMAND: the Actuator Board enters its Abort safe state. */
#define AB_OVERPRESSURE_ABORT 16U

static void overpressure_relief_locked(void*context){
    (void)context;apply_automatic_valve(CMD_DUMP_OPEN);apply_automatic_valve(CMD_NORMALLY_OPEN_OPEN);
}
static void overpressure_pilot_locked(void*context){apply_automatic_valve(*(const uint8_t*)context);}

/* Publication outside the state owner; retried until the SDK accepts it. */
static void overpressure_publish(void){
#ifdef TELEMETRY_ENABLED
    /* Supply closes go first and are not throttled behind reports. */
    static const uint8_t supply[3]={CMD_NITROGEN_CLOSE,CMD_NITROUS_CLOSE,AB_OVERPRESSURE_ABORT};
    for(uint8_t i=0U;i<3U;i++)
        if((g_overpressure_pending&(4U<<i))&&telemetry_send_actuator_command((uint8_t)(supply[i]|THREAD_COMM_AUTOMATIC_TAG))==SEDS_OK)
            g_overpressure_pending&=(uint8_t)~(4U<<i);
    const ULONG now=tx_time_get();
    /* Re-announce a live latch so GroundStation keeps refusing re-closes. */
    if(g_overpressure.stage!=OVERPRESSURE_IDLE&&(ULONG)(now-g_overpressure_report_ticks)>=OVERPRESSURE_REPORT_PERIOD_TICKS)
        g_overpressure_pending|=1U;
    if((g_overpressure_pending&35U)==0U||(ULONG)(now-g_overpressure_report_ticks)<OVERPRESSURE_RETRY_TICKS)return;
    g_overpressure_report_ticks=now;
    char text[OVERPRESSURE_REPORT_MAX];
    if(g_overpressure_pending&2U){
        static const char fault_codes[]="FFSI";
        (void)overpressure_format_report(text,sizeof text,fault_codes[g_overpressure.fault&3U],g_overpressure.fault_raw,g_overpressure.trips,0U);
        if(g_overpressure.fault==OVERPRESSURE_FAULT_NONE||log_telemetry_string_asynchronous(SEDS_DT_WARNING,text)==SEDS_OK)
            g_overpressure_pending&=(uint8_t)~2U;
    }
    if(g_overpressure_pending&1U){
        const float peak=g_overpressure.peak_psi;
        (void)overpressure_format_report(text,sizeof text,overpressure_report_code(&g_overpressure),
            peak>0.0f?(uint32_t)(peak+0.5f):0U,g_overpressure.trips,(g_overpressure_pending&28U)==0U);
        if(log_telemetry_string_asynchronous(SEDS_DT_WARNING,text)==SEDS_OK)g_overpressure_pending&=(uint8_t)~1U;
    }
    if(g_overpressure_pending&32U){
        const float psi=g_overpressure.untrusted_psi;
        (void)overpressure_format_report(text,sizeof text,'U',psi>0.0f?(uint32_t)(psi+0.5f):0U,g_overpressure.trips,0U);
        if(log_telemetry_string_asynchronous(SEDS_DT_WARNING,text)==SEDS_OK)g_overpressure_pending&=(uint8_t)~32U;
    }
#endif
}

/* Runs every control loop, including while Abort is latched. Valve effects go
 * through the shared state owner, which rechecks Launch exclusion atomically. */
static void service_overpressure(void){
    overpressure_sample_t sample;
    data_acq_latest_pressure(&sample);
    const ULONG ticks=tx_time_get();
    const uint32_t now_ms=(uint32_t)ticks*(1000U/TX_TIMER_TICKS_PER_SECOND);
    if(thread_comm_take_overpressure_ack()){
        const uint8_t ack=overpressure_acknowledge(&g_overpressure,now_ms);
        if(ack==OVERPRESSURE_ACK_CLEARED)thread_comm_overpressure_release();
        /* C when a latch was cleared, else the still-active latch. With nothing
         * latched there is nothing to report: "acknowledged: 0 psi" read as an
         * overpressure event to operators. */
        if(ack!=OVERPRESSURE_ACK_NOT_LATCHED)g_overpressure_pending|=1U;
    }
    /* Not the sequence: it may still wait for the Actuator Board. */
    const uint8_t burn=thread_comm_overpressure_excluded();
    const uint32_t act=overpressure_step(&g_overpressure,&sample,now_ms,burn);
    if(act&OVERPRESSURE_ACT_RELIEF){
        /* Dump and vent are the Abort safe state, so this also runs latched. */
        if(thread_comm_overpressure_effect(THREAD_COMM_OVERPRESSURE_OWN_RELIEF,overpressure_relief_locked,0)){
            (void)publish_umbilical_status(CMD_DUMP_OPEN,g_nitrous_servo_open_state);
            (void)publish_umbilical_status(CMD_NORMALLY_OPEN_OPEN,g_no_servo_open_state);
            g_overpressure_pending|=28U;
        } else overpressure_demote(&g_overpressure);
    }
    if((act&OVERPRESSURE_ACT_PILOT_OPEN)&&g_overpressure.stage==OVERPRESSURE_PILOT){
        static const uint8_t open=CMD_PILOT_OPEN;
        if(thread_comm_overpressure_effect(THREAD_COMM_OVERPRESSURE_REFUSE_ABORT,overpressure_pilot_locked,(void*)&open))
            (void)publish_umbilical_status(CMD_PILOT_OPEN,g_pilot_valve_state);
        else if(thread_comm_get_abort()==0U)overpressure_demote(&g_overpressure);
    }
    /* An Abort (ours or anyone's) already closed the main valve. */
    if(thread_comm_get_abort()!=0U&&overpressure_abort_observed(&g_overpressure))g_overpressure_pending|=1U;
    if((act&OVERPRESSURE_ACT_PILOT_CLOSE)&&g_launch_sequence_active==0U){
        static const uint8_t close=CMD_PILOT_CLOSE;
        if(thread_comm_overpressure_effect(THREAD_COMM_OVERPRESSURE_ANY_STATE,overpressure_pilot_locked,(void*)&close))
            (void)publish_umbilical_status(CMD_PILOT_OPEN,g_pilot_valve_state);
    }
    if(act&OVERPRESSURE_ACT_ABORT)
        (void)thread_comm_request_overpressure_abort((uint64_t)now_ms,(uint32_t)(g_overpressure.peak_psi+0.5f),
                                                     telemetry_event_clock_snapshot());
    if(act&OVERPRESSURE_ACT_REPORT)g_overpressure_pending|=1U;
    if(act&OVERPRESSURE_ACT_FAULT)g_overpressure_pending|=2U;
    /* Untrusted reading at relief: supplies closed and reported, nothing else
     * (no Dump/Vent, no Actuator Board abort, no PILOT, no Abort). */
    if(act&OVERPRESSURE_ACT_SUPPLY_CLOSE)g_overpressure_pending|=12U;
    if(act&OVERPRESSURE_ACT_UNTRUSTED)g_overpressure_pending|=32U;
    overpressure_publish();
}

/* Refused commands still confirm the actual valve state. */
static uint8_t overpressure_refused(thread_comm_msg_t cmd){
    if(!overpressure_refuses_command(&g_overpressure,(uint32_t)cmd))return 0U;
    const uint8_t command=(uint8_t)(cmd&0x7FU);
    if(command==CMD_PILOT_OPEN||command==CMD_PILOT_CLOSE)(void)publish_umbilical_status(CMD_PILOT_OPEN,g_pilot_valve_state);
    else if(command==CMD_DUMP_CLOSE)(void)publish_umbilical_status(CMD_DUMP_OPEN,g_nitrous_servo_open_state);
    else if(command==CMD_NORMALLY_OPEN_CLOSE)(void)publish_umbilical_status(CMD_NORMALLY_OPEN_OPEN,g_no_servo_open_state);
    g_overpressure_pending|=1U;
    return 1U;
}
/* Commands refused or given up, mostly after a link loss: the actual state, then why. */
#define REFUSED_NO_IGNITER 4U
static void service_link_refusals(void){
#ifdef TELEMETRY_ENABLED
    static ULONG attempt_ticks;
    static uint8_t pending;
    const ULONG now=tx_time_get();
    uint8_t fresh=thread_comm_take_link_refusals((uint32_t)now);
    if(g_launch_stopped){g_launch_stopped=0U;fresh|=REFUSED_NO_IGNITER;}
    if(fresh){
        (void)publish_umbilical_status(CMD_PILOT_OPEN,g_pilot_valve_state);
        pending|=fresh;attempt_ticks=now-OVERPRESSURE_RETRY_TICKS;
    }
    if(!pending||(ULONG)(now-attempt_ticks)<OVERPRESSURE_RETRY_TICKS)return;
    attempt_ticks=now;
    if((pending&THREAD_COMM_REFUSED_PILOT)&&log_telemetry_string_asynchronous(SEDS_DT_WARNING,
        "Valve Board refused Pilot open: sent before or during a connection loss. Press open again.")==SEDS_OK)pending&=(uint8_t)~THREAD_COMM_REFUSED_PILOT;
    if((pending&THREAD_COMM_REFUSED_LAUNCH)&&log_telemetry_string_asynchronous(SEDS_DT_WARNING,
        "Valve Board refused Launch: pressed before the connection came back. Treat the motor as live. Press ABORT, then Reset all boards.")==SEDS_OK)pending&=(uint8_t)~THREAD_COMM_REFUSED_LAUNCH;
    if((pending&REFUSED_NO_IGNITER)&&log_telemetry_string_asynchronous(SEDS_DT_WARNING,
        "Valve Board stopped Launch: not confirmed by the Actuator Board, Pilot stays closed. Treat the motor as live. Press ABORT, then Reset all boards.")==SEDS_OK)pending&=(uint8_t)~REFUSED_NO_IGNITER;
#endif
}
static void vent_operator_command(void);
static void handle_command(thread_comm_msg_t cmd,uint32_t command_epoch){
    if(cmd==CMD_ABORT){(void)thread_comm_request_manual_abort();return;}
    if (!persistent_store_controls_ready()) {
        /* Same hold as the control loop: after a reset following Launch the
         * tank of a burning motor is not drained here either. */
        if(!thread_comm_launch_continuity()&&!post_launch_reset_hold())main_thread_force_outputs_safe_off();
        return;
    }

    if (g_aborted)
    {
        return;
    }
    if (overpressure_refused(cmd)) return;
    if ((cmd & THREAD_COMM_AUTOMATIC_TAG) != 0U) {
        if (thread_comm_apply_automatic_owned(cmd,command_epoch,apply_automatic_valve) != 0U) {
            const uint8_t command = (uint8_t)(cmd & ~THREAD_COMM_AUTOMATIC_TAG);
            g_sim_valve_commands_executed++;
            g_sim_last_valve_command = command;
            g_sim_last_valve_command_ms = ((uint64_t)tx_time_get() * 1000ULL) / TX_TIMER_TICKS_PER_SECOND;
            if (command == CMD_PILOT_OPEN || command == CMD_PILOT_CLOSE)
                (void)publish_umbilical_status(CMD_PILOT_OPEN, g_pilot_valve_state);
            else if (command == CMD_DUMP_OPEN || command == CMD_DUMP_CLOSE)
                (void)publish_umbilical_status(CMD_DUMP_OPEN, g_nitrous_servo_open_state);
            else
                (void)publish_umbilical_status(CMD_NORMALLY_OPEN_OPEN, g_no_servo_open_state);
        }
        return;
    }
    g_sim_valve_commands_executed++;
    g_sim_last_valve_command = (uint32_t)cmd;
    g_sim_last_valve_command_ms = ((uint64_t)tx_time_get() * 1000ULL) /
                                  TX_TIMER_TICKS_PER_SECOND;
    const uint8_t valve=(uint8_t)cmd;
    if(cmd==CMD_PILOT_OPEN||cmd==CMD_PILOT_CLOSE||cmd==CMD_DUMP_OPEN||cmd==CMD_DUMP_CLOSE||cmd==CMD_NORMALLY_OPEN_OPEN||cmd==CMD_NORMALLY_OPEN_CLOSE){
      if(thread_comm_manual_effect_owned(0U,command_epoch,apply_manual_valve_locked,(void*)&valve)){
        vent_operator_command();
        if(cmd==CMD_PILOT_OPEN||cmd==CMD_PILOT_CLOSE)(void)publish_umbilical_status(CMD_PILOT_OPEN,g_pilot_valve_state);
        else if(cmd==CMD_DUMP_OPEN||cmd==CMD_DUMP_CLOSE)(void)publish_umbilical_status(CMD_DUMP_OPEN,g_nitrous_servo_open_state);
        else (void)publish_umbilical_status(CMD_NORMALLY_OPEN_OPEN,g_no_servo_open_state);
      }
      return;
    }
    switch(cmd){
    case CMD_SEQUENCE:service_launch_sequence_request();break;
    case CMD_ABORT:(void)thread_comm_request_manual_abort();break;
    default:break;
    }
}

static void abort_state(void){
    main_thread_force_outputs_safe_off();
    g_aborted = 1U;
    g_sim_valve_aborted = 1U;
    publish_abort_umbilical_statuses();
    g_abort_last_led_ticks = tx_time_get();
    HAL_GPIO_TogglePin(GREEN_LED_GPIO_Port, GREEN_LED_Pin);
    HAL_GPIO_TogglePin(BLUE_LED_GPIO_Port, BLUE_LED_Pin);
}

static void service_abort_state(void)
{
    const ULONG now = tx_time_get();

    if ((ULONG)(now - g_abort_last_status_ticks) >= ABORT_STATUS_PERIOD_TICKS)
    {
        publish_abort_umbilical_statuses();
    }

    if ((ULONG)(now - g_abort_last_led_ticks) >= ABORT_LED_PERIOD_TICKS)
    {
        HAL_GPIO_TogglePin(GREEN_LED_GPIO_Port, GREEN_LED_Pin);
        HAL_GPIO_TogglePin(BLUE_LED_GPIO_Port, BLUE_LED_Pin);
        g_abort_last_led_ticks = now;
    }
}


/* ---- Post-Launch auto-vent (control owner only) ---- */
static vent_countdown_t g_vent;
static uint32_t g_vent_marker_stored = UINT32_MAX;
/* Simulator/debug probe: state | triggers << 2 | remaining seconds << 8. */
volatile uint32_t g_sim_vent_state;

static uint64_t main_now_ms(void)
{
    return ((uint64_t)tx_time_get() * 1000ULL) / TX_TIMER_TICKS_PER_SECOND;
}

static uint8_t vent_launched(void)
{
    return board_launch_latch_is_set() && !board_abort_latch_is_set();
}

static void vent_marker_sync(uint64_t now)
{
    const uint32_t marker = vent_countdown_elapsed_s(&g_vent, now) |
        (g_vent.state == VENT_CD_VENTED ? 0x10000U : 0U);
    if (!g_vent.launched || marker == g_vent_marker_stored) return;
    board_vent_marker_store(marker & 0xFFFFU, (uint8_t)(marker >> 16));
    g_vent_marker_stored = marker;
}

static void vent_boot(void)
{
    uint32_t elapsed = 0U;
    uint8_t vented = 0U;
    (void)board_vent_marker_load(&elapsed, &vented);
    vent_countdown_boot(&g_vent, main_now_ms(), vent_launched(), elapsed, vented);
}

/* The Abort safe state: same outputs and order as abort_state. */
static void vent_locked(void *context)
{
    (void)context;
    main_thread_force_outputs_safe_off();
}

/* When this board first saw the station's Landed (post_launch_vent_rule.h);
 * 0 while the flight state is anything else. */
static uint64_t g_vent_landed_ms;

static uint64_t vent_landed_ms(uint64_t now)
{
    if (thread_comm_get_flight_state() != VALVE_FLIGHT_STATE_LANDED) g_vent_landed_ms = 0U;
    else if (g_vent_landed_ms == 0U) g_vent_landed_ms = now ? now : 1U;
    return g_vent_landed_ms;
}

static void service_vent_countdown(void)
{
    const uint64_t now = main_now_ms();
    if (vent_countdown_step(&g_vent, now, vent_launched(), thread_comm_get_groundstation_heartbeat_ms(),
                            safety_launch_continuity_broken_since_ms(), vent_landed_ms(now)) &&
        g_launch_sequence_active == 0U && thread_comm_post_launch_vent_effect(vent_locked, 0)) {
        vent_countdown_vented(&g_vent, now);
        vent_marker_sync(now);
        publish_abort_umbilical_statuses();
    }
    vent_marker_sync(now);
    g_sim_vent_state = g_vent.state | ((uint32_t)g_vent.triggers << 2) |
        (((vent_countdown_remaining_ms(&g_vent, now) + 999U) / 1000U) << 8);
#ifdef TELEMETRY_ENABLED
    if (vent_countdown_report_due(&g_vent, now)) {
        char text[VENT_REPORT_MAX];
        vent_countdown_report_attempt(&g_vent, now);
        (void)vent_countdown_format_report(&g_vent, now, text, sizeof text);
        if (log_telemetry_string_asynchronous(SEDS_DT_WARNING, text) == SEDS_OK)
            vent_countdown_report_sent(&g_vent, now);
    }
#endif
}

/* An applied operator valve command: the operator has control again. */
static void vent_operator_command(void)
{
    const uint64_t now = main_now_ms();
    vent_countdown_operator(&g_vent, now);
    vent_marker_sync(now);
}

/* Servo compare/GPIO readback is commanded state, not physical position. */
static uint8_t recovery_read_outputs(uint32_t *mask)
{
    if (g_outputs_initialized == 0U) return 0U;
    uint32_t counts = __HAL_TIM_GET_AUTORELOAD(NO_SERVO_TIMER) + 1U;
    uint32_t no_compare = __HAL_TIM_GET_COMPARE(NO_SERVO_TIMER, NO_SERVO_CHANNEL);
    uint32_t dump_compare = __HAL_TIM_GET_COMPARE(DUMP_SERVO_TIMER, DUMP_SERVO_CHANNEL);
    uint32_t no_open = ((uint32_t)servo_relative_degrees_to_us(NO_SERVO_OPEN_DEGREES, NO_SERVO_ZERO_DEGREES) * counts) / 20000U;
    uint32_t no_closed = ((uint32_t)servo_relative_degrees_to_us(NO_SERVO_CLOSE_DEGREES, NO_SERVO_ZERO_DEGREES) * counts) / 20000U;
    uint32_t dump_open = ((uint32_t)servo_relative_degrees_to_us(DUMP_SERVO_OPEN_DEGREES, DUMP_SERVO_ZERO_DEGREES) * counts) / 20000U;
    uint32_t dump_closed = ((uint32_t)servo_relative_degrees_to_us(DUMP_SERVO_CLOSE_DEGREES, DUMP_SERVO_ZERO_DEGREES) * counts) / 20000U;
    if (counts == 0U || (no_compare != no_open && no_compare != no_closed) ||
        (dump_compare != dump_open && dump_compare != dump_closed)) return 0U;
    uint32_t value = (Solenoid_GPIO_Port->ODR & Solenoid_Pin) != 0U ? 1U : 0U;
    if (no_compare == no_open) value |= 2U;
    if (dump_compare == dump_open) value |= 4U;
    *mask = value;
    return BOARD_RECOVERY_OUTPUTS_VALID | (value == 6U ? BOARD_RECOVERY_SAFE_OUTPUTS : 0U) |
        (g_aborted != 0U && g_launch_sequence_active == 0U ? BOARD_RECOVERY_OWNER_STOPPED : 0U);
}

/* Called by main status publication under the nonwaiting shared state owner.
 * Only read registers/RAM; the telemetry owner releases state before SDK work. */
static uint8_t current_status_read_locked(uint8_t id, uint8_t *state)
{
    uint32_t outputs = 0U;
    if (!state || (recovery_read_outputs(&outputs) & BOARD_RECOVERY_OUTPUTS_VALID) == 0U)
        return 0U;
    switch (id) {
    case CMD_PILOT_OPEN: *state = (outputs & 1U) != 0U; break;
    case CMD_NORMALLY_OPEN_OPEN: *state = (outputs & 2U) != 0U; break;
    case CMD_DUMP_OPEN: *state = (outputs & 4U) != 0U; break;
    case CMD_SEQUENCE: *state = g_launch_sequence_active != 0U; break;
    default: return 0U;
    }
    return 1U;
}
static uint8_t current_status_snapshot(uint8_t id, uint8_t *state)
{
    return thread_comm_status_snapshot_try(id, state, current_status_read_locked) == 0;
}
static uint8_t recovery_prepare_outputs(uint8_t desired)
{
    if (g_outputs_initialized == 0U) return 0U;
    /* Startup and Idle both drive the safe state first: a RESYNC from a live
     * Launch arrives with the pilot open and the servos commanded closed. */
    if (desired <= 1U) {
        no_servo_open();
        dump_servo_open();
        solenoidOff(&pilot_solenoid);
    }
    uint32_t mask;
    return (recovery_read_outputs(&mask) & BOARD_RECOVERY_SAFE_OUTPUTS) != 0U;
}
static void recovery_finish_owner(void)
{
    g_aborted = 0U;
    g_sim_valve_aborted = 0U;
    g_launch_sequence_active = 0U;
    g_launch_sequence_pilot_opened = 0U;
    g_launch_sequence_completed = 0U;
    g_launch_sequence_pilot_open_ticks = 0U;
    g_pilot_valve_state = 0U;
    g_sim_pilot_valve_state = 0U;
    g_no_servo_open_state = g_nitrous_servo_open_state = 1U;
}

/* Executed only by the main control owner for an explicit staged first leg. */
static uint8_t bootstrap_stop_owner(void) {
 if(!recovery_prepare_outputs(0U))return 0U;
 recovery_finish_owner();g_aborted=1U;return 1U;
}
void main_thread_entry(ULONG initial_input)
{
    (void)initial_input;

    (void)thread_comm_bind_manual_stop_apply(manual_stop_apply_locked);
    launch_link_init();
    (void)thread_comm_bind_launch_stop(launch_stop_locked);
    // Initialize pilot valve solenoid
    solenoidInit(&pilot_solenoid);
    
    // Initialize the PWM for servos
    HAL_TIM_PWM_Start(NO_SERVO_TIMER, NO_SERVO_CHANNEL);
    HAL_TIM_PWM_Start(DUMP_SERVO_TIMER, DUMP_SERVO_CHANNEL);
    g_outputs_initialized = 1U;

    // Set initial valve positions
    pilot_valve_off();
    if (post_launch_reset_hold()) {
        no_servo_close(); dump_servo_close();
        g_no_servo_open_state = g_nitrous_servo_open_state = 0U;
    } else {
        normally_open_valve_open();
        nitrous_valve_open();
    }
    
    thread_comm_msg_t msg;uint32_t command_epoch=0U;
    vent_boot();
    
    board_recovery_bind_owner(recovery_read_outputs, recovery_prepare_outputs, recovery_finish_owner);
    (void)board_bootstrap_storage_bind_owner(bootstrap_stop_owner);
    status_report_bind_snapshot(current_status_snapshot);
    publish_all_umbilical_statuses();
    swd_control_init();
    for (;;) {
        board_watchdog_progress(BOARD_WATCHDOG_CONTROL);
        swd_control_service();
        thread_comm_service_board_recovery();
        board_bootstrap_storage_service();
        if (!persistent_store_controls_ready()&&!thread_comm_launch_continuity()&&!post_launch_reset_hold()) main_thread_force_outputs_safe_off();
        service_overpressure();
        service_vent_countdown();
        service_link_refusals();
        service_launch_sequence_request();

        if (thread_comm_get_abort() != 0U)
        {
            if (g_launch_sequence_active != 0U)
            {
                g_launch_sequence_abort_seen_count++;
            }
            if (g_aborted == 0U)
            {
                abort_state();
            }
            else
            {
                service_abort_state();
            }
            retry_pending_status_reports();
            while (thread_comm_receive(&msg, TX_NO_WAIT) == TX_SUCCESS){}
            tx_thread_sleep(1);
            continue;
        }

        service_launch_sequence();
        service_launch_sequence_request();

        uint32_t commands_drained = 0U;
        while ((g_aborted != 1U) &&
               (thread_comm_get_abort() == 0U) &&
               (commands_drained < MAIN_THREAD_MAX_COMMANDS_PER_TICK) &&
               (thread_comm_receive_owned(&msg,&command_epoch) == TX_SUCCESS))
        {
            handle_command(msg,command_epoch);
            commands_drained++;
        }

        if (thread_comm_get_abort() != 0U)
        {
            continue;
        }

        service_launch_sequence();
        service_launch_sequence_request();
        publish_all_umbilical_statuses();
        retry_pending_status_reports();
        tx_thread_sleep(1);
    }
}    

UINT create_main_thread(TX_BYTE_POOL *byte_pool)
{
    (void)byte_pool;

    UINT status = tx_thread_create(&main_thread,
                                   "Main Thread",
                                   main_thread_entry,
                                   0,
                                   main_thread_stack,
                                   MAIN_THREAD_STACK_SIZE,
                                   6,
                                   6,
                                   TX_NO_TIME_SLICE,
                                   TX_AUTO_START);

    return status;
}
