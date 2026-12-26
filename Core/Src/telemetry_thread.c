#include "board_watchdog.h"
// telemetry_thread.c
#include "VB-Threads.h"
#include "tx_api.h"
#include "telemetry.h"
#include "thread_comm.h"
#include "launch_network.h"
#include "pressure_sd.h"
#include "safety_diagnostics.h"
#include "ota_stream.h"
#include "can_bus.h"
#include "main.h"
#include "board_boot_info.h"
#include "flight_state_cache.h"
#include <stdint.h>
#include <stdio.h>

TX_THREAD telemetry_thread;
extern TX_THREAD main_thread;
extern TX_THREAD data_acq_thread;
extern TX_THREAD safety_thread;
#define TELEMETRY_THREAD_STACK_SIZE (13U * 1024U)
#define TELEMETRY_QUEUE_SERVICE_BUDGET_MS 1U
extern FDCAN_HandleTypeDef hfdcan2;
static ULONG telemetry_thread_stack[TELEMETRY_THREAD_STACK_SIZE / sizeof(ULONG)];

volatile uint32_t g_sim_main_stack_remaining = 0U;
volatile uint32_t g_sim_telemetry_stack_remaining = 0U;
volatile uint32_t g_sim_data_acq_stack_remaining = 0U;
volatile uint32_t g_sim_safety_stack_remaining = 0U;
volatile uint32_t g_sim_pressure_sd_stack_remaining = 0U;

static uint32_t stack_remaining(const TX_THREAD *thread)
{
    if (thread == TX_NULL || thread->tx_thread_stack_start == TX_NULL ||
        thread->tx_thread_stack_end == TX_NULL ||
        thread->tx_thread_stack_highest_ptr == TX_NULL)
    {
        return 0U;
    }
    const uintptr_t start = (uintptr_t)thread->tx_thread_stack_start;
    const uintptr_t end = (uintptr_t)thread->tx_thread_stack_end;
    const uintptr_t high_water = (uintptr_t)thread->tx_thread_stack_highest_ptr;
    if (high_water < start || high_water > end)
    {
        return 0U;
    }
    return (uint32_t)(high_water - start);
}

/* The automatic ABORT text below is at most its longest exact reason. */
_Static_assert(sizeof("SEDS_AUTO_ABORT_V1:") + sizeof("initial heartbeat missing") - 2U <= TELEMETRY_ABORT_TEXT_MAX,
               "every automatic ABORT text fits the station's ABORT cap");

/* Network-thread reporting keeps allocation and transport out of safety checks.
 * Retry only the current owner cause once per second; received Abort never echoes.
 * A lease spans SDK retain with no state lock and is drained before recovery. */
static void telemetry_report_safety_abort(void)
{
    static uint8_t attempted;
    static uint32_t attempted_epoch;
    static ULONG last_attempt;

    const ULONG now = tx_time_get();
    thread_comm_safety_report_t report_owner;
    if (!thread_comm_safety_report_claim(&report_owner)) return;
    if (attempted && attempted_epoch == report_owner.epoch &&
        (ULONG)(now - last_attempt) < TX_TIMER_TICKS_PER_SECOND) {
        thread_comm_safety_report_finish(report_owner.lease, 0U);return;
    }
    attempted = 1U;attempted_epoch = report_owner.epoch;last_attempt = now;
    const char *reason;
    switch (report_owner.reason) {
    case SAFETY_ABORT_HEARTBEAT: reason = "heartbeat timeout"; break;
    case SAFETY_ABORT_INITIAL_HEARTBEAT: reason = "initial heartbeat missing"; break;
    case SAFETY_ABORT_CONTINUITY: reason = "continuity lost"; break;
    case SAFETY_ABORT_LAUNCH_CONTINUITY: reason = "launch continuity timeout"; break;
    case SAFETY_ABORT_ADC_START: reason = "ADC start failed"; break;
    case SAFETY_ABORT_OVERPRESSURE: reason = "tank overpressure"; break;
    default: reason = "local"; break;
    }
    static const char prefix[] = "SEDS_AUTO_ABORT_V1:";
    char report[sizeof(prefix) + sizeof("initial heartbeat missing") - 1U];
    _Static_assert(sizeof(prefix) + sizeof("heartbeat timeout") - 1U <= sizeof(report), "automatic report buffer must hold every exact reason");
    _Static_assert(sizeof(prefix) + sizeof("initial heartbeat missing") - 1U <= sizeof(report), "automatic report buffer must hold every exact reason");
    _Static_assert(sizeof(prefix) + sizeof("continuity lost") - 1U <= sizeof(report), "automatic report buffer must hold every exact reason");
    _Static_assert(sizeof(prefix) + sizeof("launch continuity timeout") - 1U <= sizeof(report), "automatic report buffer must hold every exact reason");
    _Static_assert(sizeof(prefix) + sizeof("ADC start failed") - 1U <= sizeof(report), "automatic report buffer must hold every exact reason");
    _Static_assert(sizeof(prefix) + sizeof("tank overpressure") - 1U <= sizeof(report), "automatic report buffer must hold every exact reason");
    _Static_assert(sizeof(prefix) + sizeof("local") - 1U <= sizeof(report), "automatic report buffer must hold every exact reason");
    unsigned used = 0U;
    for (; used < sizeof(prefix) - 1U; ++used) report[used] = prefix[used];
    do { report[used++] = *reason; } while (*reason++ != '\0');
    const uint8_t retained = log_telemetry_string_asynchronous_at(SEDS_DT_ABORT, report,
                                              report_owner.original_utc) == SEDS_OK;
    thread_comm_safety_report_finish(report_owner.lease, retained);
}

/* The bootloader's thermal report (board_boot_info.c, read in main()): when
 * it shows a restart after a thermal power-down or a hot chip, ONE WARNING
 * text for the ground station.
 * The text is offered at most once a second until the SDK takes it (the link
 * may not be up yet), then never again. Information only: nothing else reads
 * the report. */
static void telemetry_report_boot_info(void)
{
    static uint8_t done, attempted;
    static ULONG last_attempt;
    if (done) return;
    const board_boot_info_t *info = board_boot_info();
    if (!board_boot_info_warning_due(info)) { done = 1U; return; }
    const ULONG now = tx_time_get();
    if (attempted && (ULONG)(now - last_attempt) < TX_TIMER_TICKS_PER_SECOND) return;
    attempted = 1U; last_attempt = now;
    char text[BOARD_BOOT_INFO_TEXT_MAX];
    (void)board_boot_info_format_warning(info, "Valve Board", text, sizeof text);
    if (log_telemetry_string_asynchronous(SEDS_DT_WARNING, text) == SEDS_OK) done = 1U;
}

/* Pad compaction of the persistent store (pad_compact.c): weak so that host
 * fixtures built without the store still link; the firmware links it
 * (tests/test_pad_compact.py checks the build lists it). */
extern void pad_compact_on_state(uint8_t network_state) __attribute__((weak));
bool pad_compact_on_telemetry_thread(void)
{
    return __get_IPSR() == 0U && tx_thread_identify() == &telemetry_thread;
}
void pad_compact_report_failure(uint32_t status)
{
    /* Reported only: no launch, valve or abort path waits on it. A fixed
     * text: log_error_asynchronous would link vsnprintf (about 2 KB). */
    char text[] = "Store pad compaction failed (status 0)";
    text[sizeof text - 3U] = (char)('0' + (status < 9U ? status : 9U));
    (void)log_telemetry_string_asynchronous(SEDS_DT_TELEMETRY_ERROR, text);
}
/* Entering Fill or Armed: make room so no store write compacts in flight. */
static void telemetry_pad_compact_poll(void)
{
    if (pad_compact_on_state != NULL) pad_compact_on_state(flight_state_cache_value());
}

void telemetry_thread_entry(ULONG initial_input)
{
    (void)ota_stream_register_owner();
    (void)initial_input;

    g_sim_main_stack_remaining = stack_remaining(&main_thread);
    g_sim_telemetry_stack_remaining = stack_remaining(&telemetry_thread);
    g_sim_data_acq_stack_remaining = stack_remaining(&data_acq_thread);
    g_sim_safety_stack_remaining = stack_remaining(&safety_thread);
    g_sim_pressure_sd_stack_remaining = pressure_sd_stack_remaining();

    (void)can_bus_init(&hfdcan2);
    // Ensure router exists early (so we can send requests immediately)
    (void)init_telemetry_router();

    for (;;) {
        board_watchdog_progress(BOARD_WATCHDOG_NETWORK);
        can_bus_process_rx();
        (void)telemetry_poll_discovery();
        (void)telemetry_poll_timesync();
        ota_stream_poll();
        (void)process_all_queues_timeout(TELEMETRY_QUEUE_SERVICE_BUDGET_MS);
        launch_network_service();
        telemetry_report_safety_abort();
        telemetry_push_abort_status();
        telemetry_report_boot_info();
        telemetry_pad_compact_poll();

        g_sim_main_stack_remaining = stack_remaining(&main_thread);
        g_sim_telemetry_stack_remaining = stack_remaining(&telemetry_thread);
        g_sim_data_acq_stack_remaining = stack_remaining(&data_acq_thread);
        g_sim_safety_stack_remaining = stack_remaining(&safety_thread);
    g_sim_pressure_sd_stack_remaining = pressure_sd_stack_remaining();

        tx_thread_sleep(1);
    }
}

UINT create_telemetry_thread(TX_BYTE_POOL *byte_pool)
{
    (void)byte_pool;

    UINT status = tx_thread_create(&telemetry_thread,
                                   "Telemetry Thread",
                                   telemetry_thread_entry,
                                   0,
                                   telemetry_thread_stack,
                                   TELEMETRY_THREAD_STACK_SIZE,
                                   5,
                                   5,
                                   TX_NO_TIME_SLICE,
                                   TX_AUTO_START);

    return status;
}
