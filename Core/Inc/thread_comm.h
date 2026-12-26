#pragma once

#include "tx_api.h"
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/**
 * @brief Number of message slots allocated for the inter-thread queue.
 */
#define THREAD_COMM_QUEUE_DEPTH 16U

/**
 * @brief Queue message type used by the inter-thread communication layer.
 *
 * The current queue is configured for one ULONG per message. If a richer
 * payload is needed later, this type and the queue configuration can be
 * expanded together.
 */
typedef ULONG thread_comm_msg_t;

/* Application-local receipt, never a SEDSnet wire packet ID. */
#define THREAD_COMM_LAUNCH_SENDER_MAX 32U
typedef struct { uint64_t source_utc; uint32_t epoch, serial; } thread_comm_launch_owner_t;
uint8_t thread_comm_launch_continuity(void);
UINT thread_comm_request_accepted_launch_manual_abort(uint64_t source_utc);
uint8_t thread_comm_launch_original_accepted(uint64_t source,const char*sender,uint32_t sender_len);
uint8_t thread_comm_launch_claim(uint64_t source,uint32_t epoch,thread_comm_launch_owner_t*out);
uint8_t thread_comm_launch_begin_owned(const thread_comm_launch_owner_t*owner,void(*apply)(void*),void*context);
/* Original network UTC is mapped once, before acceptance, to a bounded
 * monotonic effect deadline. No UTC lookup or retiming after acceptance. */
#define THREAD_COMM_LAUNCH_EFFECT_DELAY_MS 10000U
#define THREAD_COMM_LAUNCH_MAX_AGE_MS 5000U
uint8_t thread_comm_launch_begin_owned_deadline(const thread_comm_launch_owner_t*owner,void(*apply)(void*),void*context,uint32_t*deadline);

uint8_t thread_comm_launch_effect_owned(const thread_comm_launch_owner_t*owner,void(*apply)(void*),void*context);
void thread_comm_launch_complete_owned(const thread_comm_launch_owner_t*owner);
UINT thread_comm_request_network_launch_original(uint64_t source,const char*sender,uint32_t sender_len);
UINT thread_comm_request_network_launch_original_at(uint64_t source,const char*sender,uint32_t sender_len,uint64_t observed_utc,uint32_t observed_tick,uint32_t(*monotonic_now)(void));
/* ---- For launch_link.c. visit runs under the state owner; 0: busy, not run.
 * The *_locked functions may only be called from there. ---- */
uint8_t thread_comm_launch_visit(void (*visit)(void *), void *context);
/* accepted: a new Launch and its Pilot time. ended: every end of a launch on this
 * board, with the cause (LX_* of launch_exchange.h). */
void thread_comm_bind_launch_link(void (*accepted)(uint64_t source, uint32_t pilot_at), void (*ended)(uint8_t cause));
/* Pilot closed at once if the sequence opened it, and the sequence stopped. */
UINT thread_comm_bind_launch_stop(void (*stop)(void));
/* The Actuator Board accepted: the control thread may take the sequence. */
void thread_comm_launch_ready_locked(uint64_t source);
/* The Actuator Board holds its sequence: sets the launch latch (automatic aborts off).
 * 0: this launch is gone or the latch cannot be stored; it must be cancelled. */
uint8_t thread_comm_launch_confirmed_locked(uint64_t source);
/* Takes both back; may be called again. */
void thread_comm_launch_drop_locked(uint64_t source);
uint8_t thread_comm_take_accepted_launch(thread_comm_launch_owner_t*out);
/* Network FLIGHT_STATE (contract set (a)): Startup, Idle, Fill, Armed, Launch,
 * Landed, Aborted and InFlight. RETIRED members are never on the wire: a
 * receiver maps them on receipt (flight_state_cache.h). The names stay
 * only so older firmware on a mixed bench reads clearly. */
typedef enum {
    VALVE_FLIGHT_STATE_STARTUP = 0,
    VALVE_FLIGHT_STATE_IDLE = 1,
    VALVE_FLIGHT_STATE_FILL = 2,
    VALVE_FLIGHT_STATE_RETIRED_FILL_TEST = 3,
    VALVE_FLIGHT_STATE_RETIRED_NITROGEN_FILL = 4,
    VALVE_FLIGHT_STATE_RETIRED_NITROUS_FILL = 5,
    VALVE_FLIGHT_STATE_ARMED = 6,
    VALVE_FLIGHT_STATE_LAUNCH = 7,
    VALVE_FLIGHT_STATE_RETIRED_ASCENT = 8,
    VALVE_FLIGHT_STATE_RETIRED_COAST = 9,
    VALVE_FLIGHT_STATE_RETIRED_APOGEE = 10,
    VALVE_FLIGHT_STATE_RETIRED_PARACHUTE_DEPLOY = 11,
    VALVE_FLIGHT_STATE_RETIRED_DESCENT = 12,
    VALVE_FLIGHT_STATE_LANDED = 13,
    VALVE_FLIGHT_STATE_RETIRED_RECOVERY = 14,
    VALVE_FLIGHT_STATE_ABORTED = 15,
    VALVE_FLIGHT_STATE_IN_FLIGHT = 16,
} valve_flight_state_t;

/* Launch, InFlight and Landed: the vehicle has launched (Aborted excluded).
 * The retired post-launch values 8..12 and 14 count too, so a state set
 * before mapping can never read as pre-launch. */
static inline uint8_t flight_state_launched(uint8_t state)
{
    return (uint8_t)((state >= VALVE_FLIGHT_STATE_LAUNCH && state <= VALVE_FLIGHT_STATE_RETIRED_RECOVERY) ||
                     state == VALVE_FLIGHT_STATE_IN_FLIGHT);
}

/* Progress order: Launch (7) < InFlight (16) < Landed (13). InFlight ranks
 * with the retired in-flight values it replaces (8..12). */
static inline uint8_t flight_state_rank(uint8_t state)
{
    return state == VALVE_FLIGHT_STATE_IN_FLIGHT ? VALVE_FLIGHT_STATE_RETIRED_DESCENT : state;
}

/**
 * @brief Create the shared queue and state protection mutex.
 *
 * This should be called once during system startup before any thread uses the
 * communication helpers.
 *
 * @param byte_pool ThreadX byte pool used to allocate queue storage.
 * @retval TX_SUCCESS Initialization completed successfully.
 * @retval ThreadX error code Queue or mutex creation/allocation failed.
 */
UINT thread_comm_init(TX_BYTE_POOL *byte_pool);

/**
 * @brief Push one message into the shared queue.
 *
 * Safe to call from a producer thread while another thread drains the queue.
 *
 * @param msg Message value to enqueue.
 * @param wait_option ThreadX wait option passed to tx_queue_send().
 * @retval TX_SUCCESS Message was queued.
 * @retval ThreadX error code Queue was not ready, full, or send failed.
 */
UINT thread_comm_send(thread_comm_msg_t msg, ULONG wait_option);
/* Application-internal outcomes, never SDK wire IDs or fake completion. */
#define THREAD_COMM_STALE_TIMESTAMP ((UINT)0xF001U)
#define THREAD_COMM_COMMIT_UNCERTAIN ((UINT)0xF002U)
UINT thread_comm_publish_command_cutoff(uint64_t cutoff_ms);
UINT thread_comm_admit_network(thread_comm_msg_t msg, uint64_t timestamp_ms);
UINT thread_comm_apply_network_flight_state(uint8_t state,uint64_t timestamp_ms);
UINT thread_comm_admit_network_automatic(thread_comm_msg_t msg, uint64_t timestamp_ms);
UINT thread_comm_request_network_launch_sequence(uint64_t timestamp_ms);
UINT thread_comm_send_urgent(thread_comm_msg_t msg);

/**
 * @brief Pop one message from the shared queue.
 *
 * Intended for the consumer thread that drains work produced by another
 * thread.
 *
 * @param msg Output pointer that receives the dequeued message.
 * @param wait_option ThreadX wait option passed to tx_queue_receive().
 * @retval TX_SUCCESS Message was received.
 * @retval ThreadX error code Queue was not ready, empty, or receive failed.
 */
UINT thread_comm_receive(thread_comm_msg_t *msg, ULONG wait_option);

/**
 * @brief Update the shared abort flag.
 *
 * The flag is protected by a mutex so one thread can request an abort while
 * other threads read a consistent value.
 *
 * @param abort_requested Non-zero sets the flag, zero clears it.
 * @retval TX_SUCCESS Flag updated successfully.
 * @retval ThreadX error code Mutex access failed.
 */
UINT thread_comm_set_abort(uint8_t abort_requested);
/* One newly delivered operator Stop; advances recovery epoch even if latched. */
UINT thread_comm_request_manual_abort(void);
/* THREAD_COMM_STALE_TIMESTAMP: the press was stamped before a completed
 * recovery and was retired (nothing latched or applied); tell nobody. */
UINT thread_comm_request_manual_abort_original_utc(uint64_t source);
/* Task-context bounded GPIO/RAM only callbacks. No SDK/storage/delay/reentry. */
UINT thread_comm_bind_manual_stop_apply(void (*apply)(void));
uint8_t thread_comm_manual_effect(uint64_t original_source,void (*apply)(void*),void*context);


/**
 * @brief Read the shared abort flag.
 *
 * @return `1` if abort has been requested, otherwise `0`.
 */
uint8_t thread_comm_get_abort(void);

/**
 * @brief Store the shared integer value.
 *
 * @param value New value to publish for other threads.
 * @retval TX_SUCCESS Value updated successfully.
 * @retval ThreadX error code Mutex access failed.
 */
UINT thread_comm_set_shared_value(int32_t value);

/**
 * @brief Read the latest shared integer value.
 *
 * @return Most recently stored shared value, or `0` if the module is not yet
 * initialized.
 */
int32_t thread_comm_get_shared_value(void);

UINT thread_comm_set_flight_state(uint8_t flight_state);
/* Managed state is not manual Abort provenance; admission is atomic with launch. */
UINT thread_comm_apply_managed_flight_state(uint8_t flight_state);
uint8_t thread_comm_get_flight_state(void);
uint8_t thread_comm_abort_allowed(void);
uint8_t thread_comm_request_automatic_abort(void);
/* Owner-tagged finite local report. A lease is immutable through SDK return.
 * No state mutex or IRQ mask is held by the caller during SDK enqueue. */
typedef struct {
    uint64_t original_utc;
    uint32_t reason;
    uint32_t epoch;
    uint32_t lease;
} thread_comm_safety_report_t;
uint8_t thread_comm_request_local_abort(uint32_t reason, uint64_t at_ms,
    uint64_t heartbeat_ms, uint32_t observed_state, uint32_t detail,
    uint64_t original_utc, uint8_t heartbeat_only);
uint8_t thread_comm_safety_report_claim(thread_comm_safety_report_t *out);
void thread_comm_safety_report_finish(uint32_t lease, uint8_t retained);
void thread_comm_service_safety_publication(void);

/* Board tank overpressure protection (main control thread only). The effect
 * callback runs under the state owner: bounded GPIO/timer/RAM work only. */
#define THREAD_COMM_OVERPRESSURE_OWN_RELIEF 1U   /* refuse Launch admission until acknowledged */
#define THREAD_COMM_OVERPRESSURE_REFUSE_ABORT 2U /* main valve open: no effect while Abort is latched, no link-loss Abort until it ends */
#define THREAD_COMM_OVERPRESSURE_ANY_STATE 4U    /* ignore the Launch exclusion */
uint8_t thread_comm_overpressure_excluded(void);
uint8_t thread_comm_overpressure_effect(uint8_t flags, void (*apply)(void *), void *context);
/* Post-Launch auto-vent effect under the shared state owner; refused unless an
 * accepted, unaborted Launch has finished (or predates this boot). */
uint8_t thread_comm_post_launch_vent_effect(void (*apply)(void *), void *context);
void thread_comm_overpressure_release(void);
uint8_t thread_comm_request_overpressure_abort(uint64_t at_ms, uint32_t detail, uint64_t original_utc);
void thread_comm_note_overpressure_ack(void);
uint8_t thread_comm_take_overpressure_ack(void);
/* VALVE_COMMAND 17: a request for the Data Acquisition thread to capture the
 * U6 current zero (valve_sensors.h). A flag only; it moves nothing. */
void thread_comm_note_current_zero_request(void);
uint8_t thread_comm_take_current_zero_request(void);

/* request: active phases only. allowed: the link-loss rule applies now
 * (docs/safety-abort-reporting.md). */
uint8_t thread_comm_request_heartbeat_abort(void);
uint8_t thread_comm_heartbeat_abort_allowed(void);
/* A manual Pilot open sent before or during a loss of the station link is
 * refused (docs/safety-abort-reporting.md). Same times as the Actuator Board. */
#define THREAD_COMM_LINK_LOST_MS 1500ULL
/* Planned link outage hold (link_outage_hold.h): requested through network
 * admission; service and report from the network owner (1 while held;
 * report code | 0x80, 0 none). */
uint8_t thread_comm_outage_hold(uint64_t now_ms);
uint8_t thread_comm_outage_hold_report(void);
void thread_comm_outage_hold_report_sent(uint8_t report);
#define THREAD_COMM_LINK_SETTLE_MS 1000ULL
void thread_comm_link_lost(uint64_t heartbeat_ms);
void thread_comm_note_link_heartbeat(uint64_t now_ms, uint64_t stamp);
/* A Launch whose age this board cannot tell yet (no network time, or a newer time epoch
 * than its clock). Returns the admission result: try again. If no copy is admitted within
 * THREAD_COMM_LAUNCH_MAX_AGE_MS, the Launch is refused for good and reported. */
UINT thread_comm_launch_without_age(uint64_t stamp, uint32_t tick);
/* Refused presses since the last call; the control owner reports each once. */
#define THREAD_COMM_REFUSED_PILOT 1U
#define THREAD_COMM_REFUSED_LAUNCH 2U
uint8_t thread_comm_take_link_refusals(uint32_t tick);
/* Exact typed automatic ordinary-valve commands only; no launch/abort/pyro. */
#define THREAD_COMM_AUTOMATIC_TAG 0x80U
UINT thread_comm_admit_automatic(thread_comm_msg_t msg);
/* Callback must contain only bounded GPIO/timer/RAM operations, no SDK/IO wait.
 * Launch and auto-application serialize through this same state mutex. */
uint8_t thread_comm_apply_automatic(thread_comm_msg_t msg, void (*apply)(uint8_t));
UINT thread_comm_set_launch_command_timestamp_ms(uint64_t timestamp_ms);
uint64_t thread_comm_get_launch_command_timestamp_ms(void);
UINT thread_comm_request_launch_sequence(uint64_t timestamp_ms);
uint8_t thread_comm_take_launch_sequence_request(uint64_t *timestamp_ms);

UINT thread_comm_note_groundstation_heartbeat(uint64_t timestamp_ms);
uint64_t thread_comm_get_groundstation_heartbeat_ms(void);

#ifdef __cplusplus
}
#endif

#ifdef __cplusplus
extern "C" {
#endif
/* Captures cancellation epoch with actual nonwaiting dequeue, no wire change. */
UINT thread_comm_receive_owned(thread_comm_msg_t*message,uint32_t*epoch);
uint8_t thread_comm_manual_effect_owned(uint64_t original_source,uint32_t epoch,void(*apply)(void*),void*context);
uint32_t thread_comm_manual_epoch(void);
uint8_t thread_comm_take_launch_sequence_request_owned(uint64_t*timestamp_ms,uint32_t*epoch);

uint8_t thread_comm_apply_automatic_owned(thread_comm_msg_t msg,uint32_t epoch,void(*apply)(uint8_t));
/* Bounded current output observation under the shared state owner. Callback
 * must only read registers/RAM; never SDK, storage, waits, or owner reentry. */
typedef uint8_t (*thread_comm_status_read_t)(uint8_t id, uint8_t *state);
int32_t thread_comm_status_snapshot_try(uint8_t id, uint8_t *state,
                                      thread_comm_status_read_t read);
#ifdef __cplusplus
}
#endif

#ifdef __cplusplus
extern "C" {
#endif
/* OTA reset effect only: -1 busy,0 retired/unsafe,1 current (or executed).
 * No storage/SDK/work is allowed in apply. NULL performs same owned check. */
int thread_comm_ota_reset_original(uint32_t epoch,void(*apply)(void*),void*context);
#ifdef __cplusplus
}
#endif
