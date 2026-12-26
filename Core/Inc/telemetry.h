#pragma once
/* Longest ABORT text this board sends, in bytes: the station's
 * MAX_ABORT_PAYLOAD_BYTES. A copy the station relays then always fits one
 * 192 B radio frame and is never chunked. Longer text is cut on a UTF-8
 * character boundary. */
#define TELEMETRY_ABORT_TEXT_MAX 96U

#include "board_commands.h"
#ifdef TELEMETRY_ENABLED
#include "sedsnet_config.h"
#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

typedef struct {
  SedsRouter *r;
  uint8_t created;
  uint64_t start_time;
} RouterState;

enum telemetry_init_error_code {
  TELEMETRY_INIT_OK = 0,
  TELEMETRY_INIT_CACHE_FAILED = -1007,
  TELEMETRY_INIT_SUBSCRIBE_RX_FAILED = -1001,
  TELEMETRY_INIT_ROUTER_NEW_FAILED = -1002,
  TELEMETRY_INIT_ADD_CAN_SIDE_FAILED = -1003,
  TELEMETRY_INIT_CONFIGURE_TIMESYNC_FAILED = -1004,
  TELEMETRY_INIT_ANNOUNCE_DISCOVERY_FAILED = -1005,
};

extern RouterState g_router;

SedsResult tx_send(const uint8_t *bytes, size_t len, void *user);

SedsResult on_radio_packet(const SedsPacketView *pkt, void *user);
SedsResult on_time_sync_packet(const SedsPacketView *pkt, void *user);

SedsResult init_telemetry_router(void);

SedsResult log_telemetry_synchronous(SedsDataType data_type, const void *data,
                                     size_t element_count, size_t element_size);

void telemetry_push_abort_status(void);
SedsResult log_telemetry_asynchronous(SedsDataType data_type, const void *data,
                                      size_t element_count, size_t element_size);

SedsResult log_telemetry_string_asynchronous(SedsDataType data_type, const char *str);

SedsResult dispatch_tx_queue(void);

void rx_asynchronous(const uint8_t *bytes, size_t len);

SedsResult process_rx_queue(void);

SedsResult dispatch_tx_queue_timeout(uint32_t timeout_ms);
SedsResult process_rx_queue_timeout(uint32_t timeout_ms);
SedsResult process_all_queues_timeout(uint32_t timeout_ms);

SedsResult print_telemetry_error(int32_t error_code);
SedsResult log_error_asynchronous(const char *fmt, ...);
SedsResult log_error_synchronous(const char *fmt, ...);
SedsResult log_error_asyncronous(const char *fmt, ...);
SedsResult log_error_syncronous(const char *fmt, ...);

SedsResult telemetry_poll_timesync(void);
SedsResult telemetry_announce_discovery(void);
SedsResult telemetry_poll_discovery(void);
/* Submission is local retained ownership, never a remote/applied receipt. */
typedef enum {
    TELEMETRY_STATUS_DEFERRED,
    TELEMETRY_STATUS_ACCEPTED_LOCAL,
    TELEMETRY_STATUS_REFUSED
} TelemetryStatusSubmit;
TelemetryStatusSubmit telemetry_submit_umbilical_status(uint8_t cmd_id, uint8_t on,
                                                       SedsResult *result);
typedef uint8_t (*TelemetryStatusSnapshot)(uint8_t id, uint8_t *state);
TelemetryStatusSubmit telemetry_submit_umbilical_snapshot(uint8_t cmd_id,
    TelemetryStatusSnapshot snapshot, SedsResult *result);
SedsResult telemetry_publish_umbilical_status(uint8_t cmd_id, uint8_t on);
SedsResult telemetry_send_actuator_command(uint8_t cmd_id);
SedsResult telemetry_send_actuator_command_at(uint8_t cmd_id, uint64_t timestamp_ms);
SedsResult telemetry_broadcast_abort(const char *reason);
SedsResult telemetry_publish_flight_state(uint8_t flight_state);
SedsResult telemetry_publish_flight_state_at(uint8_t flight_state, uint64_t timestamp_ms);
void telemetry_note_can_rx(void);
void telemetry_toggle_led_on_can_rx(void);
uint8_t telemetry_link_recently_active(void);
int32_t telemetry_get_init_error_code(void);

uint64_t telemetry_now_ms(void);
uint64_t telemetry_unix_ms(void);
/* A received network stamp key (network_stamp.h) on this router's current clock. */
uint64_t telemetry_stamp_network_ms(uint64_t key);
uint64_t telemetry_unix_s(void);
uint8_t telemetry_unix_is_valid(void);


void telemetry_set_unix_time_ms(uint64_t unix_ms);

/* Local automatic cause: immutable prior-observed UTC, zero stays unknown. */
SedsResult log_telemetry_string_asynchronous_at(SedsDataType type, const char *text, uint64_t original_utc);

void die(const char *fmt, ...);

#ifdef __cplusplus
}
#endif

#endif /* TELEMETRY_ENABLED */
