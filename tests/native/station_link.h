#pragma once
#include <stddef.h>
#include <stdint.h>
typedef enum { LINK_HEARTBEAT, LINK_COMMAND, LINK_ABORT, LINK_EXCHANGE } LinkType;
typedef struct {
    LinkType type; const char *sender; size_t sender_len; const uint8_t *payload; size_t payload_len;
    uint64_t timestamp; uint16_t time_epoch;
} LinkPacket;
enum { LINK_VALVE = 1, LINK_ACTUATOR = 2 }; /* The links of the two boards, also as masks. */
/* Supplied by the test. Deliveries return 0 to acknowledge. */
int link_deliver(const LinkPacket *packet);
uint64_t link_delay(int board_link);
/* The Actuator Board: actuator_side.c, or that board's own code. */
int actuator_deliver(const LinkPacket *packet);
void actuator_run(uint64_t now_ms);
uint64_t actuator_igniter_at(void); /* 0: never on. */
int link_actuator_stamp_age(uint16_t epoch, uint64_t unix_ms, uint8_t *kind, int64_t *age_ms);

void link_open(const char *schema, uint64_t unix_ms);
void link_close(void);
void link_board_boot(void);
void link_cut(int boards);
void link_hold_time(int boards); /* No time sync replies reach these boards. */
void link_poll(uint64_t ms);
void link_station_time(uint64_t unix_ms);
void link_station_stamp(uint64_t *unix_ms, uint16_t *epoch);
void link_station_send(LinkType type, const uint8_t *payload, size_t len);
int link_board_stamp_age(uint16_t epoch, uint64_t unix_ms, uint8_t *kind, int64_t *age_ms);
/* Whether the board follows a time source; see launch_clock_valid. */
int link_board_status(uint8_t *state, uint8_t *reference, uint8_t *holding, uint8_t *reason, uint32_t *sample_ms, uint32_t *step_ms);
int link_board_time(uint64_t *unix_ms, uint16_t *epoch);
/* The launch exchange of LINK_VALVE or LINK_ACTUATOR, with that router's time. */
int link_exchange_pending(int board, uint64_t *ids, int size);
void link_exchange_complete(int board, uint64_t id);
int link_exchange_send(int board, const uint8_t *payload, size_t len);
