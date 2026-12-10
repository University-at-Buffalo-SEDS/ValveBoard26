/* A station, a gateway, this board and the Actuator Board as real SEDSnet routers. The
 * links between gateway and boards can be cut; frames take link_delay() ms. Includes no board header. */
#include "sedsnet.h"
#include "sedsnet_config.h"
#include "station_link.h"
#include <assert.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <time.h>

typedef struct Frame { struct Frame *next; uint64_t at; size_t len; uint8_t bytes[]; } Frame;
typedef struct { SedsRouter **to; int32_t *side; int board_link; Frame *first; } Link;
static uint64_t now_ms;
static int cut, no_time;
static SedsRouter *gs, *gb, *vb, *ab;
static int32_t gs_side, gb_up, gb_down, gb_actuator, vb_side, ab_side;
enum { LINKS = 6 };
static Link links[LINKS] = {{&gb, &gb_up, 0, 0}, {&gs, &gs_side, 0, 0}, {&vb, &vb_side, LINK_VALVE, 0}, {&gb, &gb_down, LINK_VALVE, 0},
    {&ab, &ab_side, LINK_ACTUATOR, 0}, {&gb, &gb_actuator, LINK_ACTUATOR, 0}};

/* The station retries a reliable packet for 4.8 s (its startup_config.rs), the boards with
 * SEDSnet's defaults. The setting is global, so it changes with the router that runs. */
static void tune(const SedsRouter *r)
{
    static SedsRuntimeTuningConfig board;
    if (!board.reliable_max_pending) assert(seds_get_runtime_tuning_config(&board) == SEDS_OK);
    SedsRuntimeTuningConfig t = board;
    if (r == gs) { t.reliable_retransmit_ms = 400; t.reliable_max_retries = 11; }
    assert(seds_set_runtime_tuning_config(&t) == SEDS_OK);
}
static uint64_t clock_ms(void *user) { (void)user; return now_ms; }
static int time_sync(const uint8_t *bytes, size_t len)
{
    SedsPacketView v; SedsOwnedHeader *h = seds_pkt_unpack_header_owned(bytes, len);
    const int is = h && seds_owned_header_view(h, &v) == SEDS_OK &&
        (v.ty == SEDS_DT_TIME_SYNC_RESPONSE || v.ty == SEDS_DT_TIME_SYNC_ANNOUNCE);
    if (h) seds_owned_header_free(h);
    return is;
}
static SedsResult send_frame(const uint8_t *bytes, size_t len, void *user)
{
    Link *link = user;
    if ((link->board_link & no_time) && link->to != &gb && time_sync(bytes, len)) return SEDS_OK;
    if (link->board_link & cut) return SEDS_OK; /* The other nodes on the bus still acknowledge the frame. */
    Frame *f = malloc(sizeof *f + len), **p = &link->first;
    assert(f);
    f->at = now_ms + link_delay(link->board_link); f->len = len; memcpy(f->bytes, bytes, len);
    while (*p && (*p)->at <= f->at) p = &(*p)->next;
    f->next = *p; *p = f;
    return SEDS_OK;
}
static SedsResult deliver(const SedsPacketView *p, void *user)
{
    (void)user;
    const LinkPacket q = {p->ty == SEDS_DT_HEARTBEAT ? LINK_HEARTBEAT : p->ty == SEDS_DT_ABORT ? LINK_ABORT :
                          p->ty == SEDS_DT_LAUNCH_EXCHANGE ? LINK_EXCHANGE : LINK_COMMAND,
                          p->sender, p->sender_len, p->payload, p->payload_len, p->timestamp, p->time_epoch};
    if (p->ty != SEDS_DT_HEARTBEAT && p->ty != SEDS_DT_ABORT && p->ty != SEDS_DT_VALVE_COMMAND && p->ty != SEDS_DT_LAUNCH_EXCHANGE) return SEDS_OK;
    return link_deliver(&q) ? SEDS_HANDLER_ERROR : SEDS_OK;
}
static SedsResult deliver_actuator(const SedsPacketView *p, void *user)
{
    (void)user;
    const LinkPacket q = {LINK_EXCHANGE, p->sender, p->sender_len, p->payload, p->payload_len, p->timestamp, p->time_epoch};
    if (p->ty != SEDS_DT_LAUNCH_EXCHANGE) return SEDS_OK;
    return actuator_deliver(&q) ? SEDS_HANDLER_ERROR : SEDS_OK;
}
static SedsResult ignore(const SedsPacketView *p, void *user) { (void)p; (void)user; return SEDS_OK; }

void link_board_boot(void)
{
    static const SedsLocalEndpointDesc board[] = {{.endpoint = SEDS_EP_VALVE_BOARD, .packet_handler = deliver},
        {.endpoint = SEDS_EP_ABORT, .packet_handler = deliver}, {.endpoint = SEDS_EP_HEART_BEAT, .packet_handler = deliver}};
    if (vb) seds_router_free(vb);
    vb = seds_router_new(clock_ms, NULL, board, 3);
    assert(vb && seds_router_set_sender_id(vb, "VB", 2) == SEDS_OK);
    assert((vb_side = seds_router_add_side_packed(vb, "can", 3, send_frame, &links[3], false)) >= 0);
    assert(seds_router_configure_timesync(vb, true, 0, 100, 5000, 2000, 2000) == SEDS_OK); /* As telemetry.c. */
}
void link_station_time(uint64_t unix_ms)
{
    const time_t s = (time_t)(unix_ms / 1000U);
    const struct tm *const u = gmtime(&s);
    assert(u);
    const struct tm t = *u;
    assert(seds_router_set_local_network_datetime_millis(gs, t.tm_year + 1900, (uint8_t)(t.tm_mon + 1), (uint8_t)t.tm_mday,
               (uint8_t)t.tm_hour, (uint8_t)t.tm_min, (uint8_t)t.tm_sec, (uint16_t)(unix_ms % 1000U)) == SEDS_OK);
}
void link_open(const char *schema, uint64_t unix_ms)
{
    static const SedsLocalEndpointDesc station[] = {{.endpoint = SEDS_EP_GROUND_STATION, .packet_handler = ignore}};
    assert(seds_schema_register_json_file(schema, strlen(schema)) == SEDS_OK);
    gs = seds_router_new(clock_ms, NULL, station, 1);
    gb = seds_router_new(clock_ms, NULL, NULL, 0);
    assert(gs && gb && seds_router_set_sender_id(gs, "GS", 2) == SEDS_OK && seds_router_set_sender_id(gb, "GB", 2) == SEDS_OK);
    (void)seds_dtype_set_scheduling_class((uint32_t)SEDS_DT_ABORT, -1);
    assert((gs_side = seds_router_add_side_packed(gs, "gb", 2, send_frame, &links[0], false)) >= 0);
    assert((gb_up = seds_router_add_side_packed(gb, "gs", 2, send_frame, &links[1], false)) >= 0);
    assert((gb_down = seds_router_add_side_packed(gb, "can", 3, send_frame, &links[2], false)) >= 0);
    assert(seds_router_configure_timesync(gs, true, 1, 50, 5000, 2000, 2000) == SEDS_OK);
    assert(seds_router_configure_timesync(gb, true, 0, 100, 5000, 2000, 2000) == SEDS_OK);
    link_station_time(unix_ms);
    link_board_boot();
    static const SedsLocalEndpointDesc actuator[] = {{.endpoint = SEDS_EP_ACTUATOR_BOARD, .packet_handler = deliver_actuator}};
    ab = seds_router_new(clock_ms, NULL, actuator, 1);
    assert(ab && seds_router_set_sender_id(ab, "AB", 2) == SEDS_OK);
    assert((gb_actuator = seds_router_add_side_packed(gb, "ab", 2, send_frame, &links[4], false)) >= 0);
    assert((ab_side = seds_router_add_side_packed(ab, "can", 3, send_frame, &links[5], false)) >= 0);
    assert(seds_router_configure_timesync(ab, true, 0, 100, 5000, 2000, 2000) == SEDS_OK);
}
void link_close(void)
{
    for (int i = 0; i < LINKS; i++) while (links[i].first) { Frame *f = links[i].first; links[i].first = f->next; free(f); }
    seds_router_free(gs); seds_router_free(gb); seds_router_free(vb); seds_router_free(ab);
}
void link_cut(int boards) { cut = boards; }
void link_hold_time(int boards) { no_time = boards; }
void link_poll(uint64_t ms)
{
    now_ms = ms;
    for (int i = 0; i < LINKS; i++)
        while (links[i].first && links[i].first->at <= now_ms) {
            Frame *f = links[i].first;
            links[i].first = f->next;
            if (!(links[i].board_link & cut))
                (void)seds_router_rx_packed_packet_to_queue_from_side(*links[i].to, (uint32_t)*links[i].side, f->bytes, f->len);
            free(f);
        }
    SedsRouter *all[] = {gs, gb, vb, ab};
    for (int i = 0; i < 4; i++) { tune(all[i]); (void)seds_router_periodic(all[i], 0); (void)seds_router_process_all_queues(all[i]); }
}
void link_station_stamp(uint64_t *unix_ms, uint16_t *epoch)
{
    assert(seds_router_get_network_time_ms_with_epoch(gs, unix_ms, epoch) == SEDS_OK);
}
void link_station_send(LinkType type, const uint8_t *payload, size_t len)
{
    static const uint32_t heartbeat[] = {SEDS_EP_HEART_BEAT, SEDS_EP_VALVE_BOARD}, command[] = {SEDS_EP_GROUND_STATION, SEDS_EP_VALVE_BOARD};
    static const uint32_t stop[] = {SEDS_EP_ABORT};
    uint64_t t; uint16_t e;
    tune(gs); link_station_stamp(&t, &e);
    const SedsPacketView p = {.ty = type == LINK_HEARTBEAT ? SEDS_DT_HEARTBEAT : type == LINK_ABORT ? SEDS_DT_ABORT : SEDS_DT_VALVE_COMMAND,
        .data_size = len, .sender = "GS", .sender_len = 2, .timestamp = t, .time_epoch = e, .payload = payload, .payload_len = len,
        .endpoints = type == LINK_HEARTBEAT ? heartbeat : type == LINK_ABORT ? stop : command, .num_endpoints = type == LINK_ABORT ? 1 : 2};
    assert(seds_router_transmit_message_queue(gs, &p) == SEDS_OK);
}
int link_board_stamp_age(uint16_t epoch, uint64_t unix_ms, uint8_t *kind, int64_t *age_ms)
{
    return seds_router_network_stamp_age_ms(vb, epoch, unix_ms, kind, age_ms);
}
int link_actuator_stamp_age(uint16_t epoch, uint64_t unix_ms, uint8_t *kind, int64_t *age_ms)
{
    return seds_router_network_stamp_age_ms(ab, epoch, unix_ms, kind, age_ms);
}
int link_board_time(uint64_t *unix_ms, uint16_t *epoch) { return seds_router_get_network_time_ms_with_epoch(vb, unix_ms, epoch); }
int link_exchange_pending(int board, uint64_t *ids, int size)
{
    SedsReliablePendingRow rows[8]; int n = 0;
    const int32_t total = seds_router_copy_reliable_pending(board == LINK_VALVE ? vb : ab, 0U, rows, 8U);
    for (int32_t i = 0; i < total && i < 8; i++) if (rows[i].data_type == SEDS_DT_LAUNCH_EXCHANGE && n < size) ids[n++] = rows[i].packet_id;
    return n;
}
void link_exchange_complete(int board, uint64_t id) { (void)seds_router_complete_reliable(board == LINK_VALVE ? vb : ab, id); }
int link_exchange_send(int board, const uint8_t *payload, size_t len)
{
    static const uint32_t to_valve = SEDS_EP_VALVE_BOARD, to_actuator = SEDS_EP_ACTUATOR_BOARD;
    SedsRouter *r = board == LINK_VALVE ? vb : ab;
    SedsPacketView p = {.ty = SEDS_DT_LAUNCH_EXCHANGE, .data_size = len, .sender = board == LINK_VALVE ? "VB" : "AB", .sender_len = 2,
        .endpoints = board == LINK_VALVE ? &to_actuator : &to_valve, .num_endpoints = 1, .payload = payload, .payload_len = len};
    if (seds_router_get_network_time_ms_with_epoch(r, &p.timestamp, &p.time_epoch) != SEDS_OK) p.timestamp = now_ms;
    tune(r); return seds_router_transmit_message_queue(r, &p);
}
int link_board_status(uint8_t *state, uint8_t *reference, uint8_t *holding, uint8_t *reason, uint32_t *sample_ms, uint32_t *step_ms)
{
    SedsTimeSyncStatus s;
    const int r = seds_router_get_timesync_status(vb, &s);
    if (r == SEDS_OK) {
        *state = s.state; *reference = s.is_reference; *holding = s.holding;
        *reason = s.last_step_reason; *sample_ms = s.last_sample_age_ms; *step_ms = s.last_step_age_ms;
    }
    return r;
}
