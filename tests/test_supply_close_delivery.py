"""Every overpressure command reaches the Actuator Board, also while the station is missing.

The station learns of it from a separate WARNING, sent every second while the trip is latched.

ACTUATOR_COMMAND is an Ordered type: SEDSnet holds a command back until every receiver of
the one before it has confirmed, and drops it without an error when that one is given up.
The production sender runs in real host SDK routers: station - gateway = CAN = VB, AB.
"""
from pathlib import Path
import subprocess
import tempfile
import unittest
from native_sdk import prepare_native_sdk
from test_launch_abort_policy import function

ROOT = Path(__file__).resolve().parents[1]
HARNESS = r'''
#include "sedsnet.h"
#include "sedsnet_config.h"
#include "board_commands.h"
#include "overpressure.h"
#include <assert.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#define TELEMETRY_ENABLED
enum { GS, GB, VB, AB, NODES, STEP_MS = 5, UNIX_S = 1794181190 };
typedef struct Frame { struct Frame *next; uint64_t at; size_t len; uint8_t bytes[]; } Frame;
static const char *const names[NODES] = {"GS", "GB", "VB", "AB"};
static SedsRouter *node[NODES];
static int32_t up[NODES], can[NODES];
static Frame *queue[NODES][2];
static uint64_t now_ms;
static int station = 1;
static uint8_t got[8]; static uint64_t got_ms[8]; static unsigned count;
static struct { SedsRouter *r; } g_router;
static SedsResult init_telemetry_router(void) { return SEDS_ERR; }
static uint64_t telemetry_now_ms(void) { return now_ms; }
PRODUCTION
static uint64_t clock_ms(void *user) { (void)user; return now_ms; }
static void put(int to, int side, const uint8_t *bytes, size_t len)
{
    Frame *f = malloc(sizeof *f + len), **p = &queue[to][side]; assert(f);
    f->next = NULL; f->at = now_ms + (side ? 2U : 10U); f->len = len; memcpy(f->bytes, bytes, len);
    while (*p) p = &(*p)->next;
    *p = f;
}
static SedsResult send_up(const uint8_t *bytes, size_t len, void *user) { put((int)(intptr_t)user == GS ? GB : GS, 0, bytes, len); return SEDS_OK; }
static SedsResult send_can(const uint8_t *bytes, size_t len, void *user)
{
    for (int i = GB; i < NODES; i++) if (i != (int)(intptr_t)user) put(i, 1, bytes, len);
    return SEDS_OK;
}
static char notice[200]; static uint64_t notice_ms; static unsigned station_commands;
static SedsResult station_rx(const SedsPacketView *p, void *user)
{
    (void)user;
    if (p->ty == SEDS_DT_ACTUATOR_COMMAND) station_commands++;
    if (p->ty == SEDS_DT_WARNING && !notice_ms) {
        assert(p->payload_len < sizeof notice);
        memcpy(notice, p->payload, p->payload_len); notice_ms = now_ms;
    }
    return SEDS_OK;
}
static void warn(void)
{
    char text[OVERPRESSURE_REPORT_MAX];
    const uint32_t len = overpressure_format_report(text, sizeof text, 'R', 912U, 3U, 1U);
    (void)seds_router_log_string_ex(node[VB], SEDS_DT_WARNING, text, len, NULL, 1);
}
static SedsResult ignore(const SedsPacketView *p, void *user) { (void)p; (void)user; return SEDS_OK; }
static SedsResult receive(const SedsPacketView *p, void *user)
{
    (void)user;
    if (p->ty != SEDS_DT_ACTUATOR_COMMAND) return SEDS_OK;
    assert(count < 8U && p->sender_len == 2U && !memcmp(p->sender, "VB", 2U));
    assert(p->timestamp / 1000U >= UNIX_S && p->timestamp <= UNIX_S * UINT64_C(1000) + now_ms + 100U);
    got_ms[count] = now_ms; got[count++] = p->payload[0];
    return SEDS_OK;
}
static void run(uint64_t ms)
{
    for (const uint64_t end = now_ms + ms; now_ms < end;) {
        now_ms += STEP_MS;
        for (int i = 0; i < NODES; i++) for (int s = 0; s < 2; s++)
            while (queue[i][s] && queue[i][s]->at <= now_ms) {
                Frame *f = queue[i][s]; queue[i][s] = f->next;
                if (i != GS || station) (void)seds_router_rx_packed_packet_to_queue_from_side(node[i], (uint32_t)(s ? can[i] : up[i]), f->bytes, f->len);
                free(f);
            }
        for (int i = station ? GS : GB; i < NODES; i++) { (void)seds_router_periodic(node[i], 0U); (void)seds_router_process_all_queues(node[i]); }
    }
}
int main(int argc, char **argv)
{
    assert(argc == 4);
    const uint64_t gone = strtoull(argv[2], NULL, 0), back = strtoull(argv[3], NULL, 0);
    assert(seds_schema_register_json_file(argv[1], strlen(argv[1])) == SEDS_OK);
    const SedsLocalEndpointDesc ends[NODES] = {[GS] = {.endpoint = SEDS_EP_GROUND_STATION, .packet_handler = station_rx},
        [VB] = {.endpoint = SEDS_EP_VALVE_BOARD, .packet_handler = ignore}, [AB] = {.endpoint = SEDS_EP_ACTUATOR_BOARD, .packet_handler = receive}};
    for (int i = 0; i < NODES; i++) {
        node[i] = seds_router_new(clock_ms, NULL, i == GB ? NULL : &ends[i], i == GB ? 0U : 1U);
        assert(node[i] && seds_router_set_sender_id(node[i], names[i], 2U) == SEDS_OK);
        if (i <= GB) assert((up[i] = seds_router_add_side_packed(node[i], "uart", 4U, send_up, (void *)(intptr_t)i, false)) >= 0);
        if (i >= GB) assert((can[i] = seds_router_add_side_packed(node[i], "can", 3U, send_can, (void *)(intptr_t)i, false)) >= 0);
        assert(seds_router_configure_timesync(node[i], true, i == GS, i == GS ? 50U : 100U, 5000U, 2000U, 2000U) == SEDS_OK);
    }
    assert(seds_router_set_local_network_datetime_millis(node[GS], 2026, 11, 8, 23, 39, 50, 0) == SEDS_OK);
    g_router.r = node[VB];
    run(30000U);
    if (gone) { station = 0; run(gone); }
    const uint8_t sent[3] = {CMD_NITROGEN_CLOSE | 0x80U, CMD_NITROUS_CLOSE | 0x80U, 16U | 0x80U};
    const uint64_t at = now_ms;
    /* A notice already waiting for the station must not hold the commands back either. */
    warn();
    for (unsigned i = 0; i < 3U; i++) assert(telemetry_send_actuator_command_locked(sent[i]) == SEDS_OK);
    uint64_t returned = 0U;
    for (uint64_t t = 0U; t < back + 8000U; t += 100U) {
        if (t >= back && !returned) { station = 1; returned = now_ms; }
        if (t % 1000U == 0U) warn();
        run(100U);
    }
    for (unsigned i = 0; i < count; i++) printf("command %u after %u ms\n", got[i] & 0x7fU, (unsigned)(got_ms[i] - at));
    printf("station %u ms after its return: %s\n", notice_ms ? (unsigned)(notice_ms - returned) : 0U, notice);
    fflush(stdout);
    const int good = count == 3U && !memcmp(got, sent, 3U) && got_ms[2] - at <= 200U &&
        notice_ms && notice_ms - returned <= 2500U && !station_commands &&
        !strcmp(notice, "Valve Board overpressure relief, limit 850 psi: 912 psi, supply closes and abort sent to Actuator Board [R3]");
    _Exit(good ? 0 : 1);
}
'''


class SupplyCloseDeliveryTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        sdk = prepare_native_sdk(ROOT)
        cls.tmp = tempfile.TemporaryDirectory(prefix='supply-close-')
        source, cls.exe = Path(cls.tmp.name) / 'test.c', Path(cls.tmp.name) / 'test'
        production = function((ROOT / 'Core/Src/telemetry.c').read_text(), 'telemetry_send_actuator_command_locked')
        source.write_text(HARNESS.replace('PRODUCTION', production))
        subprocess.run(['cc', '-std=gnu11', '-Wall', '-Wextra', '-Wno-unused-function', '-I', str(ROOT / 'Core/Inc'),
                        '-I', str(Path(sdk['header']).parent), str(source), str(ROOT / 'Core/Src/overpressure.c'), sdk['archive'], '-lpthread', '-lm', '-ldl',
                        '-o', str(cls.exe)], check=True)

    @classmethod
    def tearDownClass(cls):
        cls.tmp.cleanup()

    def test_commands_arrive_at_once_and_the_station_learns_of_it(self):
        # Station missing before the commands, and until how long after them (ms).
        for gone, back in ((0, 0), (50, 60000), (1000, 60000), (5000, 60000), (20000, 60000),
                           (29000, 60000), (31000, 60000), (1000, 1000), (1000, 1900)):
            with self.subTest(gone=gone, back=back):
                r = subprocess.run([str(self.exe), str(ROOT / 'config/sedsnet.json'), str(gone), str(back)],
                                   capture_output=True, text=True, timeout=120)
                self.assertEqual(r.returncode, 0, r.stdout + r.stderr)


if __name__ == '__main__':
    unittest.main()
