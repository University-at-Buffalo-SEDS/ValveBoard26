"""Which senders the launch exchange takes as the Actuator Board, judged by the real SEDSnet router.

On a compact (CAN) link a packet's sender is its wire identity "@addr:<n>", not the name.
Core/Src/launch_network.c is compiled as it is and linked with the SEDSnet library the
board builds (tests/native_sdk.py); only the RTOS, the state owner and the network clock
are stubbed. A taken message reaches launch_link_receive at the next service pass."""
import pathlib
import subprocess
import tempfile
import unittest

from native_sdk import prepare_native_sdk

ROOT = pathlib.Path(__file__).resolve().parents[1]
OWN, OTHER, OTHER_ADDRESS = 'VB', 'AB', 483403151
# Other stations' deterministic identities; the program checks each against the real router.
STRANGERS = {'GB': 310625998, 'DAQ': 14161550, 'GS': 3561204631}

STUBS = {
    'tx_api.h': '#pragma once\n#include <stdint.h>\ntypedef unsigned long ULONG;\nULONG tx_time_get(void);\n',
    'telemetry.h': '#pragma once\n#include "sedsnet_config.h"\n'
                   'typedef struct { SedsRouter *r; uint8_t created; uint64_t start_time; } RouterState;\n'
                   'extern RouterState g_router;\nuint64_t telemetry_now_ms(void);\n',
    'board_recovery_boot.h': '#pragma once\n#include <stdint.h>\nuint64_t board_recovery_boot_current(void);\n',
}

MAIN = r"""
#include <assert.h>
#include <stdio.h>
#include <string.h>
#include "launch_network.h"
#include "launch_link.h"
#include "telemetry.h"
#include "tx_api.h"

RouterState g_router;
static unsigned received;
ULONG tx_time_get(void) { return 1000; }
uint64_t telemetry_now_ms(void) { return 1000; }
uint64_t board_recovery_boot_current(void) { return 5; }
int telemetry_router_enter(void) { return 1; }
int telemetry_router_leave(void) { return 1; }
bool launch_link_receive(const lx_message_t *m, uint32_t now, lx_message_t *answer) {
    (void)now; assert(m->kind == LX_ACCEPTED); answer->kind = 0; received++; return true;
}
bool launch_link_service(uint32_t boot, uint32_t now, lx_message_t *out) { (void)boot; (void)now; out->kind = 0; return false; }

/* Whether the exchange takes this sender as the other board. */
static int taken(const char *sender, size_t len) {
    uint8_t payload[LX_SIZE];
    const lx_message_t m = {.kind = LX_ACCEPTED, .outcome = LX_WAITING, .stamp = 1, .boot = 2};
    lx_encode(&m, payload);
    const SedsPacketView p = {.ty = SEDS_DT_LAUNCH_EXCHANGE, .sender = sender, .sender_len = len,
                              .payload = payload, .payload_len = LX_SIZE, .data_size = LX_SIZE};
    const unsigned before = received;
    launch_network_handle(&p); launch_network_service();
    return received != before;
}
#define TAKEN(s) taken(s, sizeof s - 1U)
static int station(SedsRouter *r, const char *sender, const char *name) {
    return seds_router_sender_matches_station(r, sender, strlen(sender), name, strlen(name));
}

int main(void) {
    SedsRouter *r = seds_router_new(NULL, NULL, NULL, 0);
    assert(r && seds_router_set_sender_id(r, OWN, sizeof OWN - 1U) == SEDS_OK);
    assert(!TAKEN("@addr:" OTHER_ADDRESS)); /* No router yet: nothing is taken. */
    g_router.r = r;
    /* The hashes: each identity is its own name's, by the real library. */
    assert(station(r, "@addr:" OTHER_ADDRESS, OTHER));
    STRANGER_CHECKS
    /* Nothing learned: the other board's name and its deterministic identity. */
    assert(TAKEN(OTHER) && TAKEN("@addr:" OTHER_ADDRESS));
    /* Other stations, malformed or out of range identities, other names. */
    STRANGER_DROPS
    assert(!TAKEN("@addr:x") && !TAKEN("@addr:") && !TAKEN("@addr:4294967296") && !TAKEN("@addr:-1"));
    assert(!TAKEN("ABC") && !TAKEN("") && !TAKEN(OWN) && !taken(NULL, 0));
    { char nul[] = OTHER "\0"; assert(!taken(nul, sizeof nul - 1U)); }
    /* Another name holds the other board's identity as an assigned address: that name decides, closed. */
    assert(seds_router_configure_address(r, 2, ADDRESS_VALUE) == SEDS_OK);
    assert(!station(r, "@addr:" OTHER_ADDRESS, OTHER) && !TAKEN("@addr:" OTHER_ADDRESS));
    assert(TAKEN(OTHER)); /* The plain name still is the name. */
    g_router.r = NULL; seds_router_free(r);
    puts("ok"); return 0;
}
"""


def program(own, other, address, strangers):
    checks = ' '.join(f'assert(station(r, "@addr:{a}", "{n}") && !station(r, "@addr:{a}", OTHER));'
                      for n, a in strangers.items())
    drops = ' '.join(f'assert(!TAKEN("@addr:{a}") && !TAKEN("{n}"));' for n, a in strangers.items())
    return (f'#define OWN "{own}"\n#define OTHER "{other}"\n#define OTHER_ADDRESS "{address}"\n'
            f'#define ADDRESS_VALUE {address}U\n' +
            MAIN.replace('STRANGER_CHECKS', checks).replace('STRANGER_DROPS', drops))


def build_and_run(test, source):
    sdk = prepare_native_sdk(ROOT)
    (ROOT / 'build').mkdir(exist_ok=True)
    with tempfile.TemporaryDirectory(dir=ROOT / 'build') as tmp:
        tmp = pathlib.Path(tmp)
        for name, text in STUBS.items():
            (tmp / name).write_text(text)
        (tmp / 'main.c').write_text(program(OWN, OTHER, OTHER_ADDRESS, STRANGERS))
        exe = tmp / 'sender'
        cc = subprocess.run(['cc', '-std=c11', '-Wall', '-Wextra', '-Werror', '-DTELEMETRY_ENABLED',
                             '-I' + str(tmp), '-I' + str(ROOT / 'Core/Inc'), '-I' + str(pathlib.Path(sdk['header']).parent),
                             str(tmp / 'main.c'), str(source), str(ROOT / 'Core/Src/launch_exchange.c'),
                             sdk['archive'], '-lpthread', '-lm', '-ldl', '-o', str(exe)], capture_output=True, text=True)
        test.assertEqual(cc.returncode, 0, cc.stderr)
        run = subprocess.run([str(exe)], capture_output=True, text=True, timeout=60)
        test.assertEqual(run.returncode, 0, run.stdout + run.stderr)


class LaunchSenderIdentityTests(unittest.TestCase):
    def test_the_other_board_is_matched_by_station_identity_on_compact_links(self):
        build_and_run(self, ROOT / 'Core/Src/launch_network.c')


if __name__ == '__main__':
    unittest.main()
