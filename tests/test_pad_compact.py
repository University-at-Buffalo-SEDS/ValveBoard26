"""Persistent-store compaction on the pad (Core/Src/pad_compact.c).

A store write that finds its bank full compacts first, and the page erase
stalls code fetches. On entering Fill or Armed the telemetry thread reserves
room for every store write the flight can make. Checked here with the real
pad_compact.c and the pinned LaunchCore persistent store on the Valve Board's
store geometry (4 KiB, two 2 KiB banks, 8-byte writes):
- on a nearly full store, the writes from Armed on erase without the reserve
  (the behaviour before this change) and erase nothing after it;
- one reserve per entry into Fill or Armed, retried while the store is busy,
  never off the telemetry thread; the launch and valve paths do not call it;
- a failure is counted and reported, and touches no launch gate.
"""
from pathlib import Path
import re
import subprocess
import tempfile
import unittest

from native_sdk import configured_dependency_source

ROOT = Path(__file__).resolve().parents[1]

MAIN = r"""
#include "pad_compact.h"
#include "flight_state_cache.h"
#include "persistent_store.h"
#include "launchcore/storage.h"
#include <assert.h>
#include <stdio.h>
#include <string.h>

#define STORE_SIZE 0x1000u
#define ERASE_SIZE 0x0800u
static uint8_t flash[STORE_SIZE];
static unsigned erases, reports, on_telemetry = 1, busy_passes;
static launchcore_storage_status_t f_init(void) { return LAUNCHCORE_STORAGE_OK; }
static launchcore_storage_status_t f_read(uint32_t a, void *p, uint32_t n) { memcpy(p, flash + a, n); return LAUNCHCORE_STORAGE_OK; }
static launchcore_storage_status_t f_write(uint32_t a, const void *p, uint32_t n) {
    assert(a % 8u == 0u);
    for (uint32_t i = 0; i < n; ++i) { assert((flash[a + i] & ((const uint8_t *)p)[i]) == ((const uint8_t *)p)[i]); flash[a + i] = ((const uint8_t *)p)[i]; }
    return LAUNCHCORE_STORAGE_OK;
}
static launchcore_storage_status_t f_erase(uint32_t a, uint32_t n) {
    assert(a % ERASE_SIZE == 0u && n % ERASE_SIZE == 0u); ++erases; memset(flash + a, 0xFF, n); return LAUNCHCORE_STORAGE_OK;
}
static launchcore_storage_layout_t geometry;
static const launchcore_storage_layout_t *f_layout(void) { return &geometry; }
static const launchcore_storage_driver_t fake = {.init = f_init, .read = f_read, .write = f_write, .erase = f_erase, .layout = f_layout};

/* persistent_store.c's reserve without ThreadX: the same LaunchCore calls. */
launchcore_persist_status_t persistent_store_try_reserve(uint32_t min_free, bool *compacted, uint32_t *free_after, bool *busy) {
    launchcore_persist_strict_info_t info; launchcore_persist_space_t space;
    *compacted = false; *free_after = 0u; *busy = false;
    if (busy_passes) { --busy_passes; *busy = true; return LAUNCHCORE_PERSIST_STORAGE_ERROR; }
    launchcore_persist_status_t s = launchcore_persist_reserve_strict(min_free, compacted, &info);
    if (launchcore_persist_space_strict(&space, &info) == LAUNCHCORE_PERSIST_OK) *free_after = space.free;
    return s;
}
bool pad_compact_on_telemetry_thread(void) { return on_telemetry != 0u; }
void pad_compact_report_failure(uint32_t status) { (void)status; ++reports; }

static void set(uint32_t key, const void *v, size_t n) {
    launchcore_persist_strict_info_t info;
    assert(launchcore_persist_set_strict(key, v, n, &info) == LAUNCHCORE_PERSIST_OK);
}
#define FLIGHT_STATE 0x46535441u
#define FILL 0x46524456u
#define FLOOR 0x4252464Cu
#define BOOT 0x42524745u
#define MARKER 0x434D4D53u
static uint8_t image[STORE_SIZE];

/* A commissioned store, then flight-state writes until less than half the
 * budget is free: the next flight would compact. */
static void nearly_full(void) {
    memset(flash, 0xFF, sizeof flash); erases = 0;
    launchcore_persist_strict_info_t info; uint8_t id[8] = {1}, floor[16] = {2}, marker[40] = {3}, zero[12] = {4};
    assert(launchcore_persist_provision_virgin_strict(BOOT, id, sizeof id, &info) == LAUNCHCORE_PERSIST_OK);
    set(FLOOR, floor, sizeof floor); set(MARKER, marker, sizeof marker); set(0x565A4552u, zero, sizeof zero);
    launchcore_persist_space_t space; uint8_t v = 0;
    for (;;) {
        assert(launchcore_persist_space_strict(&space, &info) == LAUNCHCORE_PERSIST_OK);
        if (space.free < PAD_COMPACT_BUDGET_BYTES / 2u) break;
        v = (uint8_t)(v == 1u ? 2u : 1u); set(FLIGHT_STATE, &v, 1);
    }
    erases = 0;
}
/* Every store write from Fill on: eight flight-state changes, the
 * recovery floor and boot generation. Returns the erases. */
static unsigned flight(void) {
    const unsigned before = erases; uint8_t floor[16] = {9}, id[8] = {7};
    static const uint8_t states[8] = {6, 7, 16, 13, 15, 1, 2, 6};
    for (unsigned i = 0; i < 8u; ++i) set(FLIGHT_STATE, &states[i], 1);
    set(FLOOR, floor, sizeof floor); set(BOOT, id, sizeof id);
    return erases - before;
}
static void check_values(void) {
    launchcore_persist_strict_info_t info; uint8_t v = 0; size_t n = 1;
    assert(launchcore_persist_get_strict(FLIGHT_STATE, &v, &n, &info) == LAUNCHCORE_PERSIST_OK && v == 6);
    uint8_t m[40]; n = sizeof m; assert(launchcore_persist_get_strict(MARKER, m, &n, &info) == LAUNCHCORE_PERSIST_OK && m[0] == 3);
}

int main(int argc, char **argv) {
    assert(argc == 2);
    geometry = (launchcore_storage_layout_t){0};
    geometry.persistent_data_base = 0; geometry.persistent_data_size = STORE_SIZE;
    geometry.persistent_data_erase_size = ERASE_SIZE; geometry.persistent_data_write_size = 8;
    launchcore_storage_set_driver(&fake);
    assert(launchcore_storage_init() == LAUNCHCORE_STORAGE_OK);
    if (!strcmp(argv[1], "flight")) {
        nearly_full(); memcpy(image, flash, sizeof image);
        const unsigned without = flight();
        assert(without > 0u); /* before this change: the flight compacts */
        memcpy(flash, image, sizeof flash); erases = 0;
        pad_compact_on_state(FLIGHT_STATE_NET_STARTUP);
        pad_compact_on_state(FLIGHT_STATE_NET_IDLE);
        assert(g_pad_compact_runs == 0u && erases == 0u);
        pad_compact_on_state(FLIGHT_STATE_NET_FILL);   /* one reserve, on the pad */
        assert(g_pad_compact_runs == 1u && g_pad_compact_compactions == 1u && erases == 1u);
        assert(g_pad_compact_failures == 0u && g_pad_compact_free >= PAD_COMPACT_BUDGET_BYTES);
        pad_compact_on_state(FLIGHT_STATE_NET_FILL);   /* still Fill: not again */
        assert(g_pad_compact_runs == 1u);
        pad_compact_on_state(FLIGHT_STATE_NET_ARMED);  /* Armed: checks, room left, no write */
        assert(g_pad_compact_runs == 2u && g_pad_compact_compactions == 1u && erases == 1u);
        assert(flight() == 0u);                        /* from Armed on: no erase */
        pad_compact_on_state(FLIGHT_STATE_NET_LAUNCH);
        pad_compact_on_state(FLIGHT_STATE_NET_IN_FLIGHT);
        assert(g_pad_compact_runs == 2u && erases == 1u); /* never after Armed */
        check_values();
        printf("budget %u B: %u erase(s) from Fill on without the reserve, 0 after it\n",
               (unsigned)PAD_COMPACT_BUDGET_BYTES, without);
        return 0;
    }
    if (!strcmp(argv[1], "armed_first")) {           /* Armed straight from Idle */
        nearly_full();
        pad_compact_on_state(FLIGHT_STATE_NET_IDLE); pad_compact_on_state(FLIGHT_STATE_NET_ARMED);
        assert(g_pad_compact_runs == 1u && erases == 1u && flight() == 0u);
        return 0;
    }
    if (!strcmp(argv[1], "busy")) {
        nearly_full(); busy_passes = 2u;
        pad_compact_on_state(FLIGHT_STATE_NET_FILL); pad_compact_on_state(FLIGHT_STATE_NET_FILL);
        assert(g_pad_compact_busy == 2u && g_pad_compact_runs == 0u && erases == 0u);
        pad_compact_on_state(FLIGHT_STATE_NET_FILL);
        assert(g_pad_compact_runs == 1u && erases == 1u);
        busy_passes = 5u; nearly_full();             /* busy until Launch: given up, nothing waits */
        pad_compact_on_state(FLIGHT_STATE_NET_ARMED); pad_compact_on_state(FLIGHT_STATE_NET_LAUNCH);
        busy_passes = 0u; pad_compact_on_state(FLIGHT_STATE_NET_LAUNCH);
        assert(g_pad_compact_runs == 1u && erases == 0u);
        return 0;
    }
    if (!strcmp(argv[1], "wrong_thread")) {
        nearly_full(); on_telemetry = 0u;
        pad_compact_on_state(FLIGHT_STATE_NET_FILL);
        assert(g_pad_compact_runs == 0u && g_pad_compact_wrong_thread == 1u && erases == 0u);
        return 0;
    }
    if (!strcmp(argv[1], "failure")) {
        nearly_full();
        flash[0] ^= 0x01u;                             /* bank header damaged: CORRUPT */
        pad_compact_on_state(FLIGHT_STATE_NET_FILL);
        assert(g_pad_compact_runs == 1u && g_pad_compact_failures == 1u && reports == 1u);
        assert(g_pad_compact_status != LAUNCHCORE_PERSIST_OK && erases == 0u);
        return 0;                                      /* returned: nothing waits on it */
    }
    return 1;
}
"""


def function_body(text, name):
    start = text.index('{', text.index(name))
    depth = 0
    for i in range(start, len(text)):
        depth += text[i] == '{'
        depth -= text[i] == '}'
        if depth == 0:
            return text[start:i + 1]
    raise AssertionError(name)


def code(text):
    return re.sub(r'//[^\n]*', '', re.sub(r'/\*.*?\*/', '', text, flags=re.S))


class PadCompactTests(unittest.TestCase):
    def test_reserve_on_pad_then_no_erase_in_flight(self):
        lc = configured_dependency_source(ROOT, 'sedslaunchcore', 'SDK_FREE_LAUNCHCORE_SOURCE')
        with tempfile.TemporaryDirectory() as directory:
            d = Path(directory)
            (d / 'main.c').write_text(MAIN)
            exe = d / 'pad'
            subprocess.run(['cc', '-std=c11', '-Wall', '-Wextra', '-Werror', '-fsanitize=address,undefined',
                            '-I', str(ROOT / 'Core/Inc'), '-I', str(lc / 'bootloader/include'),
                            str(ROOT / 'Core/Src/pad_compact.c'), str(d / 'main.c'),
                            str(lc / 'bootloader/src/persist.c'), str(lc / 'bootloader/src/storage.c'),
                            str(lc / 'bootloader/src/crc32.c'), '-o', str(exe)], check=True)
            for case in ('flight', 'armed_first', 'busy', 'wrong_thread', 'failure'):
                with self.subTest(case=case):
                    subprocess.run([str(exe), case], check=True)

    def test_write_unit_matches_the_store(self):
        flash = (ROOT / 'Bootloader/storage_internal_flash.c').read_text()
        unit = re.search(r'\.persistent_data_write_size\s*=\s*(\d+)u', flash).group(1)
        self.assertIn(f'#define PAD_COMPACT_WRITE_UNIT {unit}u', (ROOT / 'Core/Inc/pad_compact.h').read_text())

    def test_only_the_telemetry_thread_calls_it(self):
        thread = (ROOT / 'Core/Src/telemetry_thread.c').read_text()
        loop = function_body(thread, 'void telemetry_thread_entry(ULONG initial_input)')
        self.assertIn('telemetry_pad_compact_poll();', code(loop))
        self.assertIn('pad_compact_on_state(flight_state_cache_value())',
                      code(function_body(thread, 'static void telemetry_pad_compact_poll(void)')))
        self.assertIn('tx_thread_identify() == &telemetry_thread',
                      function_body(thread, 'bool pad_compact_on_telemetry_thread(void)'))
        for name in ('launch_network.c', 'launch_exchange.c', 'launch_link.c', 'safety_thread.c', 'main_thread.c', 'data_acq_thread.c', 'valve_sensors.c', 'overpressure.c', 'vent_countdown.c', 'thread_comm.c'):
            source = (ROOT / 'Core/Src' / name).read_text()
            for word in ('pad_compact', 'persistent_store_try_reserve', 'launchcore_persist_reserve'):
                self.assertNotIn(word, source, name)

    def test_failure_touches_no_gate(self):
        pad = code((ROOT / 'Core/Src/pad_compact.c').read_text())
        store = code(function_body((ROOT / 'Core/Src/persistent_store.c').read_text(),
                                   'launchcore_persist_status_t persistent_store_try_reserve('))
        for word in ('controls_ready', 'bootstrap', 'storage_faulted', 'fault', 'result(', 'note_failure'):
            self.assertNotIn(word, store, word)
            self.assertNotIn(word, pad, word)
        self.assertIn('persistent_store_try_enter', store)
        report = function_body((ROOT / 'Core/Src/telemetry_thread.c').read_text(), 'void pad_compact_report_failure(')
        self.assertIn('log_telemetry_string_asynchronous(SEDS_DT_TELEMETRY_ERROR', report)
        self.assertNotIn('log_error_asynchronous', code(report))  # no vsnprintf in the image

    def test_firmware_links_it(self):
        self.assertIn('${CMAKE_CURRENT_SOURCE_DIR}/Core/Src/pad_compact.c', (ROOT / 'CMakeLists.txt').read_text())


if __name__ == '__main__':
    unittest.main()
