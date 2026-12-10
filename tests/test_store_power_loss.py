"""A power loss during any write to the persistent store leaves the store usable.

The production persistent_store.c runs over the actual LaunchCore journal. Power is cut at
every flash word and page erase of every write, with the word or page in progress left half
done, and again during the repair at the next start. A word that fails the flash ECC check
raises NMI; the production driver and NMI handler must survive it.
"""
import re
import shutil
import subprocess
import tempfile
import unittest
from pathlib import Path
from test_persist_endurance import ROOT, board_value, launchcore_source
from test_launch_abort_policy import function

STORE = r'''
#include <assert.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "persistent_store.h"
#include "persistent_store_health.h"
#include "launchcore/storage.h"
#include "main.h"
#include "tx_api.h"
enum { PAGE = 2048, KEYS = 4 };
/* lost: words that fail the ECC check; the driver returns them as zero. */
typedef struct { uint8_t bytes[2 * PAGE], lost[2 * PAGE / 8]; } Flash;
static Flash now, keep, torn, after;
#define disk now.bytes
static long left = -1, steps; static int dead, mode;
static const launchcore_storage_layout_t layout = {.persistent_data_size = sizeof disk, .persistent_data_erase_size = PAGE, .persistent_data_write_size = 8};
static launchcore_storage_status_t media_init(void) { return LAUNCHCORE_STORAGE_OK; }
static const launchcore_storage_layout_t *media_layout(void) { return &layout; }
static launchcore_storage_status_t media_read(uint32_t a, void *p, uint32_t n) 
{
    for (uint32_t i = 0; i < n; i++) ((uint8_t *)p)[i] = now.lost[(a + i) / 8] ? 0 : disk[a + i];
    return LAUNCHCORE_STORAGE_OK;
}
static int step(void) { steps++; if (dead) return 2; if (left == 0) { dead = 1; return 1; } if (left > 0) left--; return 0; }
/* mode 0: the step in progress did nothing, 1: random bits of it, 2: half of it, 3: unreadable words */
static launchcore_storage_status_t media_erase(uint32_t a, uint32_t n)
{
    for (; n; a += PAGE, n -= PAGE) {
        const int s = step();
        for (int i = 0; s == 1 && i < PAGE; i++) disk[a + i] |= mode == 1 ? (uint8_t)rand() : mode == 2 && i < PAGE / 2 ? 255 : 0;
        for (int i = 0; s == 1 && mode == 3 && i < PAGE / 8; i++) if (rand() % 3) now.lost[a / 8 + i] = 1;
        if (s) return LAUNCHCORE_STORAGE_ERR_ERASE;
        memset(disk + a, 255, PAGE); memset(now.lost + a / 8, 0, PAGE / 8);
    }
    return LAUNCHCORE_STORAGE_OK;
}
static launchcore_storage_status_t media_write(uint32_t a, const void *p, uint32_t n)
{
    for (uint32_t i = 0; i < n; i += 8) {
        uint8_t w[8]; memset(w, 255, 8); memcpy(w, (const uint8_t *)p + i, n - i < 8 ? n - i : 8);
        const int s = step();
        for (int k = 0; s == 1 && k < 8; k++) disk[a + i + k] &= mode == 1 ? (uint8_t)(w[k] | rand()) : mode == 2 && k < 4 ? w[k] : 255;
        if (s == 1 && mode == 3) now.lost[(a + i) / 8] = 1;
        if (s) return LAUNCHCORE_STORAGE_ERR_WRITE;
        assert(!now.lost[(a + i) / 8]);
        for (int k = 0; k < 8; k++) { assert(disk[a + i + k] == 255); disk[a + i + k] = w[k]; }
    }
    return LAUNCHCORE_STORAGE_OK;
}
const launchcore_storage_driver_t launchcore_board_storage_driver = {.init = media_init, .read = media_read, .erase = media_erase, .write = media_write, .layout = media_layout};
static const uint32_t key[KEYS] = {0x42524745, 0x4252464c, 0x46535445, 0x4C4D524B};
static const size_t size[KEYS] = {8, 16, 1, 8};
static uint8_t value[KEYS][16];
/* Start with power for this many flash steps; -1: no cut. */
static void power_on_for(long flash_steps)
{
    left = flash_steps; dead = 0; phase = 0U; bootstrap_complete_verified = 0U;
    controls_ready = bootstrap_hold = recovery_metadata_ready = storage_faulted = false;
    (void)persistent_store_boot_begin();
}
static void power_on(void) { power_on_for(-1); }
static int good(int changed, const uint8_t *fresh)
{
    if (!persistent_store_controls_ready()) return 0;
    for (int k = 0; k < KEYS; k++) {
        uint8_t got[16]; size_t n = sizeof got;
        if (persistent_store_get(key[k], got, &n) != LAUNCHCORE_PERSIST_OK || n != size[k]) return 0;
        if (memcmp(got, value[k], n) && !(k == changed && !memcmp(got, fresh, n))) return 0;
    }
    return 1;
}
int main(void)
{
    srand(1); memset(disk, 255, sizeof disk); power_on();
    for (int k = 0; k < KEYS; k++) { for (int i = 0; i < 16; i++) value[k][i] = (uint8_t)(k * 37 + i + 1); assert(persistent_store_set(key[k], value[k], size[k]) == LAUNCHCORE_PERSIST_OK); }
    unsigned cuts = 0, again = 0, erasing = 0;
    for (int round = 0; round < 130; round++) {
        const int k = round % KEYS; uint8_t fresh[16]; memcpy(fresh, value[k], 16); fresh[0] = (uint8_t)(fresh[0] % 250U + 1U);
        keep = now; steps = 0;
        assert(persistent_store_set(key[k], fresh, size[k]) == LAUNCHCORE_PERSIST_OK);
        const long total = steps; after = now; erasing += total > 10;
        for (mode = 0; mode < 4; mode++) for (long cut = 0; cut < total; cut++) {
            now = keep; power_on(); left = cut;
            (void)persistent_store_set(key[k], fresh, size[k]);
            torn = now; steps = 0; power_on(); const long repair = steps; cuts++;
            if (!good(k, fresh)) { printf("write %d, cut %ld, mode %d: store lost\n", round, cut, mode); return 1; }
            for (long second = 0; second < repair; second += total > 10 ? 5 : 1) {
                now = torn; power_on_for(second); power_on(); again++;
                if (!good(k, fresh)) { printf("write %d, cut %ld, second cut %ld: store lost\n", round, cut, second); return 1; }
            }
        }
        now = after; memcpy(value[k], fresh, 16); power_on();
    }
    assert(erasing >= 2U);
    /* Real damage, not an interrupted write, stays rejected. */
    memset(disk, 0x5A, sizeof disk); for (int i = 0; i < 2; i++) memcpy(disk + i * PAGE, after.bytes + i * PAGE, 64);
    power_on(); assert(!persistent_store_controls_ready());
    printf("%u power cuts, %u more during the repair: store intact\n", cuts, again);
    return 0;
}
'''

ECC = r'''
#include <assert.h>
#include <setjmp.h>
#include <stdbool.h>
#include <stdint.h>
#include <string.h>
#include <sys/mman.h>
#define LAUNCHCORE_INTERNAL_FLASH_BASE 0x08000000u
#define LAUNCHCORE_INTERNAL_FLASH_SIZE (512u * 1024u)
#define FLASH_ECCR_ECCD UINT32_C(0x80000000)
#define __HAL_FLASH_DATA_CACHE_DISABLE() ((void)(cache = false))
#define __HAL_FLASH_DATA_CACHE_ENABLE() ((void)(cache = true))
typedef int launchcore_storage_status_t;
enum { LAUNCHCORE_STORAGE_OK, LAUNCHCORE_STORAGE_ERR_RANGE };
static struct { uint32_t ECCR; } flash; static struct { uint32_t persistent_data_base, persistent_data_size; } layout = {0x0807F000u, 4096u};
#define FLASH (&flash)
static bool cache = true; static uint32_t unit, bad = UINT32_MAX; static jmp_buf reset; volatile uint32_t g_watchdog_started;
static void NVIC_SystemReset(void) { longjmp(reset, 1); }
static void NMI_Handler(void);
/* The barrier after each word is where a pending NMI is taken. */
static void barrier(void) { assert(!cache); if (unit++ == bad) { FLASH->ECCR |= FLASH_ECCR_ECCD; NMI_Handler(); } }
#define __DSB() barrier()
#define __ISB() ((void)0)
PRODUCTION
int main(void)
{
    uint8_t *m = mmap((void *)0x0807F000, 4096, PROT_READ | PROT_WRITE, MAP_PRIVATE | MAP_ANONYMOUS | MAP_FIXED_NOREPLACE, -1, 0);
    assert(m == (uint8_t *)0x0807F000);
    for (int i = 0; i < 4096; i++) m[i] = (uint8_t)(i * 7 + 1);
    for (uint32_t at = 0; at < 40; at += 4) for (uint32_t n = 1; n <= 64; n++) for (uint32_t b = 0; b <= 9; b++) {
        uint8_t got[64]; unit = 0; bad = b == 9 ? UINT32_MAX : b;
        assert(storage_read(0x0807F000u + at, got, n) == LAUNCHCORE_STORAGE_OK && cache);
        for (uint32_t i = 0; i < n; i++) assert(got[i] == ((at + i) / 8U - at / 8U == bad ? 0 : m[at + i])); /* only that word is lost */
    }
    /* Any other NMI, also an ECC fault outside a store read: reset, at the latest by the running watchdog. */
    FLASH->ECCR = 0U; if (!setjmp(reset)) { NMI_Handler(); assert(0); }
    FLASH->ECCR = FLASH_ECCR_ECCD; if (!setjmp(reset)) { NMI_Handler(); assert(0); }
    return 0;
}
'''


def run(test, sources, flags, *files):
    with tempfile.TemporaryDirectory(prefix='store-power-loss-') as directory:
        source, exe = Path(directory) / 'test.c', Path(directory) / 'test'
        source.write_text(sources)
        subprocess.run(['cc', '-std=gnu11', '-O2', '-Wall', '-Wno-unused', *flags, str(source), *map(str, files), '-o', str(exe)], check=True)
        result = subprocess.run([str(exe)], capture_output=True, text=True, timeout=300)
        test.assertEqual(result.returncode, 0, result.stdout + result.stderr)


@unittest.skipUnless(shutil.which('cc'), 'native C compiler unavailable')
class StorePowerLossTests(unittest.TestCase):
    def test_every_cut_keeps_the_older_values(self):
        lc = launchcore_source() / 'bootloader'
        self.assertEqual(board_value('PERSIST_SIZE'), 4096)
        with tempfile.TemporaryDirectory(prefix='store-stubs-') as stubs:
            Path(stubs, 'main.h').write_text('#pragma once\n#include <stdint.h>\nstatic inline uint32_t __get_IPSR(void){return 0U;}\n')
            Path(stubs, 'tx_api.h').write_text('''#pragma once
typedef unsigned UINT; typedef struct {int x;} TX_MUTEX; typedef struct {int x;} TX_THREAD;
enum {TX_SUCCESS=0,TX_NOT_AVAILABLE=0x1D,TX_WAIT_ABORTED=0x1A,TX_CALLER_ERROR=0x13,TX_INHERIT=1,TX_NO_WAIT=0};
#define TX_WAIT_FOREVER 0xFFFFFFFFU
#define TX_NULL ((TX_THREAD*)0)
static inline TX_THREAD*tx_thread_identify(void){return TX_NULL;}
static inline UINT tx_mutex_create(TX_MUTEX*m,const char*n,UINT i){(void)m;(void)n;(void)i;return 0;}
static inline UINT tx_mutex_get(TX_MUTEX*m,UINT w){(void)m;(void)w;return 0;}
static inline UINT tx_mutex_put(TX_MUTEX*m){(void)m;return 0;}
''')
            production = (ROOT / 'Core/Src/persistent_store.c').read_text()
            run(self, production + STORE, ['-I', stubs, '-I', str(ROOT / 'Core/Inc'), '-I', str(lc / 'include')],
                ROOT / 'Core/Src/bootstrap_marker.c', ROOT / 'Core/Src/board_recovery_wire.c', lc / 'src/storage.c', lc / 'src/persist.c', lc / 'src/crc32.c')

    def test_a_word_that_fails_its_check_reads_as_damaged(self):
        driver = (ROOT / 'Bootloader/storage_internal_flash.c').read_text()
        handler = (ROOT / 'Core/Src/stm32g4xx_it.c').read_text()
        state = re.search(r'static volatile bool store_read[^\n]*\n', driver).group(0)
        production = '\n'.join([state, *(function(driver, name) for name in ('range_within', 'storage_ecc_fault', 'storage_read')),
                                function(handler, 'NMI_Handler')])
        run(self, ECC.replace('PRODUCTION', production), [])

    def test_the_watchdog_runs_before_the_store_is_read(self):
        source = (ROOT / 'Core/Src/main.c').read_text()
        self.assertLess(source.index('board_watchdog_start();'), source.index('persistent_store_boot_begin();'))


if __name__ == '__main__':
    unittest.main()
