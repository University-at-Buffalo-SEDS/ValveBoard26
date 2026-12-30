"""SEDSnet's zstd compressor stays out of the Valve Board image.

Transmit compression is off (test_payload_compression_disabled.py), so the
application link wraps ZSTD_compress, SEDSnet's one compression call, with a
stub. The stub returns the result ZSTD_compress always gave here (its
workspace malloc failed), so SEDSnet still sends the payload uncompressed.
Decompression is unchanged (and cannot allocate its DCtx on this board
either; see row 848). A post-link check fails the build if any compressor
symbol is still in the ELF.
"""
from pathlib import Path
import importlib.util
import re
import subprocess
import sys
import tempfile
import unittest
from corelib_src import corelib_src

ROOT = Path(__file__).resolve().parents[1]
STUB = ROOT / 'Core/Src/zstd_compress_off.c'


def _checker():
    spec = importlib.util.spec_from_file_location('check_no_zstd_compressor',
                                                  ROOT / 'cmake/check_no_zstd_compressor.py')
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


class ZstdCompressOffTests(unittest.TestCase):
    def test_link_wraps_only_zstd_compress_and_checks_the_elf(self):
        cmake = (ROOT / 'CMakeLists.txt').read_text()
        block = re.search(r'if\(ENABLE_TELEMETRY\)\n(.*?)\nendif\(\)', cmake, re.S)
        self.assertIsNotNone(block)
        body = block.group(1)
        self.assertIn('include(cmake/sedsnet_fetch.cmake)', body)
        self.assertIn('Core/Src/zstd_compress_off.c', body)
        self.assertIn('-Wl,--wrap=ZSTD_compress)', body)
        self.assertEqual(re.findall(r'--wrap=(\w+)', cmake), ['ZSTD_compress'])
        post = re.search(r'add_custom_command\(TARGET \$\{CMAKE_PROJECT_NAME\} POST_BUILD\n(.*?)VERBATIM\)', body, re.S)
        self.assertIsNotNone(post, 'the application link runs the compressor check')
        self.assertIn('cmake/check_no_zstd_compressor.py', post.group(1))
        self.assertIn('$<TARGET_FILE:${CMAKE_PROJECT_NAME}>', post.group(1))
        # Before LaunchCore's POST_BUILD, so a failing check makes no image.
        self.assertLess(cmake.index('check_no_zstd_compressor.py'), cmake.index('include(cmake/launchcore_stm32.cmake)'))

    def test_check_flags_every_compressor_entry_point(self):
        check = _checker()
        nm = '\n'.join([
            '0804a65c T __wrap_ZSTD_compress',
            '0801ccc0 T ZSTD_decompress',
            '08008f38 t ZSTD_decompressMultiFrame.constprop.0',
            '08001000 T ZSTD_compressBound',
            '08001100 T ZSTD_compress',
            '08001200 T ZSTD_compressCCtx',
            '08001300 t ZSTD_compress2',
            '08001400 t ZSTD_compressBlock_fast_extDict_generic.constprop.0',
            '08001500 T ZSTD_compressStream2',
            '08001600 T ZSTD_initStaticCCtx',
            '08001700 T ZSTD_createCCtx_advanced',
            '         U ZSTD_createCCtx',
        ])
        self.assertEqual(check.compressor_symbols(nm), [
            'ZSTD_compress', 'ZSTD_compress2', 'ZSTD_compressBlock_fast_extDict_generic.constprop.0',
            'ZSTD_compressCCtx', 'ZSTD_compressStream2', 'ZSTD_createCCtx_advanced', 'ZSTD_initStaticCCtx'])
        clean = '0804a65c T __wrap_ZSTD_compress\n0801ccc0 T ZSTD_decompress\n08001000 T ZSTD_compressBound'
        self.assertEqual(check.compressor_symbols(clean), [])

    def test_stub_returns_zstd_memory_allocation_error(self):
        source = STUB.read_text()
        self.assertRegex(source, r'size_t __wrap_ZSTD_compress\(void \*dst, size_t dst_capacity, '
                                 r'const void \*src,\s+size_t src_size, int compression_level\)\n\{')
        code = source + r'''
#include <stdio.h>
int main(void)
{
    unsigned char out[8];
    const size_t r = __wrap_ZSTD_compress(out, sizeof out, "abc", 3, 1);
    /* zstd: ZSTD_isError(code) is code > (size_t)-ZSTD_error_maxCode (120);
     * ZSTD_getErrorCode(code) is 0 - code; memory_allocation is 64. */
    printf("%d %u\n", r > (size_t)-120, (unsigned)(0 - r));
    return 0;
}
'''
        with tempfile.TemporaryDirectory() as tmp:
            exe = Path(tmp) / 'stub'
            subprocess.run(['cc', '-std=gnu11', '-Wall', '-Wextra', '-Werror', '-x', 'c', '-', '-o', str(exe)],
                           input=code, text=True, check=True)
            out = subprocess.run([str(exe)], capture_output=True, text=True, check=True).stdout.split()
        self.assertEqual(out, ['1', '64'])

    def test_transmit_compression_stays_disabled(self):
        # telemetry.c calls CoreLib's no-batch tuning with compression off too,
        # which sets payload_compress_threshold = SIZE_MAX.
        source = (ROOT / 'Core/Src/telemetry.c').read_text()
        self.assertIn('seds_core_tuning_no_batch(true)', source)
        self.assertRegex(corelib_src('safety.c').read_text(), r'tuning\.payload_compress_threshold\s*=\s*SIZE_MAX\s*;')


PROGRAM = r'''
#include "sedsnet.h"
#include <stdio.h>
#include <string.h>
static void hex(const uint8_t *p, size_t n) { for (size_t i = 0; i < n; ++i) printf("%02x", p[i]); printf("\n"); }
static int from_hex(const char *s, uint8_t *out) { int n = 0; while (s[0] && s[1] && sscanf(s, "%2hhx", &out[n]) == 1) { ++n; s += 2; } return n; }
int main(int argc, char **argv)
{
    SedsRuntimeTuningConfig tuning;
    if (seds_get_runtime_tuning_config(&tuning) != SEDS_OK) return 2;
    tuning.payload_compress_threshold = 16;           /* try to compress everything */
    if (seds_set_runtime_tuning_config(&tuning) != SEDS_OK) return 3;
    char text[400];
    for (unsigned i = 0; i < sizeof text; ++i) text[i] = "compressible valve board text "[i % 30];
    const uint32_t ep = SEDS_EP_TELEMETRY_ERROR;
    SedsPacketView v = {.ty = SEDS_DT_TELEMETRY_ERROR, .data_size = sizeof text, .sender = "VB", .sender_len = 2,
                        .endpoints = &ep, .num_endpoints = 1, .timestamp = 1234, .payload = (const uint8_t *)text,
                        .payload_len = sizeof text};
    static uint8_t frame[4096];
    if (argc > 1) {                                   /* receive a frame packed elsewhere */
        const int n = from_hex(argv[1], frame);
        SedsOwnedPacket *pkt = seds_pkt_unpack_owned(frame, (size_t)n);
        SedsPacketView got;
        if (!pkt || seds_owned_pkt_view(pkt, &got) != SEDS_OK) { puts("unpack failed"); return 4; }
        printf("RX %d %d\n", (int)got.payload_len, got.payload_len == sizeof text && !memcmp(got.payload, text, sizeof text));
        seds_owned_pkt_free(pkt);
    }
    const int32_t n = seds_pkt_pack(&v, frame, sizeof frame);
    if (n <= 0) return 5;
    printf("TX %d %d ", (int)n, frame[0] & 1);       /* frame flag bit0: payload compressed */
    hex(frame, (size_t)n);
    return 0;
}
'''


class WrappedCompressRoundTripTests(unittest.TestCase):
    """Against the native SDK: with ZSTD_compress wrapped as on the board, a
    payload that would compress goes out uncompressed, and compressed frames
    from other nodes still unpack."""

    def test_wrapped_link_packs_uncompressed_and_still_unpacks(self):
        if sys.platform == 'darwin':
            self.skipTest('ld64 has no --wrap; the board links ZSTD_compress through GNU ld --wrap, '
                          'which this test reproduces')
        sys.path.insert(0, str(ROOT / 'tests'))
        from native_sdk import prepare_native_sdk
        sdk = prepare_native_sdk(ROOT)
        with tempfile.TemporaryDirectory() as tmp:
            src = Path(tmp) / 'p.c'
            src.write_text(PROGRAM)
            base = ['cc', '-std=c11', '-O1', '-Wall', '-Wextra', '-Werror', '-I' + str(Path(sdk['header']).parent)]
            libs = [sdk['archive'], '-lpthread', '-lm', '-ldl']
            peer, vb = Path(tmp) / 'peer', Path(tmp) / 'vb'
            subprocess.run(base + [str(src)] + libs + ['-o', str(peer)], check=True)
            subprocess.run(base + [str(src), str(STUB)] + libs + ['-Wl,--wrap=ZSTD_compress', '-o', str(vb)],
                           check=True)
            tx = subprocess.run([str(peer)], capture_output=True, text=True, check=True).stdout.split()
            self.assertEqual(tx[2], '1', 'the unwrapped peer compresses this payload')
            out = subprocess.run([str(vb), tx[3]], capture_output=True, text=True, check=True).stdout.splitlines()
            self.assertEqual(out[0], 'RX 400 1', 'the wrapped link decompresses it')
            own = out[1].split()
            self.assertEqual(own[2], '0', 'the wrapped link packs it uncompressed')
            back = subprocess.run([str(peer), own[3]], capture_output=True, text=True, check=True).stdout.splitlines()
            self.assertEqual(back[0], 'RX 400 1', 'and the peer reads that')


if __name__ == '__main__':
    unittest.main()
