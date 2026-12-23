"""board_text (Core/Src/board_text.c) writes exactly what snprintf wrote."""
import re
import shutil
import subprocess
import tempfile
import unittest
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]

HARNESS = r'''
#include "board_text.h"
#include <assert.h>
#include <limits.h>
#include <stdio.h>
#include <string.h>

static const char *const words[] = {"", "-", "Valve Board", "unreadable",
    "not in Startup or Idle, or Abort latched"};
static const long longs[] = {0, 1, -1, 9, -9, 10, -10, 99, -99, 100, -100, 12345, -12345,
    2147483647L, -2147483647L - 1L};

/* Every buffer size from 0 to past the full text, as snprintf truncates. */
#define SAME(fmt, ...) do { \
    char want[160], got[160]; \
    int full = snprintf(want, sizeof want, fmt, __VA_ARGS__); \
    assert(full >= 0 && (size_t)full < sizeof want); \
    for (size_t size = 0; size <= (size_t)full + 2u; ++size) { \
        memset(want, 'x', sizeof want); memset(got, 'x', sizeof got); \
        int n = snprintf(want, size, fmt, __VA_ARGS__); \
        board_text_t t; board_text_begin(&t, got, size); BUILD; \
        assert(memcmp(want, got, sizeof want) == 0); \
        assert(t.at == (size == 0u ? 0u : ((size_t)n < size ? (size_t)n : size - 1u))); \
    } \
} while (0)

int main(void) {
    for (size_t i = 0; i < sizeof words / sizeof words[0]; ++i) {
#define BUILD board_text_put(&t, "A "); board_text_put(&t, words[i]); board_text_put(&t, ": x")
        SAME("A %s: x", words[i]);
#undef BUILD
    }
    for (size_t i = 0; i < sizeof longs / sizeof longs[0]; ++i) {
        const long v = longs[i];
#define BUILD board_text_put_signed(&t, v)
        SAME("%ld", v);
#undef BUILD
        const unsigned long u = (unsigned long)(v < 0 ? -(v + 1) : v);
#define BUILD board_text_put_unsigned(&t, u, 0u)
        SAME("%lu", u);
#undef BUILD
#define BUILD board_text_put_unsigned(&t, u, 2u)
        SAME("%02lu", u);
#undef BUILD
    }
    /* The Valve current-zero text (valve_sensors.c report_zero_result). */
    for (long micro = -120000; micro <= 120000; micro += 7919) {
        for (long vbatt = -250; vbatt <= 1700; vbatt += 37) {
#define BUILD board_text_put(&t, "Valve Board current zero "); board_text_put(&t, "captured: "); \
    board_text_put_signed(&t, micro); board_text_put(&t, " uV at VBATT "); \
    board_text_put_signed(&t, vbatt / 100L); board_text_put(&t, "."); \
    board_text_put_unsigned(&t, (unsigned long)((vbatt < 0 ? -vbatt : vbatt) % 100L), 2u); \
    board_text_put(&t, " V")
            SAME("Valve Board current zero captured: %ld uV at VBATT %ld.%02ld V",
                 micro, vbatt / 100L, (vbatt < 0 ? -vbatt : vbatt) % 100L);
#undef BUILD
        }
    }
    /* The boot-info temperature (board_boot_info.c format_dc). */
    for (int value = -32767; value <= 32767; value += 13) {
        const int magnitude = value < 0 ? -value : value;
#define BUILD board_text_put(&t, value < 0 ? "-" : ""); \
    board_text_put_unsigned(&t, (unsigned)(magnitude / 10), 0u); board_text_put(&t, "."); \
    board_text_put_unsigned(&t, (unsigned)(magnitude % 10), 0u); board_text_put(&t, " C")
        SAME("%s%d.%d C", value < 0 ? "-" : "", magnitude / 10, magnitude % 10);
#undef BUILD
    }
    puts("board text ok");
    return 0;
}
'''


class BoardText(unittest.TestCase):
    def test_matches_snprintf(self):
        compiler = shutil.which("cc") or shutil.which("gcc") or shutil.which("clang")
        if compiler is None:
            self.skipTest("no host C compiler")
        with tempfile.TemporaryDirectory(prefix="board-text-") as directory:
            work = Path(directory)
            (work / "harness.c").write_text(HARNESS)
            exe = work / "harness"
            subprocess.run([compiler, "-std=c11", "-Wall", "-Wextra", "-Werror", "-Wno-format-truncation",
                            "-fsanitize=address,undefined", "-fno-sanitize-recover=all",
                            "-I", str(ROOT / "Core/Inc"), str(work / "harness.c"),
                            str(ROOT / "Core/Src/board_text.c"), "-o", str(exe)], check=True)
            result = subprocess.run([str(exe)], capture_output=True, text=True, timeout=60)
            self.assertEqual(result.returncode, 0, result.stderr)
            self.assertIn("board text ok", result.stdout)

    def test_firmware_sources_format_without_snprintf(self):
        """Keep newlib's printf engine out of the image: no other source formats text with it."""
        users = []
        for path in sorted((ROOT / "Core/Src").rglob("*.c")):
            code = re.sub(r"/\*.*?\*/|//[^\n]*", "", path.read_text(), flags=re.S)
            if re.search(r"\b(?:v?s?n?printf|sprintf)\s*\(", code):
                users.append(path.name)
        # Console printf, which release builds discard (release_no_printf.h), and
        # telemetry.c's log_error/die formatting, which release firmware never calls.
        self.assertEqual(users, ["telemetry.c", "telemetry_hooks.c"])

if __name__ == "__main__":
    unittest.main()
