"""ABORT text cap: every ABORT this board sends carries at most
TELEMETRY_ABORT_TEXT_MAX (96) bytes, the station's MAX_ABORT_PAYLOAD_BYTES,
so a copy the station relays always fits one 192 B radio frame and is never
chunked. Longer text is cut on a UTF-8 character boundary."""
from pathlib import Path
import re, subprocess, tempfile, unittest

ROOT = Path(__file__).resolve().parents[1]
CAP = 96


class AbortTextCapTests(unittest.TestCase):
    def test_header_matches_the_station_cap(self):
        header = (ROOT / 'Core/Inc/telemetry.h').read_text()
        self.assertRegex(header, r'#define TELEMETRY_ABORT_TEXT_MAX\s+96U')

    def test_broadcast_cuts_long_text_on_a_char_boundary(self):
        source = (ROOT / 'Core/Src/telemetry.c').read_text()
        broadcast = re.search(
            r'SedsResult telemetry_broadcast_abort\(const char \*reason\)\s*\{.*?\n\}', source, re.S
        ).group()
        program = r'''
#include <assert.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>
typedef int SedsResult;
typedef uint32_t SedsDataType;
#define SEDS_OK 0
#define SEDS_DT_ABORT 9U
#ifndef TELEMETRY_ABORT_TEXT_MAX
#define TELEMETRY_ABORT_TEXT_MAX 96U
#endif
static uint8_t g_abort_broadcast_sent;
static char sent[1024];
static SedsResult log_telemetry_string_asynchronous(SedsDataType type, const char *text)
{ assert(type == SEDS_DT_ABORT); assert(strlen(text) < sizeof sent); strcpy(sent, text); return SEDS_OK; }
''' + broadcast + r'''
static void check(const char *text, const char *expected)
{
  g_abort_broadcast_sent = 0U; sent[0] = '\0';
  assert(telemetry_broadcast_abort(text) == SEDS_OK);
  if (strcmp(sent, expected) != 0) { fprintf(stderr, "sent %zu B: %s\n", strlen(sent), sent); assert(0); }
}
int main(void)
{
  char exact[97], longer[300], expected[97], utf8[300], utf8_expected[97];
  memset(exact, 'x', 96); exact[96] = '\0';
  check("Valve board abort command", "Valve board abort command");
  check(exact, exact);
  memset(longer, 'y', 299); longer[299] = '\0';
  memset(expected, 'y', 96); expected[96] = '\0';
  check(longer, expected);
  /* 95 ASCII bytes then two-byte characters: the 96th byte starts one, so
   * the cut steps back to 95. */
  memset(utf8, 'z', 95); size_t n = 95;
  while (n + 2 < sizeof utf8) { utf8[n++] = (char)0xC3; utf8[n++] = (char)0x85; }
  utf8[n] = '\0';
  memset(utf8_expected, 'z', 95); utf8_expected[95] = '\0';
  check(utf8, utf8_expected);
  /* NULL keeps the default text. */
  g_abort_broadcast_sent = 0U;
  assert(telemetry_broadcast_abort(NULL) == SEDS_OK && strcmp(sent, "Valve board abort") == 0);
  return 0;
}
'''
        with tempfile.TemporaryDirectory(prefix='abort-text-cap-') as temp:
            p = Path(temp)
            (p / 'test.c').write_text(program)
            exe = p / 'test'
            subprocess.run(['cc', '-std=c11', '-Wall', '-Wextra', '-Werror', '-fsanitize=address,undefined',
                            str(p / 'test.c'), '-o', str(exe)], check=True)
            subprocess.run([str(exe)], check=True)

    def test_automatic_report_buffer_fits_the_cap(self):
        source = (ROOT / 'Core/Src/telemetry_thread.c').read_text()
        self.assertRegex(source, r'_Static_assert\(sizeof\("SEDS_AUTO_ABORT_V1:"\) \+ sizeof\("initial heartbeat missing"\) - 2U <= TELEMETRY_ABORT_TEXT_MAX')
        self.assertIn('char report[sizeof(prefix) + sizeof("initial heartbeat missing") - 1U];', source)
        # The longest exact automatic text today is 44 bytes.
        longest = max(len('SEDS_AUTO_ABORT_V1:' + r) for r in re.findall(r'reason = "([^"]+)"', source))
        self.assertLessEqual(longest, CAP)


if __name__ == '__main__':
    unittest.main()
