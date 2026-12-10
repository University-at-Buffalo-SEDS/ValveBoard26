"""Check the release console sink and the arguments at its call sites."""
import re
import subprocess
import tempfile
import unittest
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
# Pure pointer arithmetic in tlsf.c.
PURE = {"sizeof", "block_from_ptr"}


def blank(source):
    """Comments and text out, positions of everything else kept."""
    return re.sub(r'/\*.*?\*/|//[^\n]*|"(?:\\.|[^"\\\n])*"|\'(?:\\.|[^\'\\\n])+\'',
                  lambda m: re.sub(r"[^\n]", " ", m.group()), source, flags=re.S)


def calls(source):
    code = blank(source)
    for match in re.finditer(r"(?<![\w.>])printf\s*\(", code):
        start, depth = match.end(), 1
        end = start
        while depth:
            depth += {"(": 1, ")": -1}.get(code[end], 0)
            end += 1
        yield source.count("\n", 0, start) + 1, code[start:end - 1]


def acts(arguments):
    """What in these arguments could change something: an assignment, ++, -- or a call."""
    found = re.findall(r"\+\+|--|(?<![=!<>])=(?!=)|<<=|>>=|\(\s*\*\s*\w+\s*\)\s*\(", arguments)
    return found + [n for n in re.findall(r"([A-Za-z_]\w*)\s*\(", arguments) if n not in PURE]


class ReleaseNoPrintf(unittest.TestCase):
    def test_console_sink_preserves_evaluation_and_buffer_formatting(self):
        program = r'''
#include <stdarg.h>
#include <stdio.h>

static int format(char *out, size_t size, const char *fmt, ...) {
    va_list args;
    va_start(args, fmt);
    int used = vsnprintf(out, size, fmt, args);
    va_end(args);
    return used;
}

int main(void) {
    int count = 0;
    char text[80];
    char truncated[6];
    printf("event %d\r\n", ++count);
    int used = format(text, sizeof text, "%.*s %ld %u %x %p",
                      3, "abcdef", -123L, 21U, 255U, (void *)0);
    int needed = snprintf(truncated, sizeof truncated, "%s", text);
    fprintf(stderr, "%d %s/%d %s/%d\n", count, text, used, truncated, needed);
    return 0;
}
'''
        with tempfile.TemporaryDirectory() as temp:
            baseline, release = [], []
            for header, results in (([], baseline), (["-include", str(ROOT / "Core/Inc/release_no_printf.h")], release)):
                exe = Path(temp) / "console"
                subprocess.run(["cc", "-std=c11", "-Wformat=2", "-Werror=format",
                                "-O2", *header, "-x", "c", "-", "-o", exe],
                               input=program, text=True, check=True)
                run = subprocess.run([exe], capture_output=True, check=True)
                results.extend((run.stdout, run.stderr))
        self.assertEqual(baseline[0], b"event 1\r\n")
        self.assertEqual(release[0], b"")
        self.assertEqual(release[1], baseline[1])

    def test_no_argument_does_anything(self):
        seen, bad = 0, []
        for folder in ("Core/Src", "third_party/tlsf"):
            for path in sorted((ROOT / folder).rglob("*.c")):
                for line, arguments in calls(path.read_text(errors="replace")):
                    seen += 1
                    if acts(arguments):
                        bad.append(f"{path.relative_to(ROOT)}:{line}: {acts(arguments)}")
        self.assertGreater(seen, 5)
        self.assertEqual(bad, [])

    def test_the_check_notices(self):
        for code in ('printf("%d", i++);', 'printf("%d", next());', 'printf("%d", a = 3);', 'printf("%d",\n (int)read(x));',
                     'printf("%d", (int)--n);', 'printf("%d", x <<= 1);', 'printf("%d", p->f(1));', 'printf("%d", (*f)(1));'):
            self.assertTrue(all(acts(a) for _, a in calls(code)) and list(calls(code)), code)
        for code in ('printf("a=b()++ %ld", (long)result);', 'printf("%d", a == b);', 'printf("%.*s", (int)len, str);', 'printf("%u", (unsigned int)size);'):
            self.assertFalse([x for _, a in calls(code) for x in acts(a)], code)

    def test_only_the_release_uses_it(self):
        cmake = (ROOT / "CMakeLists.txt").read_text()
        lines = [l for l in cmake.splitlines() if "release_no_printf.h" in l]
        self.assertEqual(len(lines), 1)
        self.assertIn("$<CONFIG:Release>", lines[0])


if __name__ == "__main__":
    unittest.main()
