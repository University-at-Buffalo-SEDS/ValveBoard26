import pathlib
import subprocess
import tempfile
import unittest

ROOT = pathlib.Path(__file__).resolve().parents[1]
FIXTURES = ROOT / "tests/fixtures/launch_exchange"


class LaunchExchangeTests(unittest.TestCase):
    """The decisions alone, without board code: single cases, then random launches."""

    def run_program(self, name, *args):
        with tempfile.TemporaryDirectory() as folder:
            program = pathlib.Path(folder) / name
            subprocess.run(
                ["cc", "-std=gnu11", "-O2", "-Wall", "-Wextra", "-Werror", "-Wno-misleading-indentation",
                 "-fsanitize=address,undefined", f"-I{ROOT / 'Core/Inc'}", str(FIXTURES / f"{name}.c"),
                 str(ROOT / "Core/Src/launch_exchange.c"), "-lm", "-o", str(program)],
                check=True)
            result = subprocess.run([str(program), *args], capture_output=True, text=True, timeout=300)
        self.assertEqual(result.returncode, 0, result.stdout + result.stderr)
        return result.stdout

    def test_single_cases(self):
        self.assertIn("0 failed", self.run_program("cases"))

    def test_slow_answers(self):
        """Up to 200 ms from a message to its answer cost no launch; a link always slower than
        LX_CLOCK_LIMIT_MS plus the clocks is denied. The igniter comes at most LX_CLOCK_LIMIT_MS late
        and leads Pilot by 5 s, longer by at most LX_CLOCK_LIMIT_MS, plus the oscillator error."""
        self.run_program("answer")

    def test_random_launches(self):
        """Loss, delay, cuts, restarts, aborts, igniter by hand, control tasks standing still."""
        self.assertIn("no fault: 500 launches, both 500", self.run_program("model", "500", "1"))
        # This seed found a lead of 4.84 s: COMMAND copies moved AB's igniter after its sequence was staged.
        self.assertIn("no fault: 3000 launches, both 3000", self.run_program("model", "3000", "5"))


if __name__ == "__main__":
    unittest.main()
