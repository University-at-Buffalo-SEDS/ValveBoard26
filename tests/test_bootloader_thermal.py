"""Bootloader thermal protection wiring (LaunchCore docs/thermal.md, STM32G4
driver): owner's limits, power-down on, no clock step, the governor run from
the watchdog feed, and the ADC returned to reset state before the jump."""
from pathlib import Path
import re
import unittest

ROOT = Path(__file__).resolve().parents[1]
BOOTLOADER_CMAKE = ROOT / "cmake/launchcore_stm32.cmake"


def defines(text):
    return dict(re.findall(r"^#define\s+(LAUNCHCORE_THERMAL\w*)\s+(\S+)", text, re.M))


class BootloaderThermalTests(unittest.TestCase):
    def test_owner_limits_and_power_down(self):
        config = defines((ROOT / "Bootloader/launchcore_config.h").read_text())
        self.assertEqual(config["LAUNCHCORE_THERMAL"], "1")
        self.assertEqual(config["LAUNCHCORE_THERMAL_POWER_DOWN"], "1")
        # Pause steps only: HCLK also clocks the UART/FDCAN.
        self.assertEqual(config["LAUNCHCORE_THERMAL_CLOCK_STEPS"], "1u")
        self.assertEqual(config["LAUNCHCORE_THERMAL_HOT_DC"], "900")
        self.assertEqual(config["LAUNCHCORE_THERMAL_LIMIT_DC"], "1000")
        self.assertEqual(config["LAUNCHCORE_THERMAL_COOL_DC"], "850")
        self.assertEqual(config["LAUNCHCORE_THERMAL_CRITICAL_DC"], "1150")
        self.assertEqual(config["LAUNCHCORE_THERMAL_RESTART_DC"], "1050")

    def test_bootloader_builds_the_thermal_sources(self):
        cmake = BOOTLOADER_CMAKE.read_text()
        target = cmake[cmake.index("add_executable(${LAUNCHCORE_BOOTLOADER_TARGET}"):]
        sources = target[:target.index("\n)")]
        self.assertIn("bootloader/src/thermal.c", sources)
        self.assertIn("bootloader/src/thermal_boot.c", sources)
        self.assertIn("${_launchcore_g4_thermal_source}", sources)
        self.assertIn("bootloader/drivers/stm32g4/stm32g4_thermal.c", cmake)
        definitions = target[target.index("target_compile_definitions(${LAUNCHCORE_BOOTLOADER_TARGET}"):]
        definitions = definitions[:definitions.index("\n)")]
        self.assertIn('LAUNCHCORE_CONFIG_FILE="launchcore_config.h"', definitions)
        self.assertIn("LAUNCHCORE_STM32G4_HW=1", definitions)

    def test_platform_hooks(self):
        src = (ROOT / "Bootloader/platform.c").read_text()
        for hook, driver in [
            ("platform_thermal_read_dc", "launchcore_stm32g4_adc_read_dc()"),
            ("platform_thermal_power_down", "launchcore_stm32g4_thermal_power_down()"),
            ("platform_thermal_take_shutdown_marker", "launchcore_stm32g4_take_thermal_marker()"),
        ]:
            self.assertRegex(src, hook + r"\(void\)\s*\{\s*return\s+" + re.escape(driver) + "|" +
                             hook + r"\(void\)\s*\{\s*" + re.escape(driver))
        self.assertIn("void platform_thermal_set_clock_step(uint8_t clock_step) { (void)clock_step; }", src)
        # The DWT stops in WFI: the millisecond clock adds the time slept.
        self.assertRegex(src, r"launchcore_stm32g4_pause_ms\(ms, feed_iwdg\);\s*s_thermal_slept_ms \+= ms;")
        self.assertRegex(src, r"launchcore_dwt_millis\(SystemCoreClock\) \+ s_thermal_slept_ms")
        feed = src[src.index("void platform_feed_watchdog(void)"):]
        self.assertIn("launchcore_thermal_boot_poll();", feed[:feed.index("}")])
        deinit = src[src.index("void platform_deinit_before_jump(void)"):]
        self.assertIn("launchcore_stm32g4_adc_stop();", deinit[:deinit.index("\n}")])
        # Power-down is always allowed on this board: no override of the weak hook.
        self.assertNotIn("platform_thermal_may_power_down", src)


if __name__ == "__main__":
    unittest.main()
