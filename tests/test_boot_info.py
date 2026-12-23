"""Boot-info handoff (LaunchCore docs/boot_info.md, version 1.1).

The bootloader writes the block into the first 128 bytes of SRAM just before
the jump; both linker scripts keep everything else out of them, and the
application reads it once in main() with LaunchCore's reader. The thermal
report is information only: one WARNING text after a thermal power-down or a
hot chip, nothing that drives outputs, launch, abort, link loss or the
watchdog. The C harness runs the real board module over LaunchCore's reader.
"""
import re
import shutil
import subprocess
import tempfile
import unittest
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
BOOT_SCRIPT = ROOT / "Bootloader/linker_bootloader.ld"
APP_SCRIPT = ROOT / "STM32G491XX_FLASH.ld"
LAUNCHCORE_CMAKE = ROOT / "cmake/launchcore_stm32.cmake"
BOOT_INFO_BASE = 0x20000000
BOOT_INFO_SIZE = 128
SRAM_SIZE = 112 * 1024


def launchcore_source():
    from native_sdk import configured_dependency_source
    return configured_dependency_source(ROOT, "sedslaunchcore", "SDK_FREE_LAUNCHCORE_SOURCE")


def size_value(text):
    total = 0
    tokens = re.split(r"\s*([+-])\s*", text.strip())
    sign = 1
    for token in tokens:
        if token == "+":
            sign = 1
        elif token == "-":
            sign = -1
        else:
            match = re.fullmatch(r"(0x[0-9A-Fa-f]+|\d+)([KM]?)", token)
            value = int(match.group(1), 0) * {"": 1, "K": 1024, "M": 1 << 20}[match.group(2)]
            total += sign * value
    return total


def memory_regions(script):
    block = re.search(r"MEMORY\s*\{(.*?)\}", script, re.S).group(1)
    regions = {}
    for name, origin, length in re.findall(
            r"(\w+)\s*\([rwx]+\)\s*:\s*ORIGIN\s*=\s*(0x[0-9A-Fa-f]+)\s*,\s*LENGTH\s*=\s*([^\n]+)", block):
        regions[name] = (int(origin, 16), size_value(length))
    return regions


def boot_info_section(script):
    return re.search(r"\.launchcore_boot_info\s*\(NOLOAD\)\s*:\s*\{(.*?)\}\s*>\s*(\w+)", script, re.S)


class BootInfoConfigTests(unittest.TestCase):
    def test_bootloader_publishes_the_thermal_block(self):
        config = (ROOT / "Bootloader/launchcore_config.h").read_text()
        self.assertRegex(config, r"(?m)^#define LAUNCHCORE_BOOT_INFO_ENABLE 1$")
        self.assertRegex(config, r"(?m)^#define LAUNCHCORE_BOOT_INFO_THERMAL_FIELDS 1$")
        # The linker symbol places it; no second, fixed address to keep in step.
        self.assertNotIn("LAUNCHCORE_BOOT_INFO_ADDR", config)
        self.assertNotIn("LAUNCHCORE_BOOT_INFO_REGION_SIZE", config)  # LaunchCore's 128

    def test_bootloader_compiles_the_writer_and_the_application_the_reader(self):
        cmake = LAUNCHCORE_CMAKE.read_text()
        target = cmake[cmake.index("add_executable(${LAUNCHCORE_BOOTLOADER_TARGET}"):]
        self.assertIn("bootloader/src/boot_info.c", target[:target.index("\n)")])
        app = cmake[cmake.index("if(DEFINED LAUNCHCORE_DELTA_SIZE)"):cmake.index("set(_launchcore_core_sources")]
        self.assertIn("update_lib/src/boot_info_read.c", app)
        self.assertIn("${LAUNCHCORE_CRC32_SOFTWARE_SOURCE}", app)
        board = (ROOT / "CMakeLists.txt").read_text()
        self.assertIn("Core/Src/board_boot_info.c", board)
        line = next(l for l in board.splitlines() if "Core/Src/board_boot_info.c" in l)
        self.assertNotIn("ENABLE_TELEMETRY", line)  # read in every build


class BootInfoReservationTests(unittest.TestCase):
    def check_script(self, path, ram_name):
        script = path.read_text()
        regions = memory_regions(script)
        self.assertEqual(regions["LAUNCHCORE_BOOT_INFO"], (BOOT_INFO_BASE, BOOT_INFO_SIZE))
        ram_origin, ram_length = regions[ram_name]
        # RAM starts right after the block and still ends at the top of SRAM,
        # so the stack (_estack) stays where it was.
        self.assertEqual(ram_origin, BOOT_INFO_BASE + BOOT_INFO_SIZE)
        self.assertEqual(ram_origin + ram_length, BOOT_INFO_BASE + SRAM_SIZE)
        self.assertRegex(script, r"_estack\s*=\s*ORIGIN\(" + ram_name + r"\)\s*\+\s*LENGTH\(" + ram_name + r"\)")
        section = boot_info_section(script)
        self.assertIsNotNone(section, path.name)
        self.assertEqual(section.group(2), "LAUNCHCORE_BOOT_INFO")
        self.assertIn("__launchcore_boot_info_start = .;", section.group(1))
        self.assertRegex(section.group(1), r"\.\s*=\s*\.\s*\+\s*128;")
        # Nothing else goes into the block's region.
        self.assertEqual(len(re.findall(r">\s*LAUNCHCORE_BOOT_INFO\b", script)), 1)
        return script

    def test_application_script_reserves_the_block(self):
        self.check_script(APP_SCRIPT, "RAM")

    def test_bootloader_script_keeps_its_data_and_stack_out_of_the_block(self):
        script = self.check_script(BOOT_SCRIPT, "RAM")
        # .data, .bss and the stack reservation all live in RAM, after the block.
        for section in (".data", ".bss", "._user_heap_stack"):
            body = script[script.index("  " + section):]
            self.assertRegex(body[:body.index("}") + 40], r"}\s*>\s*RAM\b", section)

    def test_startup_touches_only_data_and_bss(self):
        startup = (ROOT / "startup_stm32g491xx.s").read_text()
        # Reset_Handler copies _sdata.._edata and zeroes _sbss.._ebss; nothing
        # else in RAM. The block is outside both (its own region).
        self.assertEqual(sorted(set(re.findall(r"ldr\s+r\d,\s*=(_\w+)", startup))),
                         ["_ebss", "_edata", "_estack", "_sbss", "_sdata", "_sidata"])

    def test_bootloader_layout_keeps_its_sram_and_stack_check(self):
        board = (ROOT / "Bootloader/board_config.h").read_text()
        self.assertIn("#define LAUNCHCORE_INTERNAL_SRAM_BASE 0x20000000u", board)
        self.assertIn("#define LAUNCHCORE_INTERNAL_SRAM_SIZE (112u * 1024u)", board)


class BootInfoApplicationTests(unittest.TestCase):
    def test_main_reads_it_first_and_the_network_thread_reports_it_once(self):
        main = (ROOT / "Core/Src/main.c").read_text()
        body = main[main.index("int main(void)"):]
        self.assertLess(body.index("board_boot_info_capture();"), body.index("HAL_Init();"))
        telemetry = (ROOT / "Core/Src/telemetry_thread.c").read_text()
        loop = telemetry[telemetry.index("void telemetry_thread_entry(ULONG initial_input)"):]
        self.assertIn("telemetry_report_boot_info();", loop[:loop.index("tx_thread_sleep(1);")])
        report = telemetry[telemetry.index("static void telemetry_report_boot_info(void)"):]
        report = report[:report.index("\n}\n")]
        self.assertEqual(report.count("log_telemetry_string_asynchronous(SEDS_DT_WARNING"), 1)
        self.assertIn('"Valve Board"', report)
        self.assertIn("TX_TIMER_TICKS_PER_SECOND", report)
        for forbidden in ("thread_comm", "valve", "abort", "launch", "watchdog", "tx_thread_sleep"):
            self.assertNotIn(forbidden, report.lower().replace("valve board", ""), forbidden)

    def test_module_is_information_only(self):
        source = (ROOT / "Core/Src/board_boot_info.c").read_text()
        includes = re.findall(r'#include\s+[<"]([^>"]+)[>"]', source)
        self.assertEqual(includes, ["board_boot_info.h", "launchcore/boot_info.h",
                                    "launchcore/thermal.h", "board_text.h", "string.h"])
        self.assertNotRegex(source, r"HAL_|tx_|GPIO|TIM|IWDG")
        uses = [path.name for path in (ROOT / "Core/Src").glob("*.c")
                if "board_boot_info" in path.read_text()]
        self.assertEqual(sorted(uses), ["board_boot_info.c", "main.c", "telemetry_thread.c"])


HARNESS = r'''
#include "board_boot_info.h"
#include "launchcore/boot_info.h"
#include "launchcore/thermal.h"
#include <assert.h>
#include <stdio.h>
#include <string.h>

uint8_t __launchcore_boot_info_start[128];

static size_t block(uint8_t *dst, uint16_t size, uint8_t flags, int16_t temp, int16_t max,
                    uint8_t step, uint8_t steps)
{
    launchcore_boot_info_t info;
    memset(&info, 0, sizeof info);
    info.magic = LAUNCHCORE_BOOT_INFO_MAGIC;
    info.version_major = 1u;
    info.version_minor = size >= LAUNCHCORE_BOOT_INFO_SIZE_V1_1 ? 1u : 0u;
    info.size = size;
    info.bootloader_version = 0x00030500u;
    info.reset_reason = 0x0C000000u;
    info.thermal_temp_dc = temp;
    info.thermal_max_dc = max;
    info.thermal_step = step;
    info.thermal_steps = steps;
    info.thermal_flags = flags;
    memset(dst, 0xA5, 128);
    memcpy(dst, &info, size);
    const uint32_t crc = launchcore_boot_info_crc(dst, size);
    memcpy(dst + 8, &crc, 4);
    return size;
}

int main(void)
{
    uint8_t ram[128];
    board_boot_info_t info;
    char text[BOARD_BOOT_INFO_TEXT_MAX];

    /* Cold RAM (or a debugger load): nothing known, no warning. */
    memset(ram, 0, sizeof ram);
    board_boot_info_parse(ram, sizeof ram, &info);
    assert(info.valid == 0u && info.status == LAUNCHCORE_BOOT_INFO_ERR_MAGIC);
    assert(info.temp_dc == INT16_MIN && info.max_dc == INT16_MIN && info.thermal_flags == 0u);
    assert(!board_boot_info_warning_due(&info) && !board_boot_info_warning_due(NULL));
    assert(board_boot_info_format_warning(&info, "Valve Board", text, sizeof text) == 0u && text[0] == '\0');

    /* Restart after a thermal power-down. */
    block(ram, 104, LAUNCHCORE_THERMAL_FLAG_ACTIVE | LAUNCHCORE_THERMAL_FLAG_AFTER_SHUTDOWN, 964, 1012, 0, 4);
    board_boot_info_parse(ram, sizeof ram, &info);
    assert(info.valid == (BOARD_BOOT_INFO_VALID | BOARD_BOOT_INFO_THERMAL));
    assert(info.temp_dc == 964 && info.max_dc == 1012 && info.thermal_steps == 4u);
    assert(info.bootloader_version == 0x00030500u && info.reset_reason == 0x0C000000u);
    assert(board_boot_info_warning_due(&info));
    size_t n = board_boot_info_format_warning(&info, "Valve Board", text, sizeof text);
    assert(n == strlen(text));
    assert(strcmp(text, "Valve Board restarted after a thermal power-down: bootloader saw 96.4 C, "
                        "hottest 101.2 C, slow-down step 0 of 4") == 0);

    /* Hot in the bootloader (at or above its slow-down point). */
    block(ram, 104, LAUNCHCORE_THERMAL_FLAG_ACTIVE | LAUNCHCORE_THERMAL_FLAG_SLOWED | LAUNCHCORE_THERMAL_FLAG_HOT,
          812, 830, 2, 4);
    board_boot_info_parse(ram, sizeof ram, &info);
    assert(board_boot_info_warning_due(&info));
    board_boot_info_format_warning(&info, "Valve Board", text, sizeof text);
    assert(strcmp(text, "Valve Board was hot in its bootloader: bootloader saw 81.2 C, hottest 83.0 C, "
                        "slow-down step 2 of 4") == 0);

    /* Slowed earlier but cool at the end, or a cool boot: no warning. */
    block(ram, 104, LAUNCHCORE_THERMAL_FLAG_ACTIVE | LAUNCHCORE_THERMAL_FLAG_SLOWED, 700, 805, 0, 4);
    board_boot_info_parse(ram, sizeof ram, &info);
    assert(info.valid == (BOARD_BOOT_INFO_VALID | BOARD_BOOT_INFO_THERMAL) && !board_boot_info_warning_due(&info));
    block(ram, 104, LAUNCHCORE_THERMAL_FLAG_ACTIVE, -105, 251, 0, 4);
    board_boot_info_parse(ram, sizeof ram, &info);
    assert(!board_boot_info_warning_due(&info));
    assert(info.temp_dc == -105 && info.max_dc == 251);

    /* Flags without ACTIVE (a bootloader without thermal protection) mean nothing. */
    block(ram, 104, LAUNCHCORE_THERMAL_FLAG_HOT | LAUNCHCORE_THERMAL_FLAG_AFTER_SHUTDOWN, 990, 990, 0, 0);
    board_boot_info_parse(ram, sizeof ram, &info);
    assert(info.valid == BOARD_BOOT_INFO_VALID && info.thermal_flags == 0u && info.temp_dc == INT16_MIN);
    assert(!board_boot_info_warning_due(&info));

    /* A 1.0 block (older bootloader): valid, no thermal report. */
    block(ram, 96, 0, 0, 0, 0, 0);
    board_boot_info_parse(ram, sizeof ram, &info);
    assert(info.valid == BOARD_BOOT_INFO_VALID && !board_boot_info_warning_due(&info));
    assert(info.bootloader_version == 0x00030500u && info.temp_dc == INT16_MIN);

    /* A corrupted block is rejected whole. */
    block(ram, 104, LAUNCHCORE_THERMAL_FLAG_ACTIVE | LAUNCHCORE_THERMAL_FLAG_HOT, 850, 850, 3, 4);
    ram[97] ^= 0x01u;
    board_boot_info_parse(ram, sizeof ram, &info);
    assert(info.valid == 0u && info.status == LAUNCHCORE_BOOT_INFO_ERR_CRC && !board_boot_info_warning_due(&info));

    /* Unreadable sensor after a power-down still warns, with the word, not a number. */
    block(ram, 104, LAUNCHCORE_THERMAL_FLAG_ACTIVE | LAUNCHCORE_THERMAL_FLAG_AFTER_SHUTDOWN |
          LAUNCHCORE_THERMAL_FLAG_UNREADABLE, INT16_MIN, 1003, 3, 4);
    board_boot_info_parse(ram, sizeof ram, &info);
    board_boot_info_format_warning(&info, "Valve Board", text, sizeof text);
    assert(strstr(text, "bootloader saw unreadable, hottest 100.3 C, slow-down step 3 of 4") != NULL);

    /* A short buffer is cut and terminated. */
    char small[10];
    assert(board_boot_info_format_warning(&info, "Valve Board", small, sizeof small) == 9u);
    assert(strlen(small) == 9u);

    /* The real start-up path reads the linker-reserved block. */
    assert(board_boot_info()->valid == 0u && board_boot_info()->temp_dc == INT16_MIN);
    block(__launchcore_boot_info_start, 104, LAUNCHCORE_THERMAL_FLAG_ACTIVE | LAUNCHCORE_THERMAL_FLAG_HOT,
          801, 801, 1, 4);
    board_boot_info_capture();
    assert(board_boot_info()->valid == (BOARD_BOOT_INFO_VALID | BOARD_BOOT_INFO_THERMAL));
    assert(board_boot_info()->temp_dc == 801 && board_boot_info_warning_due(board_boot_info()));
    puts("boot-info: ok");
    return 0;
}
'''


class BootInfoReaderTests(unittest.TestCase):
    def test_board_module_over_launchcore_reader(self):
        compiler = shutil.which("cc") or shutil.which("gcc") or shutil.which("clang")
        if compiler is None:
            self.skipTest("no host C compiler")
        launchcore = launchcore_source()
        with tempfile.TemporaryDirectory(prefix="boot-info-") as directory:
            work = Path(directory)
            (work / "harness.c").write_text(HARNESS)
            exe = work / "harness"
            subprocess.run([compiler, "-std=c11", "-Wall", "-Wextra", "-Werror", "-fsanitize=address,undefined",
                            "-fno-omit-frame-pointer",
                            "-I", str(ROOT / "Core/Inc"),
                            "-I", str(launchcore / "bootloader/include"),
                            "-I", str(launchcore / "update_lib/include"),
                            str(work / "harness.c"), str(ROOT / "Core/Src/board_boot_info.c"),
                            str(ROOT / "Core/Src/board_text.c"),
                            str(launchcore / "update_lib/src/boot_info_read.c"),
                            str(launchcore / "bootloader/src/crc32.c"),
                            "-o", str(exe)], check=True)
            result = subprocess.run([str(exe)], capture_output=True, text=True, timeout=30)
            self.assertEqual(result.returncode, 0, result.stderr)
            self.assertIn("boot-info: ok", result.stdout)


if __name__ == "__main__":
    unittest.main()
