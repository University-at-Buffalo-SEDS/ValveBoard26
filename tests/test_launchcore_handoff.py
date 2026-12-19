import unittest
from pathlib import Path


ROOT = Path(__file__).resolve().parents[1]
FIXED_LAUNCHCORE = "69fe9be82cec8ddd6e66264106b77365d0d78ae1"
FIXED_SEDSNET = "main"
UNSAFE_HANDOFFS = {
    "1ab6cd3dcddb7acaacb9dbfc16159f36f19363a8",
    "709474c68b83d259ba8657038340577ed4e8c6e4",
}


class LaunchCoreHandoffContract(unittest.TestCase):
    def test_dependencies_use_launchcore_release_and_main_sedsnet(self):
        launchcore = (ROOT / "cmake/launchcore_stm32.cmake").read_text()
        sedsnet = (ROOT / "cmake/sedsnet_fetch.cmake").read_text()
        self.assertIn(f"GIT_TAG {FIXED_LAUNCHCORE}", launchcore)
        self.assertIn("launchcore_require_strict_api", launchcore)
        self.assertIn("GIT_TAG ${SEDSNET_GIT_REF}", sedsnet)
        self.assertIn('set(SEDSNET_GIT_REF "main" CACHE STRING', (ROOT / "cmake/sedsnet_source.cmake").read_text())

    def test_bootloader_uses_stack_safe_application_handoff(self):
        cmake = (ROOT / "cmake/launchcore_stm32.cmake").read_text()
        self.assertIn(f"GIT_TAG {FIXED_LAUNCHCORE}", cmake)
        for unsafe_revision in UNSAFE_HANDOFFS:
            self.assertNotIn(unsafe_revision, cmake)

    def test_memory_report_uses_bsp_ram_capacity(self):
        cmake = (ROOT / "cmake/launchcore_stm32.cmake").read_text()
        self.assertIn("LAUNCHCORE_INTERNAL_SRAM_SIZE _launchcore_total_ram", cmake)
        self.assertIn('RAM_CAPACITY "${_launchcore_total_ram}"', cmake)

    def test_launchcore4_single_bootloader_in_both_images(self):
        config = (ROOT / "Bootloader/launchcore_config.h").read_text()
        cmake = (ROOT / "cmake/launchcore_stm32.cmake").read_text()
        # LaunchCore 4 stops a firmware build that neither sets up two copies
        # nor opts out; the valve board has no room for two.
        self.assertIn("#define LAUNCHCORE_BOOTLOADER_COPIES 0", config)
        self.assertNotIn("LAUNCHCORE_FIRST_STAGE_HANDOFF", config)
        self.assertIn("#define LAUNCHCORE_BOOTLOADER_VERSION 2u", config)
        # The application's LaunchCore sources read the same options.
        self.assertEqual(cmake.count('LAUNCHCORE_CONFIG_FILE="launchcore_config.h"'), 2)

    def test_persistent_store_uses_g4_flash_write_granularity(self):
        storage = (ROOT / "Bootloader/storage_internal_flash.c").read_text()
        self.assertIn(".persistent_data_write_size = 8u", storage)


if __name__ == "__main__":
    unittest.main()
