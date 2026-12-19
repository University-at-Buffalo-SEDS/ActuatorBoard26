"""Bootloader recovery integration: the board's UART4 port under LaunchCore LCRP.

Bootloader/recovery_transport.c is only a byte link for LaunchCore's
bootloader/src/recovery_lcrp.c. These tests build it (and platform.c) against a
host register model and check every port hook, the TIM2 millisecond clock,
teardown before the application jump and the recovery entry policy, then pin
the CMake/config wiring that selects the core.
"""

import importlib.util
import os
import re
import shutil
import subprocess
import tempfile
import unittest
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
FIXTURE = ROOT / "tests/fixtures/bootloader_recovery"
SPEC = importlib.util.spec_from_file_location("actuator_launchcore_recover", ROOT / "tools/launchcore_recover.py")
WRAPPER = importlib.util.module_from_spec(SPEC)
assert SPEC.loader is not None
SPEC.loader.exec_module(WRAPPER)


def compiler():
    return os.environ.get("CC") or shutil.which("cc") or shutil.which("gcc") or shutil.which("clang")


class RecoveryTransportHookTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        if compiler() is None:
            raise unittest.SkipTest("no host C compiler")
        cls.launchcore = WRAPPER.launchcore_source()
        cls.work = Path(tempfile.mkdtemp(prefix="actuator-recovery-hooks-"))

    @classmethod
    def tearDownClass(cls):
        shutil.rmtree(cls.work, ignore_errors=True)

    def build_and_run(self, listen_window):
        out = self.work / f"hooks_{listen_window}"
        # Thermal hooks only with a LaunchCore that has the STM32G4 driver
        # (3.4.0 or newer; the pin is 3.5.0); the firmware build requires one.
        thermal = (self.launchcore / "bootloader/include/launchcore/drivers/stm32g4_thermal.h").is_file()
        subprocess.run([compiler(), "-std=c11", "-O1", "-Wall", "-Wextra", "-Werror",
                        '-DLAUNCHCORE_CONFIG_FILE="launchcore_config.h"',
                        f"-DLAUNCHCORE_THERMAL={1 if thermal else 0}",
                        f"-DACTUATOR_RECOVERY_LISTEN_WINDOW={listen_window}",
                        "-I", str(FIXTURE / "include"), "-I", str(ROOT / "Bootloader"),
                        "-I", str(self.launchcore / "bootloader/include"),
                        str(FIXTURE / "transport_harness.c"),
                        str(ROOT / "Bootloader/recovery_transport.c"),
                        str(ROOT / "Bootloader/platform.c"), "-o", str(out)], check=True)
        result = subprocess.run([str(out)], capture_output=True, text=True, timeout=30)
        self.assertEqual(result.returncode, 0, result.stderr)
        self.assertIn("recovery transport hooks: ok", result.stdout)

    def test_port_hooks_default_build_has_no_listen_window(self):
        self.build_and_run(0)

    def test_optional_listen_window_enters_recovery_when_claimed(self):
        self.build_and_run(1)

    def test_register_model_matches_cmsis(self):
        cmsis = (ROOT / "Drivers/CMSIS/Device/ST/STM32G4xx/Include/stm32g491xx.h").read_text()
        positions = dict(re.findall(r"#define\s+(\w+)_Pos\s+\(?(\w+?)U?\)?\s", cmsis))

        def position(name):
            value = positions[name]
            while not value.isdigit():
                value = positions[value.removesuffix("_Pos")]
            return int(value)

        model = (FIXTURE / "include/stm32g4xx.h").read_text()
        checked = 0
        for name, bit in re.findall(r"#define\s+((?:RCC|TIM|USART)_\w+)\s+\(1u << (\d+)\)", model):
            self.assertEqual(position(name), int(bit), name)
            checked += 1
        self.assertGreaterEqual(checked, 20)


class RecoveryWiringTests(unittest.TestCase):
    def test_board_supplies_only_the_byte_link(self):
        source = (ROOT / "Bootloader/recovery_transport.c").read_text()
        self.assertIn("launchcore_lcrp_board_port", source)
        for removed in ("send_response", "clear_recovery_request", "launchcore_recovery_run",
                        "launchcore_recovery_install_begin", "RECOVERY_MAGIC", "launchcore_crc32"):
            self.assertNotIn(removed, source)

    def test_bootloader_builds_the_launchcore_lcrp_core(self):
        cmake = (ROOT / "CMakeLists.txt").read_text()
        block = cmake[cmake.index("add_executable(ActuationBoardBootloader"):]
        block = block[:block.index("target_link_libraries(ActuationBoardBootloader")]
        for source in ("bootloader/src/recovery_lcrp.c", "bootloader/src/recovery.c",
                       "Bootloader/recovery_transport.c"):
            self.assertIn(source, block)
        core = cmake[cmake.index("set(LAUNCHCORE_CORE_SOURCES"):]
        self.assertIn("recovery_install.c", core[:core.index(")")])
        self.assertIn('LAUNCHCORE_CONFIG_FILE="launchcore_config.h"', block)
        self.assertRegex(cmake, r'option\(ACTUATOR_RECOVERY_LISTEN_WINDOW\s+"[^"]*"\s+OFF\)')

    def test_config_selects_lcrp_with_g4_alignment_and_no_listen_window(self):
        config = (ROOT / "Bootloader/launchcore_config.h").read_text()
        self.assertRegex(config, r"#define LAUNCHCORE_RECOVERY_LCRP 1\b")
        self.assertRegex(config, r"#define LAUNCHCORE_LCRP_WRITE_ALIGN 8u\b")
        self.assertRegex(config, r"#define ACTUATOR_RECOVERY_LISTEN_WINDOW 0\b")
        # Timeouts and retry behaviour are LaunchCore's defaults (frame timeout
        # on, BEGIN restarts an interrupted install).
        for option in ("FRAME_TIMEOUT_MS", "BEGIN_RESTARTS", "LISTEN_WINDOW_MS"):
            self.assertNotIn("#define LAUNCHCORE_LCRP_" + option, config)


if __name__ == "__main__":
    unittest.main()
