"""Boot-info handoff (LaunchCore docs/boot_info.md, version 1.1).

The bootloader writes the block into the first 128 bytes of SRAM just before
the jump; both generated linker scripts keep everything else out of them (the
reservation tests run LaunchCore's generator with this board's arguments), and
the application reads it once in main() with LaunchCore's reader. The thermal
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
CMAKE = ROOT / "CMakeLists.txt"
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
        # The generated bootloader script has no __launchcore_boot_info_start:
        # the bootloader writes at the start of SRAM, where the application
        # script reserves the block (BOOT_INFO_REGION FIRMWARE_RAM).
        self.assertRegex(config, r"(?m)^#define LAUNCHCORE_BOOT_INFO_ADDR 0x20000000u$")
        self.assertNotIn("LAUNCHCORE_BOOT_INFO_REGION_SIZE", config)  # LaunchCore's 128
        board = (ROOT / "Bootloader/board_config.h").read_text()
        self.assertIn("#define LAUNCHCORE_INTERNAL_SRAM_BASE 0x20000000u", board)

    def test_bootloader_compiles_the_writer_and_the_application_the_reader(self):
        cmake = CMAKE.read_text()
        target = cmake[cmake.index("add_executable(ActuationBoardBootloader"):]
        self.assertIn("bootloader/src/boot_info.c", target[:target.index("\n)")])
        app = cmake[cmake.index("set(LAUNCHCORE_APP_RUNTIME_SOURCES"):]
        app = app[:app.index(")\n")]
        self.assertIn("update_lib/src/boot_info_read.c", app)
        self.assertIn("${LAUNCHCORE_CRC32_SOFTWARE_SOURCE}", app)
        self.assertIn("Core/Src/board_boot_info.c", app)


GENERATOR = r'''
set(CMAKE_SOURCE_DIR "@ROOT@")
set(CMAKE_CURRENT_BINARY_DIR "@OUT@")
include("@LAUNCHCORE@/cmake/launchcore_stm32.cmake")
@CALL@
file(WRITE "@OUT@/scripts.txt" "${LAUNCHCORE_BOOTLOADER_LINKER}\n${LAUNCHCORE_APPLICATION_LINKER}\n")
'''


class BootInfoReservationTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        if shutil.which("cmake") is None:
            raise unittest.SkipTest("no cmake")
        cmake = CMAKE.read_text()
        start = cmake.index("launchcore_generate_slot_linker_scripts(")
        call = cmake[start:cmake.index(")\n", start) + 2]
        call += cmake[cmake.index("set(LAUNCHCORE_APPLICATION_LINKER "):].split("\n", 1)[0] + "\n"
        cls.call = call
        cls.work = Path(tempfile.mkdtemp(prefix="boot-info-ld-"))
        script = (GENERATOR.replace("@ROOT@", str(ROOT)).replace("@OUT@", str(cls.work))
                  .replace("@LAUNCHCORE@", str(launchcore_source())).replace("@CALL@", call))
        (cls.work / "generate.cmake").write_text(script)
        subprocess.run(["cmake", "-P", str(cls.work / "generate.cmake")], check=True,
                       capture_output=True, text=True)
        boot, app = (cls.work / "scripts.txt").read_text().split()
        cls.boot = Path(boot).read_text()
        cls.app = Path(app).read_text()

    @classmethod
    def tearDownClass(cls):
        shutil.rmtree(cls.work, ignore_errors=True)

    def test_board_asks_for_the_default_block_at_the_start_of_sram(self):
        self.assertIn("BOOT_INFO_REGION FIRMWARE_RAM", self.call)
        self.assertIn("BOOT_INFO_SIZE 128", self.call)
        self.assertIn("OUT_BOOTLOADER_SCRIPT LAUNCHCORE_BOOTLOADER_LINKER", self.call)
        self.assertNotIn("REGIONS", self.call)  # FIRMWARE_RAM = the whole internal SRAM

    def test_application_script_reserves_the_block(self):
        regions = memory_regions(self.app)
        self.assertEqual(regions["LAUNCHCORE_BOOT_INFO"], (BOOT_INFO_BASE, BOOT_INFO_SIZE))
        origin, length = regions["FIRMWARE_RAM"]
        # RAM starts right after the block and still ends at the top of SRAM,
        # so the stack (_estack) stays where it was.
        self.assertEqual(origin, BOOT_INFO_BASE + BOOT_INFO_SIZE)
        self.assertEqual(origin + length, BOOT_INFO_BASE + SRAM_SIZE)
        self.assertRegex(self.app, r"_estack\s*=\s*ORIGIN\(FIRMWARE_RAM\)\s*\+\s*LENGTH\(FIRMWARE_RAM\)")
        section = boot_info_section(self.app)
        self.assertIsNotNone(section)
        self.assertEqual(section.group(2), "LAUNCHCORE_BOOT_INFO")
        self.assertIn("__launchcore_boot_info_start = .;", section.group(1))
        self.assertRegex(section.group(1), r"\.\s*=\s*\.\s*\+\s*0x80;")
        self.assertEqual(len(re.findall(r">\s*LAUNCHCORE_BOOT_INFO\b", self.app)), 1)
        # The firmware flash is what it was before the move to this generator.
        self.assertEqual(regions["FIRMWARE_FLASH"], (0x08008200, 0x6F800 - 0x200))
        # Heap and main stack sizes as before.
        self.assertIn("_Min_Heap_Size = 0x200;", self.app)
        self.assertIn("_Min_Stack_Size = 0x400;", self.app)

    def test_bootloader_script_keeps_its_data_and_stack_out_of_the_block(self):
        regions = memory_regions(self.boot)
        origin, length = regions["BOOTLOADER_RAM"]
        self.assertEqual(origin, BOOT_INFO_BASE + BOOT_INFO_SIZE)
        self.assertEqual(origin + length, BOOT_INFO_BASE + SRAM_SIZE)
        self.assertEqual(regions["BOOTLOADER_FLASH"], (0x08000000, 32 * 1024))
        for section in (".data", ".bss", "._user_heap_stack"):
            body = self.boot[self.boot.index("  " + section):]
            self.assertRegex(body[:body.index("}") + 40], r"}\s*>\s*BOOTLOADER_RAM\b", section)

    def test_startup_touches_only_data_and_bss(self):
        startup = (ROOT / "startup_stm32g491xx.s").read_text()
        # Reset_Handler copies _sdata.._edata and zeroes _sbss.._ebss; nothing
        # else in RAM. The block is outside both (its own region).
        self.assertEqual(sorted(set(re.findall(r"ldr\s+r\d,\s*=(_\w+)", startup))),
                         ["_ebss", "_edata", "_estack", "_sbss", "_sdata", "_sidata"])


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
        self.assertIn('"Actuator Board"', report)
        self.assertIn("TX_TIMER_TICKS_PER_SECOND", report)
        for forbidden in ("thread_comm", "actuat", "igniter", "solenoid", "abort", "launch", "watchdog", "tx_thread_sleep"):
            self.assertNotIn(forbidden, report.lower().replace("actuator board", ""), forbidden)

    def test_module_is_information_only(self):
        source = (ROOT / "Core/Src/board_boot_info.c").read_text()
        includes = re.findall(r'#include\s+[<"]([^>"]+)[>"]', source)
        self.assertEqual(includes, ["board_boot_info.h", "launchcore/boot_info.h",
                                    "launchcore/thermal.h", "stdio.h", "string.h"])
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
    assert(board_boot_info_format_warning(&info, "Actuator Board", text, sizeof text) == 0u && text[0] == '\0');

    /* Restart after a thermal power-down. */
    block(ram, 104, LAUNCHCORE_THERMAL_FLAG_ACTIVE | LAUNCHCORE_THERMAL_FLAG_AFTER_SHUTDOWN, 964, 1012, 0, 4);
    board_boot_info_parse(ram, sizeof ram, &info);
    assert(info.valid == (BOARD_BOOT_INFO_VALID | BOARD_BOOT_INFO_THERMAL));
    assert(info.temp_dc == 964 && info.max_dc == 1012 && info.thermal_steps == 4u);
    assert(info.bootloader_version == 0x00030500u && info.reset_reason == 0x0C000000u);
    assert(board_boot_info_warning_due(&info));
    size_t n = board_boot_info_format_warning(&info, "Actuator Board", text, sizeof text);
    assert(n == strlen(text));
    assert(strcmp(text, "Actuator Board restarted after a thermal power-down: bootloader saw 96.4 C, "
                        "hottest 101.2 C, slow-down step 0 of 4") == 0);

    /* Hot in the bootloader (at or above its slow-down point). */
    block(ram, 104, LAUNCHCORE_THERMAL_FLAG_ACTIVE | LAUNCHCORE_THERMAL_FLAG_SLOWED | LAUNCHCORE_THERMAL_FLAG_HOT,
          812, 830, 2, 4);
    board_boot_info_parse(ram, sizeof ram, &info);
    assert(board_boot_info_warning_due(&info));
    board_boot_info_format_warning(&info, "Actuator Board", text, sizeof text);
    assert(strcmp(text, "Actuator Board was hot in its bootloader: bootloader saw 81.2 C, hottest 83.0 C, "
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
    board_boot_info_format_warning(&info, "Actuator Board", text, sizeof text);
    assert(strstr(text, "bootloader saw unreadable, hottest 100.3 C, slow-down step 3 of 4") != NULL);

    /* A short buffer is cut and terminated. */
    char small[10];
    assert(board_boot_info_format_warning(&info, "Actuator Board", small, sizeof small) == 9u);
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
                            str(launchcore / "update_lib/src/boot_info_read.c"),
                            str(launchcore / "bootloader/src/crc32.c"),
                            "-o", str(exe)], check=True)
            result = subprocess.run([str(exe)], capture_output=True, text=True, timeout=30)
            self.assertEqual(result.returncode, 0, result.stderr)
            self.assertIn("boot-info: ok", result.stdout)


if __name__ == "__main__":
    unittest.main()
