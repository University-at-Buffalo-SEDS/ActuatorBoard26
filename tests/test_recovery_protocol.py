"""Full-image recovery, end to end, with the board's real recovery stack.

The device is tests/fixtures/bootloader_recovery/lcrp_pipe_device.c: LaunchCore's
LCRP core built with Bootloader/launchcore_config.h over this board's storage
driver and flash layout, talking over pipes. The host is LaunchCore's own
tools/launchcore_recover.py, reached through this repository's wrapper. No
serial port or hardware is used.
"""

import contextlib
import hashlib
import importlib.util
import io
import os
import shutil
import struct
import subprocess
import sys
import tempfile
import time
import unittest
import zlib
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
FIXTURE = ROOT / "tests/fixtures/bootloader_recovery"
SPEC = importlib.util.spec_from_file_location("actuator_launchcore_recover", ROOT / "tools/launchcore_recover.py")
WRAPPER = importlib.util.module_from_spec(SPEC)
assert SPEC.loader is not None
SPEC.loader.exec_module(WRAPPER)

SLOT_A_BASE = 0x08008000
SLOT_A_SIZE = 0x0006F800
DELTA_BASE = 0x08078000
PROVISION_BASE = 0x08077800
FLASH_BASE = 0x08000000
FLASH_SIZE = 512 * 1024
DEVICE_SOURCES = [
    "bootloader/src/recovery_lcrp.c",
    "bootloader/src/recovery.c",
    "bootloader/src/recovery_install.c",
    "bootloader/src/crc32.c",
    "bootloader/src/image_validate.c",
    "bootloader/src/metadata.c",
    "bootloader/src/sha256.c",
    "bootloader/src/storage.c",
    "bootloader/src/signing_auth.c",
    "bootloader/src/signing_policy.c",
    "bootloader/src/provision.c",
    "bootloader/src/provision_install.c",
]
# A signing device (LAUNCHCORE_SIGNING=1) adds the verifier and a key table.
SIGNING_SOURCES = [
    "bootloader/src/ed25519_verify.c",
    "bootloader/src/ed25519_monocypher.c",
    "third_party/monocypher/monocypher.c",
    "third_party/monocypher/monocypher-ed25519.c",
]


def compiler():
    return os.environ.get("CC") or shutil.which("cc") or shutil.which("gcc") or shutil.which("clang")


def load_module(name, path):
    spec = importlib.util.spec_from_file_location(name, path)
    module = importlib.util.module_from_spec(spec)
    assert spec.loader is not None
    spec.loader.exec_module(module)
    return module


class BoardDefaultsTests(unittest.TestCase):
    def test_slot_base_comes_from_board_config(self):
        self.assertEqual(WRAPPER.slot_a_base(), SLOT_A_BASE)
        self.assertEqual(WRAPPER.board_arguments(["/dev/ttyUSB0", "app.img"]),
                         ["/dev/ttyUSB0", "app.img", "--slot-base", "0x08008000"])

    def test_explicit_slot_base_and_help_pass_through(self):
        for argv in (["/dev/ttyUSB0", "x.img", "--slot-base", "0x08010000"],
                     ["/dev/ttyUSB0", "x.img", "--slot-base=0x08010000"], ["--help"]):
            self.assertEqual(WRAPPER.board_arguments(argv), argv)

    def test_head_ignores_the_enclosing_board_repository(self):
        # An exported LaunchCore copy inside this repo has no .git of its own:
        # it must not report this repository's commit as LaunchCore's.
        self.assertIsNone(WRAPPER._head(ROOT / "tools"))
        self.assertEqual(WRAPPER._head(ROOT), subprocess.run(
            ["git", "-C", str(ROOT), "rev-parse", "HEAD"], capture_output=True, text=True,
            check=True).stdout.strip().lower())

    def test_runs_launchcore_tool_from_the_pinned_commit(self):
        source = WRAPPER.launchcore_source()
        pin = load_module("actuator_native_sdk", ROOT / "tests/native_sdk.py").pinned_dependency(ROOT, "sedslaunchcore")
        head = WRAPPER._head(source)
        if head is not None:
            self.assertEqual(head, pin[1])
        tool = WRAPPER.load_tool(source)
        self.assertEqual(Path(tool.__file__).resolve(), (source / "tools/launchcore_recover.py").resolve())
        self.assertEqual(tool.DEFAULT_BAUD, 115200)
        self.assertEqual(tool.MAX_CHUNK, 256)


def build_device(launchcore, output, signing, key_table=None):
    """The board's recovery stack on the host, with the bootloader's storage
    defines (ACTUATOR_STORAGE_WRITES_PROVISION) and signing mode."""
    sources = [*DEVICE_SOURCES, *(SIGNING_SOURCES if signing else [])]
    subprocess.run([compiler(), "-std=c11", "-O1", "-Wall", "-Wextra", "-Werror",
                    '-DLAUNCHCORE_CONFIG_FILE="launchcore_config.h"',
                    f"-DLAUNCHCORE_SIGNING={1 if signing else 0}",
                    "-DACTUATOR_STORAGE_WRITES_PROVISION=1",
                    "-I", str(FIXTURE / "include"), "-I", str(ROOT / "Bootloader"),
                    "-I", str(launchcore / "bootloader/include"),
                    "-I", str(launchcore / "third_party/monocypher"),
                    str(FIXTURE / "lcrp_pipe_device.c"), str(ROOT / "Bootloader/storage_internal_flash.c"),
                    *[str(launchcore / source) for source in sources],
                    *([str(key_table)] if key_table else []),
                    "-o", str(output)], check=True)


class RecoveryEndToEndTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        if compiler() is None or os.name != "posix":
            raise unittest.SkipTest("needs a POSIX host C compiler")
        if sys.platform == "darwin":
            raise unittest.SkipTest("the device maps the STM32 flash at 0x08000000, inside the 4 GB "
                                    "__PAGEZERO that macOS arm64 reserves")
        cls.launchcore = WRAPPER.launchcore_source()
        cls.work = Path(tempfile.mkdtemp(prefix="actuator-recovery-e2e-"))
        cls.device = cls.work / "lcrp_pipe_device"
        # The no-sign (bench) bootloader: these tests send unsigned images.
        build_device(cls.launchcore, cls.device, signing=False)
        cls.lcrp = WRAPPER.load_tool(cls.launchcore)
        sys.modules["launchcore_recover"] = cls.lcrp
        cls.crosscheck = load_module("launchcore_lcrp_crosscheck", cls.launchcore / "tests/host/lcrp_crosscheck.py")

    @classmethod
    def tearDownClass(cls):
        shutil.rmtree(cls.work, ignore_errors=True)

    def setUp(self):
        self.flash = Path(tempfile.mkstemp(dir=self.work, suffix=".flash")[1])

    def open(self, *args):
        return self.crosscheck.PipeDevice(self.device, str(self.flash), *args)

    def slot_a(self, length):
        data = self.flash.read_bytes()
        return data[SLOT_A_BASE - FLASH_BASE:SLOT_A_BASE - FLASH_BASE + length]

    def finish(self, port):
        code, err = port.finish()
        self.assertEqual(code, 0, err)
        return err

    def test_golden_conversation_with_board_slot_size(self):
        """LaunchCore's reference exchange (recorded from this board's previous
        transport), answered byte for byte with this board's slot-A size."""
        with self.open() as port:
            for name, request, response in self.crosscheck.load_golden(self.launchcore / "tests/fixtures/lcrp_golden.txt"):
                expected = bytearray(response)
                struct.pack_into("<I", expected, 20, SLOT_A_SIZE)
                crc = zlib.crc32(bytes(expected[16:24]), zlib.crc32(bytes(expected[:12])))
                struct.pack_into("<I", expected, 12, crc & 0xFFFFFFFF)
                port.write(request)
                got = self.lcrp._read_exact(port, len(expected), deadline=time.monotonic() + 10)
                self.assertEqual(got.hex(), bytes(expected).hex(), name)
            self.assertIn("reset", self.finish(port))

    def test_install_clears_recovery_request_and_marks_slot_a_pending(self):
        image = self.crosscheck.make_image(SLOT_A_BASE, 70000)
        with self.open("--request-recovery") as port:
            info = self.lcrp.require_ok(self.lcrp.transact(port, self.lcrp.OP_INFO), "INFO")
            self.assertEqual(info.slot_size, SLOT_A_SIZE)
            progress = []
            self.lcrp.upload(port, image, progress=lambda done, total: progress.append(done),
                             info=info, slot_base=WRAPPER.slot_a_base())
            self.assertEqual(progress[-1], len(image))
            self.assertIn("pending_slot=0 recovery_requested=0", self.finish(port))
        self.assertEqual(self.slot_a(len(image)), image)

    def test_odd_chunk_size_and_unaligned_final_chunk(self):
        image = self.crosscheck.make_image(SLOT_A_BASE, 4099)
        with self.open() as port:
            self.lcrp.upload(port, image, 48, slot_base=SLOT_A_BASE)
            self.assertIn("pending_slot=0", self.finish(port))
        self.assertEqual(self.slot_a(len(image)), image)

    def test_wrong_slot_image_refused_before_anything_is_written(self):
        image = self.crosscheck.make_image(DELTA_BASE, 3000)
        # Board side: without a host check the first DATA is refused (bad argument).
        with self.open() as port:
            with self.assertRaises(self.lcrp.StatusError) as caught:
                self.lcrp.upload(port, image)
            self.assertEqual((caught.exception.operation, caught.exception.status,
                              caught.exception.expected_offset), ("DATA", 2, 0))
            # The tool already aborted the install: nothing is left active.
            self.assertEqual(self.lcrp.transact(port, self.lcrp.OP_ABORT).status, 4)
        self.assertEqual(self.slot_a(4096), b"\xff" * 4096)
        # Host side: the wrapper's default --slot-base refuses it before opening a port.
        bad = self.work / "slot_b.launchcore.img"
        bad.write_bytes(image)
        stderr = io.StringIO()
        with contextlib.redirect_stdout(io.StringIO()), contextlib.redirect_stderr(stderr):
            self.assertEqual(WRAPPER.main([str(self.work / "no-such-port"), str(bad)]), 2)
        self.assertIn("refusing image", stderr.getvalue())

    def test_oversized_image_refused_at_begin(self):
        with self.open() as port:
            response = self.lcrp.transact(port, self.lcrp.OP_BEGIN, SLOT_A_SIZE + 8)
            self.assertNotEqual(response.status, 0)
            self.assertEqual(self.lcrp.transact(port, self.lcrp.OP_DATA, 0, bytes(16)).status, 4)

    def test_truncated_frame_times_out_and_install_restarts(self):
        image = self.crosscheck.make_image(SLOT_A_BASE, 9000)
        with self.open() as port:
            self.lcrp.require_ok(self.lcrp.transact(port, self.lcrp.OP_BEGIN, len(image)), "BEGIN")
            self.lcrp.require_ok(self.lcrp.transact(port, self.lcrp.OP_DATA, 0, image[:256]), "DATA")
            # Cable pulled mid-frame: header and half the payload only.
            port.write(self.lcrp.encode_frame(self.lcrp.OP_DATA, 256, image[256:512])[:100])
            time.sleep(1.2)  # LAUNCHCORE_LCRP_FRAME_TIMEOUT_MS is 1000 ms
            # The partial frame was dropped: the next frame is answered.
            info = self.lcrp.require_ok(self.lcrp.transact(port, self.lcrp.OP_INFO), "INFO")
            self.assertEqual(info.expected_offset, 256)
            # Re-running the tool restarts the install from BEGIN.
            self.lcrp.upload(port, image, info=info, slot_base=SLOT_A_BASE)
            self.assertIn("pending_slot=0", self.finish(port))
        self.assertEqual(self.slot_a(len(image)), image)

    def test_reset_during_install_then_retry(self):
        image = self.crosscheck.make_image(SLOT_A_BASE, 20000)
        with self.open("--request-recovery") as port:
            self.lcrp.require_ok(self.lcrp.transact(port, self.lcrp.OP_BEGIN, len(image)), "BEGIN")
            for offset in range(0, 4096, 256):
                self.lcrp.require_ok(self.lcrp.transact(port, self.lcrp.OP_DATA, offset,
                                                        image[offset:offset + 256]), "DATA")
            port.proc.kill()  # power lost mid-install; the flash file keeps the partial image
            port.proc.wait()
        with self.open() as port:
            info = self.lcrp.require_ok(self.lcrp.transact(port, self.lcrp.OP_INFO), "INFO")
            self.assertEqual(info.expected_offset, 0)
            # FINISH without a fresh install is refused; nothing half-written is accepted.
            self.assertNotEqual(self.lcrp.transact(port, self.lcrp.OP_FINISH).status, 0)
            self.lcrp.upload(port, image, info=info, slot_base=SLOT_A_BASE)
            self.assertIn("pending_slot=0 recovery_requested=0", self.finish(port))
        self.assertEqual(self.slot_a(len(image)), image)

    def test_silent_link_waits_without_answering(self):
        with self.open() as port:
            port.write(b"\x00garbage\xffLCR")
            self.assertEqual(port.read(64), b"")
            time.sleep(0.2)
            self.assertIsNone(port.proc.poll())
            self.assertEqual(self.lcrp.require_ok(self.lcrp.transact(port, self.lcrp.OP_INFO), "INFO").slot_size,
                             SLOT_A_SIZE)




class SigningRecoveryEndToEndTests(unittest.TestCase):
    """The flight (signing) bootloader's recovery stack: unsigned images and
    blobs, and those of a foreign key, are refused; a trusted key's install.
    Keys are throwaway keys made here; the team key is never used."""

    @classmethod
    def setUpClass(cls):
        if compiler() is None or os.name != "posix":
            raise unittest.SkipTest("needs a POSIX host C compiler")
        if sys.platform == "darwin":
            raise unittest.SkipTest("the device maps the STM32 flash at 0x08000000, inside the 4 GB "
                                    "__PAGEZERO that macOS arm64 reserves")
        cls.launchcore = WRAPPER.launchcore_source()
        cls.work = Path(tempfile.mkdtemp(prefix="actuator-signing-e2e-"))
        cls.passphrase = cls.work / "passphrase"
        cls.passphrase.write_text("throwaway test key passphrase " + os.urandom(8).hex() + "\n")
        cls.passphrase.chmod(0o600)
        cls.trusted = cls.make_key("trusted")
        cls.foreign = cls.make_key("foreign")
        public = bytes.fromhex(next(line for line in cls.trusted.with_suffix(".pub").read_text().splitlines()
                                    if line.startswith("ed25519:")).split(":", 1)[1])
        cls.key_id = int.from_bytes(hashlib.sha256(public).digest()[:4], "little")
        table = cls.work / "keys.c"
        table.write_text('#include "launchcore/signing.h"\n'
                         "static const launchcore_public_key_t keys[] = {{{" +
                         ",".join(f"0x{byte:02x}u" for byte in public) + "}}};\n"
                         "const launchcore_public_key_t *launchcore_signing_public_keys(size_t *count)\n"
                         "{ *count = 1u; return keys; }\n")
        cls.device = cls.work / "lcrp_pipe_device_signing"
        build_device(cls.launchcore, cls.device, signing=True, key_table=table)
        cls.lcrp = WRAPPER.load_tool(cls.launchcore)
        sys.modules["launchcore_recover"] = cls.lcrp
        cls.crosscheck = load_module("launchcore_lcrp_crosscheck", cls.launchcore / "tests/host/lcrp_crosscheck.py")

    @classmethod
    def make_key(cls, name):
        key = cls.work / f"{name}.lckey"
        subprocess.run([sys.executable, str(cls.launchcore / "tools/launchcore_keys.py"), "new",
                        "--key-file", str(key), "--passphrase-file", str(cls.passphrase), "--no-keyring",
                        "--kdf-memory-mib", "64", "--kdf-iterations", "2", "--label", f"test {name}"],
                       check=True, stdout=subprocess.DEVNULL)
        return key

    @classmethod
    def tearDownClass(cls):
        shutil.rmtree(cls.work, ignore_errors=True)

    def setUp(self):
        self.flash = Path(tempfile.mkstemp(dir=self.work, suffix=".flash")[1])

    def sign(self, tool_args, key):
        subprocess.run([sys.executable, str(self.launchcore / "tools/launchcore_sign.py"), *tool_args[:1],
                        "--key-file", str(key), "--passphrase-file", str(self.passphrase), "--no-keyring",
                        *tool_args[1:]], check=True, stdout=subprocess.DEVNULL)

    def signed_image(self, key, size):
        path = self.work / f"{key.stem}-{size}.img"
        path.write_bytes(self.crosscheck.make_image(SLOT_A_BASE, size))
        self.sign(["image", str(path)], key)
        return path.read_bytes()

    def open(self):
        return self.crosscheck.PipeDevice(self.device, str(self.flash))

    def test_caps_report_the_signing_mode_and_key(self):
        with self.open() as port:
            caps = self.lcrp.caps(port)
            self.assertEqual(caps.signing_mode, 1)
            self.assertEqual(caps.key_ids, (self.key_id,))
            self.assertEqual(caps.slot_a_base, SLOT_A_BASE)
            self.assertTrue(caps.provision)

    def assert_install_refused(self, image):
        with self.open() as port:
            with self.assertRaises(self.lcrp.StatusError) as caught:
                self.lcrp.upload(port, image, slot_base=SLOT_A_BASE)
            self.assertEqual(caught.exception.status, 7)  # LAUNCHCORE_RECOVERY_ERR_SIGNATURE
            self.lcrp.require_ok(self.lcrp.transact(port, self.lcrp.OP_RESET), "RESET")
            code, err = port.finish()
            self.assertEqual(code, 0, err)
            self.assertNotIn("pending_slot=0", err)

    def test_unsigned_image_is_refused(self):
        self.assert_install_refused(self.crosscheck.make_image(SLOT_A_BASE, 6000))

    def test_image_signed_by_a_foreign_key_is_refused(self):
        self.assert_install_refused(self.signed_image(self.foreign, 6000))

    def test_image_signed_by_the_trusted_key_installs(self):
        image = self.signed_image(self.trusted, 9000)
        with self.open() as port:
            self.lcrp.upload(port, image, slot_base=SLOT_A_BASE)
            code, err = port.finish()
            self.assertEqual(code, 0, err)
            self.assertIn("pending_slot=0", err)
        data = self.flash.read_bytes()
        self.assertEqual(data[SLOT_A_BASE - FLASH_BASE:SLOT_A_BASE - FLASH_BASE + len(image)], image)

    def test_provisioning_needs_a_trusted_signature(self):
        blob = self.work / "device.lcprov"
        self.sign(["provision", "--sequence", "1", "--entry", "device-name=str:actuator-test",
                   "--output", str(blob)], self.trusted)
        with self.open() as port:
            with self.assertRaises(self.lcrp.StatusError) as caught:
                self.lcrp.provision(port, self.crosscheck.unsigned_provision_blob(1))
            self.assertEqual(caught.exception.status, 7)
            self.assertEqual(self.lcrp.provision_status(port).state, 0)
            status = self.lcrp.provision(port, blob.read_bytes())
            self.assertEqual((status.sequence, status.key_id), (1, self.key_id))
        record = self.flash.read_bytes()[PROVISION_BASE - FLASH_BASE:PROVISION_BASE - FLASH_BASE + 4]
        self.assertEqual(record, b"LCPR")


if __name__ == "__main__":
    unittest.main()
