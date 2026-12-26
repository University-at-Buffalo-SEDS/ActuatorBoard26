"""ABORT text cap: every ABORT this board sends carries at most
TELEMETRY_ABORT_TEXT_MAX (96) bytes, the station's MAX_ABORT_PAYLOAD_BYTES,
so a copy the station relays always fits one 192 B radio frame and is never
chunked. The board's only ABORT text is the automatic report, whose buffer
holds the longest exact reason; that bound is checked at compile time."""
from pathlib import Path
import re, unittest

ROOT = Path(__file__).resolve().parents[1]
CAP = 96


class AbortTextCapTests(unittest.TestCase):
    def test_header_matches_the_station_cap(self):
        header = (ROOT / 'Core/Inc/telemetry.h').read_text()
        self.assertRegex(header, r'#define TELEMETRY_ABORT_TEXT_MAX\s+96U')

    def test_automatic_report_fits_the_cap(self):
        source = (ROOT / 'Core/Src/telemetry_thread.c').read_text()
        self.assertRegex(
            source,
            r'_Static_assert\(sizeof\("SEDS_AUTO_ABORT_V1:"\) \+ sizeof\("initial heartbeat missing"\) - 2U'
            r' <= TELEMETRY_ABORT_TEXT_MAX',
        )
        self.assertIn('char report[sizeof(prefix) + sizeof("initial heartbeat missing") - 1U];', source)
        reasons = re.findall(r'reason = "([^"]+)"', source)
        self.assertIn('initial heartbeat missing', reasons)
        self.assertEqual(max(reasons, key=len), 'initial heartbeat missing')
        self.assertLessEqual(len('SEDS_AUTO_ABORT_V1:initial heartbeat missing'), CAP)

    def test_no_other_abort_text(self):
        # Any other ABORT sender must apply the cap too.
        for path in (ROOT / 'Core/Src').glob('*.c'):
            text = path.read_text(errors='replace')
            for call in re.findall(r'log_telemetry_string_asynchronous(?:_at)?\(\s*SEDS_DT_ABORT', text):
                self.assertEqual(path.name, 'telemetry_thread.c', f'ABORT text built in {path.name}')


if __name__ == '__main__':
    unittest.main()
