import importlib.util
from pathlib import Path
import unittest
import ntcore
import record

spec = importlib.util.spec_from_file_location('run_report', Path(__file__).with_name('run-report.py'))
run_report = importlib.util.module_from_spec(spec)
spec.loader.exec_module(run_report)


class DriverStationRecordingTest(unittest.TestCase):
    def test_recorder_accepts_only_complete_native_word(self):
        for raw, expected in ((bytes(8), False), ((1 << 58).to_bytes(8, 'little'), True),
                              (b'\x00' * 7 + b'\x04\x00', False)):
            with self.subTest(raw=raw):
                self.assertEqual(expected, record.enabled(ntcore.Value.makeRaw(raw)))

    def test_alpha7_csv_produces_enabled_stretch(self):
        enabled = (1 << 58).to_bytes(8, 'little').hex()
        rows = [{'/DriverStation/ControlWord': enabled, '/FMSInfo/ControlWord': bytes(8).hex()}
                for _ in range(12)]
        self.assertEqual([rows], run_report.stretches(rows))

    def test_invalid_native_csv_does_not_use_stale_legacy(self):
        enabled = (1 << 58).to_bytes(8, 'little').hex()
        rows = [{'/DriverStation/ControlWord': 'bad', '/FMSInfo/ControlWord': enabled}
                for _ in range(12)]
        self.assertEqual([], run_report.stretches(rows))

    def test_historical_alpha6_csv_still_reads(self):
        rows = [{'/FMSInfo/ControlWord': (1 << 58).to_bytes(8, 'little').hex()} for _ in range(12)]
        self.assertEqual([rows], run_report.stretches(rows))


if __name__ == '__main__': unittest.main()
