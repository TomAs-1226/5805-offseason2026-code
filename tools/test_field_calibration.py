import json
import math
import contextlib
import io
import sys
import tempfile
import types
from pathlib import Path
import unittest
from unittest.mock import patch

import field_calibration as f


class FieldCalibrationTest(unittest.TestCase):
    def test_cached_center_origin_tag10_becomes_blue_origin(self):
        data = json.loads(f.MAP.read_text(encoding='utf-8'))
        point = f.tag_point(data, 10, 2, 0)
        self.assertAlmostEqual(14.5191774, point['x_m'])
        self.assertAlmostEqual(4.0346376, point['y_m'])
        self.assertEqual(0, point['rear_camera_facing_tag_robot_yaw_deg'])
        self.assertAlmostEqual(45, f.tag_point(data, 10, 1, 1)['rear_camera_facing_tag_robot_yaw_deg'])
        with self.assertRaises(ValueError):
            f.tag_point(data, 999, 2, 0)
        with self.assertRaises(ValueError):
            f.tag_point(data, 10, 50, 0)

    def test_capture_guard_rejects_unknown_enabled_estopped(self):
        f.require_capture_disabled(bytes(8))
        for value in (None, b'', b'\x00', 0, (1 << 58).to_bytes(8, 'little'), (1 << 59).to_bytes(8, 'little')):
            with self.assertRaises(ValueError):
                f.require_capture_disabled(value)

    def test_mount_conversion_changes_only_shooter_and_keeps_physical_units(self):
        source = ('new Camera("limelight-shooter", "10.58.5.11", from581(1,2,3,4,5,6));\r\n'
                  'new Camera("limelight-left", "10.58.5.12", from581(1,2,3,4,5,6));\r\n')
        result = f.mount_edit(source, [-.3048, .0254, .4064, 3, -20, 180])
        self.assertIn('from581(-12, -1, 16, 20, 180, 3)', result)
        self.assertIn('"limelight-left", "10.58.5.12", from581(1,2,3,4,5,6)', result)
        self.assertEqual(source.count('\r\n'), result.count('\r\n'))
        for invalid in ([math.nan, 0, 1, 0, 0, 0], [0, 0, -1, 0, 0, 0]):
            with self.assertRaises(ValueError):
                f.mount_edit(source, invalid)
        with self.assertRaises(ValueError):
            f.mount_edit(source+source, [0, 0, 1, 0, 0, 0])

    def test_wrapped_heading_and_invalid_pose_are_not_fabricated(self):
        rows = [{'botpose_wpiblue': [1, 2, 0, 0, 0, -179, 10, 1, 0, 2, 1]},
                {'botpose_wpiblue': [0]*11}, {'botpose_wpiblue': None}]
        result = f.sample_summary(rows, {'x_m': 1, 'y_m': 2, 'yaw_deg': 179})
        self.assertEqual(1, result['botpose_wpiblue']['samples'])
        self.assertAlmostEqual(2, result['botpose_wpiblue']['yaw_error_deg'])
        self.assertEqual(0, result['botpose_orb_wpiblue']['samples'])

    def test_translation_fit_separates_rotating_and_fixed_error_and_refuses_degenerate(self):
        records = []
        for heading in (0, 90, 180, -90):
            r = complex(math.cos(math.radians(heading)), math.sin(math.radians(heading)))
            error = complex(.03, -.02)+r*complex(.01, .04)
            records.append({'map_sha256': 'same-map', 'camera': 'limelight-shooter', 'robot': 'same-robot', 'session': 'same-field',
                'rows': [{'topics': {
                '/Catalyst/Vision/limelight-shooter/RobotToCamera': {'value': [0, 0, .4, 0, -20, 180]},
                '/limelight-shooter/camerapose_robotspace_set': {'value': [0, 0, .4, 0, 20, 180]},
                '/limelight-shooter/camerapose_robotspace': {'value': [0, 0, .4, 0, 20, 180]}}}],
                'known': {'yaw_deg': heading}, 'summary': {'botpose_wpiblue': {
                'samples': 20, 'yaw_error_deg': 0, 'yaw_spread_rms_deg': .1, 'xy_spread_rms_m': .01,
                'median_error_x_m': error.real, 'median_error_y_m': error.imag}}})
        result = f.diagnose(records)
        self.assertAlmostEqual(.01, result['body_frame_error_x_m'])
        self.assertAlmostEqual(.04, result['body_frame_error_y_m'])
        self.assertAlmostEqual(.03, result['field_frame_bias_x_m'])
        self.assertAlmostEqual(-.02, result['field_frame_bias_y_m'])
        self.assertNotIn('body_frame_error_x_m', f.diagnose([records[0]]*3))
        records[0]['summary']['botpose_wpiblue']['yaw_spread_rms_deg'] = 30
        records[1]['summary']['botpose_wpiblue']['yaw_spread_rms_deg'] = 30
        self.assertNotIn('body_frame_error_x_m', f.diagnose(records))
        records[0]['summary']['botpose_wpiblue']['yaw_spread_rms_deg'] = .1
        records[1]['summary']['botpose_wpiblue']['yaw_spread_rms_deg'] = .1
        records[0]['rows'].append({'topics': dict(records[0]['rows'][0]['topics'])})
        records[0]['rows'][1]['topics']['/limelight-shooter/camerapose_robotspace'] = {'value': [1, 2, 3, 4, 5, 6]}
        self.assertNotIn('body_frame_error_x_m', f.diagnose(records))
        records[0]['rows'].pop()
        records[0]['map_sha256'] = 'different'
        self.assertNotIn('body_frame_error_x_m', f.diagnose(records))

    def fake_capture(self, mode):
        """Exercise collector lifecycle without a robot or any listening/network socket."""
        clock = [1.0]
        stopped = []
        class Value:
            def __init__(self, value, stamp):
                self.data, self.stamp = value, stamp
            def isValid(self): return self.data is not None
            def value(self): return self.data
            def time(self): return self.stamp
            def server_time(self): return self.stamp
        class Entry:
            def __init__(self, key): self.key = key
            def exists(self): return True
            def getValue(self):
                now = int(clock[0]*1e6)
                if self.key.endswith('ControlWord'):
                    word = (1 << 58) if mode == 'enable' and clock[0] >= 1.8 else 0
                    return Value(None if mode == 'unknown' else word.to_bytes(8, 'little'), now)
                if self.key.endswith('/hb'): return Value(1 if mode == 'frozen' else now, now)
                if self.key.endswith('/tv'): return Value(1, now)
                if self.key.endswith('botpose_wpiblue'):
                    return Value([1, 2, 0, 0, 0, 0, 10, 1, 0, 2, 1], now-500000 if mode == 'stale' else now)
                if self.key.endswith('botpose_orb_wpiblue'):
                    return Value([1, 2, 0, 0, 0, 0, 10, 1, 0, 2, 1], now-500000)
                return Value(None, 0)
        class Instance:
            kDefaultPort4 = 5810
            @staticmethod
            def create(): return Instance()
            @staticmethod
            def destroy(inst): stopped.append('destroy')
            def startClient4(self, name): pass
            def setServer(self, server, port): pass
            def isConnected(self): return not (mode == 'disconnect' and clock[0] >= 1.8)
            def getEntry(self, key): return Entry(key)
            def stopClient(self): stopped.append('stop')
        fake = types.SimpleNamespace(NetworkTableInstance=Instance, MultiSubscriber=lambda *a: object(),
                                     PubSubOptions=lambda **k: object(), _now=lambda: int(clock[0]*1e6))
        args = types.SimpleNamespace(robot='fake-no-network', camera='limelight-shooter',
                                     x=1, y=2, yaw=0, label='mock', session='mock-session', seconds=1)
        with tempfile.TemporaryDirectory() as folder:
            with patch.dict(sys.modules, {'ntcore': fake}), patch.object(f, 'OUT', Path(folder)), \
                    patch.object(f.time, 'monotonic', lambda: clock[0]), \
                    patch.object(f.time, 'sleep', lambda seconds: clock.__setitem__(0, clock[0]+seconds)), \
                    contextlib.redirect_stdout(io.StringIO()):
                if mode == 'success':
                    f.capture(args)
                else:
                    with self.assertRaises(ValueError): f.capture(args)
            saved = list(Path(folder).rglob('*.json'))
            self.assertEqual(1, len(saved))
            record = json.loads(saved[0].read_text(encoding='utf-8'))
        self.assertEqual(['stop', 'destroy'], stopped)
        return record

    def test_capture_saves_fresh_raw_frames_without_stale_mt2_or_writes(self):
        rec = self.fake_capture('success')
        self.assertTrue(rec['complete'])
        self.assertGreaterEqual(len(rec['rows']), 10)
        self.assertEqual(0, rec['summary']['botpose_orb_wpiblue']['samples'])
        self.assertIn('server_time_us', rec['rows'][0]['topics']['/limelight-shooter/hb'])

    def test_capture_rejects_stale_or_duplicate_frames(self):
        for mode in ('stale', 'frozen'):
            rec = self.fake_capture(mode)
            self.assertFalse(rec['complete'])
            self.assertLessEqual(len(rec['rows']), 1)

    def test_capture_enable_unknown_or_disconnect_saves_incomplete_evidence(self):
        for mode in ('enable', 'unknown', 'disconnect'):
            rec = self.fake_capture(mode)
            self.assertFalse(rec['complete'])
            self.assertIn('error', rec)


if __name__ == '__main__':
    unittest.main()
