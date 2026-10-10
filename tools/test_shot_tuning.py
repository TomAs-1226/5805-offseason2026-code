import math
import unittest
from shot_tuning import bounded_rpm, hub_range, require_writable, validate_baseline, wait_saved, TRIMS


class ShotPracticeTest(unittest.TestCase):
    def test_save_confirmation_waits_for_writer_and_refuses_pending_or_failed_save(self):
        status = '/Catalyst/Numbers/Tuning/'
        trim = '/Catalyst/Numbers/Shooter/NearRpmTrim'
        values = {trim: .98, status+'SavePending': False, status+'SavedFile': True, status+'Error': ''}
        clock = [0.]
        def sleep(seconds):
            clock[0] += seconds
        self.assertTrue(wait_saved(values.get, lambda: None, {trim: .98}, now=lambda: clock[0], sleep=sleep))
        self.assertGreaterEqual(clock[0], .8)
        for changes in ({status+'SavePending': True}, {trim: 1.}, {status+'SavedFile': None}, {status+'Error': 'disk full'}):
            clock[0] = 0.
            read = {**values, **changes}.get
            with self.assertRaises(ValueError):
                wait_saved(read, lambda: None, {trim: .98}, timeout=1., now=lambda: clock[0], sleep=sleep)

    def test_ranges_are_robot_center_and_correct_alliance_not_camera_to_tag(self):
        pose = [4.6255-1.42, 4.0346, 0, 0, 0, 0, 0, 1, 0, 0, 0]
        self.assertAlmostEqual(1.42, hub_range(pose, 'blue'))
        self.assertAlmostEqual(8.71, hub_range(pose, 'red'))
        pose[7] = 0
        self.assertIsNone(hub_range(pose, 'blue'))
        pose[7], pose[0] = 1, math.nan
        self.assertIsNone(hub_range(pose, 'blue'))

    def test_enabled_estopped_fms_and_unknown_states_cannot_edit(self):
        attached = (1 << 61) | (2 << 56)
        require_writable(attached.to_bytes(8, 'little'))
        for raw in (None, b'', bytes(8), ((1 << 61) | (1 << 56)).to_bytes(8, 'little'), *(((1 << bit) | attached).to_bytes(8, 'little') for bit in (58, 59, 60))):
            with self.assertRaises(ValueError):
                require_writable(raw)

    def test_direct_rpm_is_bounded_and_zero_restores_baseline(self):
        for rpm in ('0', '800', '1400', '3000'):
            self.assertEqual(float(rpm), bounded_rpm(rpm))
        for rpm in ('-1', '799', '3001', 'nan', 'inf'):
            with self.assertRaises(ValueError):
                bounded_rpm(rpm)

    def test_corrupt_baselines_cannot_override_safe_settings(self):
        validate_baseline(TRIMS)
        for values in ({}, {**TRIMS, '/unexpected': 1}, {**TRIMS, next(iter(TRIMS)): math.nan},
                       {**TRIMS, next(iter(TRIMS)): 2.0}):
            with self.assertRaises(ValueError):
                validate_baseline(values)
