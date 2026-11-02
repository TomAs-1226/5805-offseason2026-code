import math
import unittest
from shot_tuning import bounded_rpm, hub_range, require_writable, validate_baseline, wait_saved, TRIMS, POINT_KEYS, point_updates, require_alliance, successful_scoring_rpm, KEYS, SCORE_TRIM, SCORE_OFFSET, restored_baseline


class ShotPracticeTest(unittest.TestCase):
    def test_legacy_baseline_restores_zero_offset_and_new_baseline_restores_its_saved_offset(self):
        old = {k: v for k, v in TRIMS.items() if k not in (SCORE_TRIM, SCORE_OFFSET)}
        restored = restored_baseline(old)
        self.assertEqual(0., restored[SCORE_OFFSET])
        self.assertEqual(1., restored[SCORE_TRIM])
        self.assertEqual(old, {k: v for k, v in restored.items() if k in old})
        self.assertEqual(TRIMS, restored_baseline(TRIMS))

    def test_force_shot_with_fixed_distance_cannot_become_a_measured_normal_shot_point(self):
        rows = [{KEYS[4]: 'FORCE_SCORE', KEYS[0]: 1300.},
                {KEYS[4]: 'SCORE', KEYS[0]: 1450.},
                {KEYS[4]: 'FALLBACK_SCORE', KEYS[0]: 1470.}]
        self.assertEqual(1460., successful_scoring_rpm(rows))
        self.assertIsNone(successful_scoring_rpm(rows[:1]))

    def test_arbitrary_point_saves_measured_range_without_double_applying_trims(self):
        values = {**TRIMS, **{key: 0. for key in POINT_KEYS}}
        values['/Catalyst/Numbers/Shooter/RpmTrim'] = 1.1
        values['/Catalyst/Numbers/Shooter/NearRpmTrim'] = .95
        values['/Catalyst/Numbers/Shooter/FarRpmTrim'] = 1.05
        values[SCORE_TRIM] = 1555./1560.
        updates = point_updates(1.9558, 1450., values.get)
        weight = (1.9558-1.42)/(4.92-1.42)
        multiplier = 1.1*(.95*(1-weight)+1.05*weight)*(1555./1560.)
        self.assertEqual(1.9558, updates[POINT_KEYS[0]])
        self.assertAlmostEqual(1450., updates[POINT_KEYS[1]]*multiplier+values[SCORE_OFFSET])
        values.update(updates)
        self.assertEqual(set(updates), set(point_updates(1.9608, 1500., values.get)))

    def test_full_or_missing_point_slots_and_invalid_measurements_preserve_saved_table(self):
        values = {**TRIMS, **{key: 0. for key in POINT_KEYS}}
        for i in range(4):
            values[POINT_KEYS[2*i]], values[POINT_KEYS[2*i+1]] = 1.+i, 1400.+100*i
        for distance, target in ((5., 1500.), (.5, 1500.), (math.nan, 1500.), (2., 0.), (2., None)):
            with self.assertRaises(ValueError):
                point_updates(distance, target, values.get)
        with self.assertRaises(ValueError):
            point_updates(1.9558, 1450., TRIMS.get)

    def test_tuning_requires_matching_driver_station_alliance(self):
        require_alliance('blue', {'/DriverStation/IsRedAlliance': False}.get)
        require_alliance('red', {'/DriverStation/IsRedAlliance': True}.get)
        for alliance, values in (('red', {'/DriverStation/IsRedAlliance': False}), ('blue', {})):
            with self.assertRaises(ValueError):
                require_alliance(alliance, values.get)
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
        validate_baseline({k: v for k, v in TRIMS.items() if k != SCORE_TRIM})
        for values in ({}, {**TRIMS, '/unexpected': 1}, {**TRIMS, next(iter(TRIMS)): math.nan},
                       {**TRIMS, next(iter(TRIMS)): 2.0}):
            with self.assertRaises(ValueError):
                validate_baseline(values)
