import contextlib
import io
import json
import tempfile
import unittest
from pathlib import Path
from unittest.mock import patch
import camera_manifest as manifest
import multicamera_setup as setup


def disabled():
    return (1 << 61).to_bytes(8, 'little')


class CameraSetupTest(unittest.TestCase):
    def test_manifest_uses_unique_source_identities_and_preserves_rear(self):
        plan = manifest.cameras()
        self.assertEqual(['shooter', 'left', 'right'], [c['role'] for c in plan])
        self.assertEqual('10.58.5.13', plan[0]['address'])
        self.assertEqual(3, len({c['address'] for c in plan}))
        self.assertGreater(plan[1]['mount_canonical_nwu'][1], 0)
        self.assertLess(plan[2]['mount_canonical_nwu'][1], 0)

    def test_duplicate_address_fails_closed(self):
        source = manifest.SOURCE.read_text(encoding='utf-8').replace('10.58.5.11', '10.58.5.13')
        with self.assertRaises(ValueError):
            manifest.cameras(source)

    def test_all_dry_runs_make_zero_hardware_connections(self):
        with tempfile.TemporaryDirectory() as folder:
            path = Path(folder)/'patch.json'
            path.write_text(json.dumps({'exposure': 1}), encoding='utf-8')
            with patch.object(setup, 'request', side_effect=AssertionError('HTTP in dry run')), \
                    patch.object(setup, 'DisabledGuard', side_effect=AssertionError('NT in dry run')), \
                    contextlib.redirect_stdout(io.StringIO()):
                self.assertEqual(0, setup.main(['plan']))
                self.assertEqual(0, setup.main(['pipeline', '--camera', 'left', '--patch', str(path)]))
                self.assertEqual(0, setup.main(['restore-fieldmap', '--camera', 'right']))

    def test_disabled_guard_requires_fresh_attached_non_fms_state(self):
        setup.require_disabled(disabled(), .1, True)
        cases = [(None, .1, True), (disabled(), 1.01, True), (disabled(), -.1, True),
                 (disabled(), .1, False), ((0).to_bytes(8, 'little'), .1, True)]
        cases += [((int.from_bytes(disabled(), 'little') | (1 << bit)).to_bytes(8, 'little'), .1, True)
                  for bit in (58, 59, 60)]
        for raw, age, connected in cases:
            with self.subTest(raw=raw, age=age, connected=connected), self.assertRaises(ValueError):
                setup.require_disabled(raw, age, connected)

    def test_python_control_freshness_uses_pinned_clients_microseconds(self):
        self.assertEqual(.5, setup.control_age_seconds(2_000_000, 1_500_000))
        with self.assertRaises(ValueError):
            setup.require_disabled(disabled(), setup.control_age_seconds(2_000_000, 900_000), True)

    def test_unchanged_control_word_requires_advancing_fresh_disabled_robot_loop(self):
        witness = setup.DisabledLoopWitness()
        frame = lambda seq, enabled=False: json.dumps(
            dict(schemaVersion=1, sequence=seq, enabled=enabled))
        self.assertFalse(witness.observe(frame(10), .02, 1.0))
        self.assertFalse(witness.observe(frame(10), .02, 1.02))
        self.assertTrue(witness.observe(frame(11), .02, 1.04))
        setup.require_disabled(disabled(), 400, True, live_disabled=True)
        self.assertFalse(witness.observe(frame(11), .02, 1.30))
        self.assertFalse(witness.observe(frame(12, True), .02, 1.32))
        self.assertFalse(witness.observe(frame(13), .02, 1.34))
        self.assertTrue(witness.observe(frame(14), .02, 1.36))
        self.assertFalse(witness.observe(frame(15), .26, 1.38))
        for raw, age, connected in [(None, 0, True), (disabled(), -1, True),
                                    (disabled(), float('nan'), True), (disabled(), 4, False)]:
            with self.assertRaises(ValueError):
                setup.require_disabled(raw, age, connected, live_disabled=True)
        for bit in (58, 59, 60):
            raw = (int.from_bytes(disabled(), 'little') | (1 << bit)).to_bytes(8, 'little')
            with self.assertRaises(ValueError):
                setup.require_disabled(raw, 400, True, live_disabled=True)

    def test_loop_witness_rejects_malformed_enabled_stale_and_reset_snapshots(self):
        for bad in [None, '{}', '[]', '{',
                    '{"schemaVersion":1,"sequence":3,"enabled":"false"}',
                    '{"schemaVersion":1,"sequence":true,"enabled":false}']:
            witness = setup.DisabledLoopWitness()
            self.assertFalse(witness.observe(bad, .01, 1))
        witness = setup.DisabledLoopWitness()
        frame = lambda seq: json.dumps(dict(schemaVersion=1, sequence=seq, enabled=False))
        witness.observe(frame(10), .01, 1)
        self.assertTrue(witness.observe(frame(11), .01, 1.02))
        self.assertFalse(witness.observe(frame(1), .01, 1.04))
        self.assertTrue(witness.observe(frame(2), .01, 1.06))

    def test_partial_patch_rejects_unknown_mount_or_wrong_type(self):
        profile = {'exposure': 1, 'cameraPose': [0]*6}
        self.assertEqual({'exposure': 2}, setup.validate_patch({'exposure': 2}, profile))
        for patch_ in ({'unknown': 1}, {'cameraPose': [1]*6}, {'exposure': '2'}, {}):
            with self.assertRaises(ValueError):
                setup.validate_patch(patch_, profile)

    def test_identity_mismatch_stops_before_pipeline_or_hardware_read(self):
        with patch.object(setup, 'request', return_value={'name': 'limelight-other'}) as request:
            with self.assertRaises(ValueError):
                setup.inspect(manifest.cameras()[0], 0)
            self.assertEqual(1, request.call_count)

    def test_restore_map_keeps_real_tag_one_and_four_and_rejects_practice_edits(self):
        field = setup.verified_fieldmap()
        tags = {f['id']: f for f in field['fiducials']}
        self.assertEqual(32, len(tags))
        self.assertAlmostEqual(3.6074798, tags[1]['transform'][3])
        self.assertAlmostEqual(3.0413646, tags[4]['transform'][3])
        with tempfile.TemporaryDirectory() as folder:
            path = Path(folder)/'practice.fmap'
            path.write_text('{}', encoding='utf-8')
            with self.assertRaises(ValueError):
                setup.verified_fieldmap(path)

    def test_apply_sends_only_partial_patch_and_requires_equal_readback(self):
        for readback, success in ((2, True), (1, False)):
            with self.subTest(readback=readback), tempfile.TemporaryDirectory() as folder:
                patch_file = Path(folder)/'partial.json'
                patch_file.write_text('{"exposure":2}', encoding='utf-8')
                before = {'pipeline': {'exposure': 1, 'existing': 'preserved'}}
                after = {'pipeline': {'exposure': readback, 'existing': 'preserved'}}
                with patch.object(setup, 'OUT', Path(folder)/'snapshots'), \
                        patch.object(setup, 'DisabledGuard') as guard, \
                        patch.object(setup, 'inspect', side_effect=[before, after]), \
                        patch.object(setup, 'request') as request, contextlib.redirect_stdout(io.StringIO()):
                    argv = ['pipeline', '--camera', 'left', '--patch', str(patch_file), '--apply']
                    if success:
                        self.assertEqual(0, setup.main(argv))
                    else:
                        with self.assertRaises(ValueError):
                            setup.main(argv)
                    request.assert_called_once_with(manifest.cameras()[1], 'update-pipeline?flush=1', {'exposure': 2})
                    guard.return_value.check.assert_called_once()
                    guard.return_value.close.assert_called_once()
                    self.assertEqual(1, len(list((Path(folder)/'snapshots').glob('*-before.json'))))


if __name__ == '__main__':
    unittest.main()
