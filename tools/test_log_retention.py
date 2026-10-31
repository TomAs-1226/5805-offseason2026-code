import os
from pathlib import Path
import tempfile
import unittest
from unittest.mock import patch
import log_retention as retention


class RetentionTests(unittest.TestCase):
    def item(self, name, size, age, now=1000000):
        return retention.LogFile(Path('/home/systemcore/logs') / name, size, now-age, 1, 1)

    def test_budget_removes_oldest_closed_first(self):
        old = self.item('WPILIB_20261001_000000.wpilog', retention.GIB, 200000)
        newer = self.item('WPILIB_20261002_000000.wpilog', retention.GIB, 100000)
        active = self.item('WPILIB_20261008_000000.wpilog', retention.GIB, 10)
        self.assertEqual(retention.plan_cleanup([newer, active, old], set(), 1000000,
                                               2*retention.GIB), [old])

    def test_active_and_last_day_are_preserved_even_above_budget(self):
        opened = self.item('WPILIB_20261001_000000.wpilog', 3*retention.GIB, 200000)
        recent = self.item('2026-10-08_10-00-00.hoot', 3*retention.GIB, 20)
        self.assertEqual(retention.plan_cleanup([opened, recent], {str(opened.path)},
                                               1000000, 0), [])

    def test_event_day_frees_space_from_earlier_matches_but_keeps_the_latest(self):
        # CAMIS 2026-10-31: every log was under 24 h old and the disk filled to 5 MB free.
        earlier = self.item('WPILIB_20261031_173031_CAMIS_Q6.wpilog', retention.GIB // 2, 3 * 3600)
        latest = self.item('WPILIB_20261031_205615_CAMIS_Q22.wpilog', retention.GIB // 2, 3600)
        self.assertEqual(retention.plan_cleanup([earlier, latest], set(), 1000000, 0), [earlier])

    def test_space_floor_cleans_even_below_log_budget(self):
        old = self.item('WPILIB_20261001_000000.wpilog', retention.GIB, 100000)
        self.assertEqual(retention.plan_cleanup([old], set(), 1000000, 0), [old])

    def test_seven_day_expiry(self):
        old = self.item('WPILIB_20261001_000000.wpilog', 10, retention.MAX_AGE_SECONDS)
        self.assertEqual(retention.plan_cleanup([old], set(), 1000000, 2*retention.GIB), [old])

    def test_healthy_recent_history_is_kept(self):
        old = self.item('WPILIB_20261001_000000.wpilog', 10, 100000)
        self.assertEqual(retention.plan_cleanup([old], set(), 1000000, 2*retention.GIB), [])

    def test_future_timestamp_is_kept(self):
        future = self.item('WPILIB_20261001_000000.wpilog', 4*retention.GIB, -100)
        self.assertEqual(retention.plan_cleanup([future], set(), 1000000, 0), [])

    def test_scan_excludes_calibration_unknown_files_and_symlinks(self):
        with tempfile.TemporaryDirectory() as folder:
            root = Path(folder).resolve()
            for name in ['numbers-setup.properties', 'notes.wpilog', 'custom.hoot',
                         'WPILIB_20261008_000000.wpilog', 'can_s2_2026-10-08_10-00-00.hoot']:
                (root/name).write_text('data')
            self.assertEqual({f.path.name for f in retention.find_logs(root)},
                             {'WPILIB_20261008_000000.wpilog', 'can_s2_2026-10-08_10-00-00.hoot'})
            try:
                (root/'WPILIB_20261009_000000.wpilog').symlink_to(root/'notes.wpilog')
            except OSError:
                return  # Windows may require privilege to create symlinks.
            self.assertEqual(len(retention.find_logs(root)), 2)

    def test_modified_or_opened_candidate_is_not_removed(self):
        with tempfile.TemporaryDirectory() as folder:
            root=Path(folder).resolve()
            path=root/'WPILIB_20261008_000000.wpilog'; path.write_text('data')
            item=retention.find_logs(root)[0]
            self.assertTrue(retention.unchanged(item, root, set()))
            self.assertFalse(retention.unchanged(item, root, {str(path)}))
            path.write_text('growing recording')
            self.assertFalse(retention.unchanged(item, root, set()))

    def test_missing_root_fails_before_deletion(self):
        with tempfile.TemporaryDirectory() as folder:
            with self.assertRaises(ValueError):
                retention.find_logs(Path(folder)/'missing')

    def test_inaccessible_proc_fails_closed(self):
        proc=Path('/proc')
        def listing(path):
            if path == proc:
                return iter([proc/'123'])
            raise PermissionError('Cannot inspect active descriptors')
        with patch.object(Path, 'iterdir', listing):
            with self.assertRaises(PermissionError):
                retention.open_files(proc)

    @unittest.skipUnless(os.name == 'posix', 'Directory-fd deletion requires the target Linux OS')
    def test_actual_deletion_preserves_unrecognized_files(self):
        with tempfile.TemporaryDirectory() as folder:
            root=Path(folder).resolve()
            victim=root/'WPILIB_20261001_000000.wpilog'; victim.write_text('old log')
            protected=root/'numbers-setup.properties'; protected.write_text('calibration')
            item=retention.find_logs(root)[0]
            with patch.object(retention, 'open_files', return_value=set()):
                self.assertTrue(retention.remove_candidate(item, root))
            self.assertFalse(victim.exists())
            self.assertEqual(protected.read_text(), 'calibration')

    @unittest.skipUnless(os.name == 'posix', 'Directory-fd deletion requires the target Linux OS')
    def test_reopened_candidate_is_preserved_at_deletion(self):
        with tempfile.TemporaryDirectory() as folder:
            root=Path(folder).resolve()
            victim=root/'WPILIB_20261001_000000.wpilog'; victim.write_text('old log')
            item=retention.find_logs(root)[0]
            with patch.object(retention, 'open_files', return_value={str(victim)}):
                self.assertFalse(retention.remove_candidate(item, root))
            self.assertTrue(victim.exists())

    @unittest.skipUnless(os.name == 'posix', 'Directory-fd deletion requires the target Linux OS')
    def test_replaced_parent_symlink_cannot_redirect_deletion(self):
        with tempfile.TemporaryDirectory() as folder:
            base=Path(folder).resolve(); root=base/'logs'; root.mkdir()
            session=root/'session'; session.mkdir()
            victim=session/'WPILIB_20261001_000000.wpilog'; victim.write_text('old log')
            item=retention.find_logs(root)[0]
            outside=base/'outside'
            original=retention.unchanged
            def swap_after_check(*args):
                valid=original(*args)
                session.rename(outside); session.symlink_to(outside)
                return valid
            with patch.object(retention, 'open_files', return_value=set()), \
                    patch.object(retention, 'unchanged', side_effect=swap_after_check):
                self.assertFalse(retention.remove_candidate(item, root))
            self.assertEqual((outside/victim.name).read_text(), 'old log')


if __name__ == '__main__':
    unittest.main()
