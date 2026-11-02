import contextlib
import io
import unittest
from unittest.mock import MagicMock, patch

import preflight


class AdvisoryPreflightTest(unittest.TestCase):
    def setUp(self):
        preflight.results.clear()

    def test_failure_findings_do_not_gate_cli(self):
        def disconnected(args):
            preflight.report("FAIL", "robot link", "disconnected")
        with patch.object(preflight, "check_robot", side_effect=disconnected), \
                patch.object(preflight, "check_camera"), contextlib.redirect_stdout(io.StringIO()) as output:
            self.assertEqual(0, preflight.main([]))
        self.assertIn("FAIL", output.getvalue())
        self.assertIn("ADVISORY (1 failing", output.getvalue())
        self.assertNotIn("NO-GO", output.getvalue())

    def test_diagnostic_exception_continues_other_checks(self):
        def camera(address):
            if address == "bad":
                raise ValueError("malformed camera result")
            preflight.report("PASS", "camera", address)
        with patch.object(preflight, "check_robot", side_effect=OSError("link lost")), \
                patch.object(preflight, "check_camera", side_effect=camera):
            findings = preflight.run_systems_check(cameras=["bad", "good"])
        self.assertEqual(["WARN", "WARN", "PASS"], [row[0] for row in findings])
        self.assertEqual("good", findings[-1][2])

    def test_repeat_checks_have_independent_snapshots(self):
        with patch.object(preflight, "check_robot", side_effect=lambda args:
                          preflight.report("FAIL", "robot link", "disconnected")):
            first = preflight.run_systems_check(cameras=[])
        with patch.object(preflight, "check_robot", side_effect=lambda args:
                          preflight.report("PASS", "robot link", "connected")):
            second = preflight.run_systems_check(cameras=[])
        self.assertEqual([("FAIL", "robot link", "disconnected")], first)
        self.assertEqual([("PASS", "robot link", "connected")], second)

    def test_missing_laptop_nt_library_is_advisory(self):
        with patch.object(preflight, "ntcore", None):
            findings = preflight.run_systems_check(cameras=[])
        self.assertEqual("WARN", findings[0][0])
        self.assertIn("pyntcore", findings[0][2])

    def test_empty_report_prints_and_exits_normally(self):
        with patch.object(preflight, "check_robot"), patch.object(preflight, "check_camera"), \
                contextlib.redirect_stdout(io.StringIO()) as output:
            self.assertEqual(0, preflight.main([]))
        self.assertIn("ADVISORY (0 failing", output.getvalue())

    def configured_team(self, payload):
        response = MagicMock()
        response.__enter__.return_value.read.return_value = payload
        with patch.object(preflight.urllib.request, "urlopen", return_value=response) as request:
            preflight.check_configured_team("10.58.5.2")
        request.assert_called_once_with("http://10.58.5.2:4800/api/team", timeout=1.0)
        return preflight.results[-1]

    def test_configured_team_5805_uses_authoritative_http(self):
        finding = self.configured_team(b'{"team_number":5805}')
        self.assertEqual("PASS", finding[0])
        self.assertIn("configured team 5805 (HTTP)", finding[2])

    def test_known_configured_team_mismatch_is_advisory(self):
        finding = self.configured_team(b'{"team_number":581}')
        self.assertEqual("WARN", finding[0])
        self.assertIn("configured team 581", finding[2])
        self.assertIn("expected 5805", finding[2])

    def test_unavailable_http_does_not_tell_user_to_change_legacy_zero(self):
        with patch.object(preflight.urllib.request, "urlopen", side_effect=OSError("unavailable")), \
                patch.object(preflight, "value", return_value=0) as legacy:
            preflight.check_configured_team("10.58.5.2")
        legacy.assert_not_called()
        finding = preflight.results[-1]
        self.assertEqual("INFO", finding[0])
        self.assertIn("configured team unknown", finding[2])
        self.assertNotIn("Set 5805", finding[2])

    def test_invalid_http_team_never_claims_mismatch(self):
        for payload in (b'{"team_number":true}', b'{"team_number":-1}',
                        b'{"team_number":5805.5}', b'{}', b'not json'):
            with self.subTest(payload=payload):
                finding = self.configured_team(payload)
                self.assertEqual("INFO", finding[0])
                self.assertIn("unknown", finding[2])


if __name__ == "__main__":
    unittest.main()
