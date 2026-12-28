"""Check how the lavapipe runner handles incomplete or abnormal child processes."""

import json
from pathlib import Path
import subprocess
import tempfile
import unittest
from unittest.mock import patch

import lifecycle


class LifecycleTest(unittest.TestCase):
    def setUp(self):
        scratch = tempfile.TemporaryDirectory()
        self.addCleanup(scratch.cleanup)
        self.out = Path(scratch.name)

    def test_reports(self):
        for serial, report, exit_code, status in [
            (False, b"running 0 tests", 0, "missing_report"),
            (False, b"LIFECYCLE unavailable 5", 0, "no_adapter"),
            (False, b"LIFECYCLE completed 60 60 0", 0, "no_overlap"),
            (True, b"LIFECYCLE completed 60 60 1", 0, "bad_count"),
            (False, b"LIFECYCLE completed 60 59 5", 0, "bad_count"),
            (False, b"LIFECYCLE completed 60 60 61", 0, "bad_count"),
            (False, b"LIFECYCLE completed 60 60 2", 101, "failure"),
            (False, b"LIFECYCLE completed 60 60 2", -11, "signal"),
            (True, b"LIFECYCLE completed 60 60 0", 0, "complete"),
            (False, b"LIFECYCLE completed 60 60 1", 0, "complete"),
        ]:
            with self.subTest(report=report, exit_code=exit_code, serial=serial):
                result = subprocess.CompletedProcess([], exit_code, stdout=report)
                with patch("lifecycle.subprocess.run", return_value=result):
                    record = lifecycle.run("test", serial, 1, 1, self.out)
                self.assertEqual(record["status"], status)
                if status == "signal":
                    self.assertEqual(record["signal"], "SIGSEGV")

    def test_timeout_keeps_output(self):
        with patch("lifecycle.subprocess.run", side_effect=subprocess.TimeoutExpired([], 1, b"started")):
            record = lifecycle.run("test", False, 2, 1, self.out)
        self.assertEqual(record["status"], "timeout")
        self.assertEqual((self.out / "transfer-2.log").read_bytes(), b"started")

    def test_denominator_and_bound(self):
        complete = dict(status="complete", opens=60, releases=60, overlap=50)
        for last in (complete, dict(status="signal")):
            with patch("lifecycle.run", side_effect=[dict(status="no_overlap"), complete, last]):
                summary = lifecycle.measure("test", False, 2, 1, self.out)
            self.assertEqual(summary["valid"], 2)
            self.assertEqual(summary["counts"]["no_overlap"], 1)
            rows = (self.out / "transfer.jsonl").read_text().splitlines()
            self.assertEqual([json.loads(row)["status"] for row in rows],
                             ["no_overlap", "complete", last["status"]])
            if last == complete:
                self.assertAlmostEqual(summary["zero_failure_upper_95"], 1 - 0.05 ** 0.5)
                self.assertEqual(summary["completed_releases"], 120)
            else:
                self.assertNotIn("zero_failure_upper_95", summary)
                self.assertEqual(summary["completed_releases"], 60)


if __name__ == "__main__":
    unittest.main()
