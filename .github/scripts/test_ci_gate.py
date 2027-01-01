"""Unit tests for ci-gate.py. Run: python -m unittest discover -s .github/scripts"""
import importlib.util
import os
import pathlib
import unittest
from unittest import mock

SCRIPT = pathlib.Path(__file__).with_name("ci-gate.py")
ENV = {"GH_TOKEN": "unused", "REPO": "owner/name", "SHA": "0" * 40}


def load_gate():
    spec = importlib.util.spec_from_file_location("ci_gate", SCRIPT)
    gate = importlib.util.module_from_spec(spec)
    with mock.patch.dict(os.environ, ENV):
        spec.loader.exec_module(gate)
    return gate


def make_run(workflow_id, name, path, event, conclusion, status="completed"):
    return {
        "id": workflow_id,
        "workflow_id": workflow_id,
        "name": name,
        "path": path,
        "event": event,
        "status": status,
        "conclusion": conclusion,
        "run_number": 1,
        "run_attempt": 1,
    }


CI_PATH = ".github/workflows/ci.yml"
COPILOT_PATH = "dynamic/agents/copilot-pull-request-reviewer"


class DynamicRunsTest(unittest.TestCase):
    def evaluate(self, *runs):
        """Evaluate the listed runs through newest_runs(), without network access."""
        gate = load_gate()

        def fake_api(path, method="GET", body=None):
            return {"jobs": []} if "/jobs?" in path else {"workflow_runs": list(runs)}

        with mock.patch.object(gate, "api", fake_api):
            return gate.evaluate()

    def test_failed_copilot_run_is_ignored(self):
        state, failed, waiting, passed = self.evaluate(
            make_run(1, "Running Copilot Code Review", COPILOT_PATH, "dynamic", "failure"),
            make_run(2, "CI", CI_PATH, "pull_request", "success"),
        )
        self.assertEqual((state, failed, waiting, passed), ("success", [], [], ["CI"]))

    def test_path_or_event_alone_excludes_a_run(self):
        for path, event in ((COPILOT_PATH, "pull_request"), ("other", "dynamic")):
            with self.subTest(path=path, event=event):
                state, _, waiting, passed = self.evaluate(
                    make_run(1, "Agent", path, event, None, status="in_progress"),
                    make_run(2, "CI", CI_PATH, "pull_request", "success"),
                )
                self.assertEqual((state, waiting, passed), ("success", [], ["CI"]))

    def test_failed_ci_run_still_fails(self):
        state, failed, _, _ = self.evaluate(
            make_run(1, "CI", CI_PATH, "pull_request", "failure"),
        )
        self.assertEqual((state, failed), ("failure", ["CI: failure"]))


if __name__ == "__main__":
    unittest.main()
