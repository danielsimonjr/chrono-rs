"""Exercise the reports with an independent Cargo project, including its failure path."""

import json
import os
from pathlib import Path
import subprocess
import tempfile
import unittest
from unittest.mock import patch

import portability


class Portability(unittest.TestCase):
    def test_real_cargo_exit(self):
        with tempfile.TemporaryDirectory() as root, patch.dict(os.environ, GITHUB_SHA="abc"):
            here = Path.cwd()
            os.chdir(root)
            try:
                Path("Cargo.toml").write_text('[package]\nname="probe"\nversion="0.1.0"\nedition="2021"\n')
                Path("tests").mkdir()
                for target in ["one", "two"]:
                    Path(f"tests/{target}.rs").write_text(
                        "#[test] fn same_name() {}\n#[test] #[ignore] fn later() {}\n"
                    )
                subprocess.run(["cargo", "generate-lockfile", "--offline"], check=True)
                out = Path("result")
                with patch.dict(os.environ, CARGO_TARGET_DIR=str(Path(root) / "target")):
                    self.assertEqual(portability.run(out, True), 0)
                    good = json.loads((out / "native.json").read_text())
                    self.assertEqual(len(good["tests"]), 4)
                    self.assertEqual(good["tests"]["tests/two.rs::later"], "ignored")
                    self.assertFalse(portability.compare(good, good, {})[1])
                    with Path("tests/one.rs").open("a") as stream:
                        stream.write('#[test] fn visible_failure() { panic!("probe"); }\n')
                    self.assertNotEqual(portability.run(out, True), 0)
                    bad = json.loads((out / "native.json").read_text())
                    self.assertEqual(bad["tests"]["tests/one.rs::visible_failure"], "FAILED")
                    self.assertEqual(bad["tests"]["tests/two.rs::same_name"], "ok")
                    report, failed = portability.compare(good, bad, {})
                    self.assertTrue(failed)
                    self.assertIn("tests/one.rs::visible_failure", report)
            finally:
                os.chdir(here)

    def test_windows_paths_and_truncation(self):
        lines = [
            r"Running tests\solver.rs (target\debug\deps\solver-00.exe)",
            "running 1 test", "test module::case ... ok\r\n",
            "test result: ok. 1 passed; 0 failed; 0 ignored; 0 measured; 0 filtered out",
        ]
        self.assertEqual(portability.collect(lines, 0)["tests"], {"tests/solver.rs::module::case": "ok"})
        self.assertTrue(portability.collect(lines[:-1], 0)["errors"])
        self.assertTrue(portability.collect(lines[:2] + lines[3:], 0)["errors"])

    def test_first_rig_divergence(self):
        with tempfile.TemporaryDirectory() as root:
            paths = [Path(root) / host / "native.json" for host in ("linux", "windows")]
            for path, value in zip(paths, ["2", "3"]):
                path.parent.mkdir()
                path.with_name("nsc-state.txt").write_text(f"0 1 1\n1 1 {value}\n2 1 9\n")
            result = portability.compare_granular(paths)
            self.assertIn("nsc-state Linux `1 1 2` Windows `1 1 3`", result)
            self.assertIn("nsc-pairs trace missing", result)

    def test_current_regression_targets(self):
        tests = Path(__file__).resolve().parents[1] / "tests"
        for row in portability.reports().values():
            source = (tests / (row["target"] + ".rs")).read_text(encoding="utf-8")
            self.assertIn(row["test"], source)


if __name__ == "__main__":
    unittest.main()
