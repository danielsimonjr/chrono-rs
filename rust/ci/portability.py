"""Collect and compare libtest outcomes for one revision on two hosts (#364)."""

import argparse
import csv
import json
from itertools import zip_longest
import os
import re
import subprocess
import sys
from pathlib import Path

REPORTS = Path(__file__).with_name("windows-reports.tsv")


def reports():
    with REPORTS.open(encoding="utf-8", newline="") as stream:
        return {
            f"tests/{row['target']}.rs::{row['test']}": row
            for row in csv.DictReader(stream, delimiter="\t")
        }


def collect(lines, status):
    """Preserve target qualification, incomplete exits and ignored tests, including CRLF logs."""
    targets = {}
    tests = {}
    target = None
    failures = []
    for line in lines:
        line = line.strip().replace("\\", "/")
        match = re.fullmatch(r"Running (?:unittests )?(.+?\.rs) \(.+\)", line)
        if match or line.startswith("Doc-tests "):
            target = match[1] if match else line
            # Cargo may report a workspace-relative source path.
            target = target.removeprefix("rust/")
            if target in targets:
                failures.append(f"Duplicate target {target}")
            targets[target] = "incomplete"
            continue
        if not target:
            continue
        match = re.fullmatch(r"test (.+) \.\.\. (ok|FAILED|ignored)(?:, .*)?", line)
        if match:
            name = f"{target}::{match[1]}"
            if name in tests:
                failures.append(f"Duplicate test {name}")
            tests[name] = match[2]
        match = re.match(r"test result: (ok|FAILED)\. (\d+) passed; (\d+) failed; (\d+) ignored;", line)
        if match:
            targets[target] = match[1]
            count = sum(map(int, match.groups()[1:]))
            observed = sum(k.startswith(target + "::") for k in tests)
            if observed != count:
                failures.append(f"{target} reported {count} tests but captured {observed}")
    if not tests:
        failures.append("No tests reported")
    failures.extend(f"{name} did not finish" for name, state in targets.items() if state == "incomplete")
    return {"status": status, "targets": targets, "tests": tests, "errors": failures}


def math_inventory(out):
    """Over-approximate possible platform calls before tracing a failing replay."""
    calls = re.compile(r"(?:\.|f64::)(sin|cos|sin_cos|tan|asin|acos|atan|atan2|exp|ln|powf|hypot|cbrt)\s*\(")
    root = Path(__file__).resolve().parents[1]
    with (out / "math-candidates.tsv").open("w", encoding="utf-8", newline="") as stream:
        rows = csv.writer(stream, delimiter="\t")
        rows.writerow(["file", "line", "operation", "source"])
        for path in sorted((root / "src").rglob("*.rs")):
            for number, line in enumerate(path.read_text(encoding="utf-8").splitlines(), 1):
                for method in calls.findall(line.partition("//")[0]):
                    rows.writerow([path.relative_to(root).as_posix(), number, method, line.strip()])


def probe(full):
    return (not full and Path("rust/src").is_dir()
            and os.getenv("GITHUB_EVENT_NAME") == "workflow_dispatch"
            and os.getenv("GITHUB_REF") == "refs/heads/diagnostic/reverse48")


def run(out, full):
    out.mkdir(parents=True, exist_ok=True)
    if Path("rust/src").exists():
        math_inventory(out)
    cmd = ["cargo", "test", "--locked", "--no-fail-fast"]
    env = os.environ.copy()
    if probe(full):
        env["CHRONO_ROLLING_PROBE"] = "1"
        cmd.extend(["--test", "wheeled_reverse", "--test", "wheeled_parking"])
    elif not full:
        cmd.append("--lib")
        for target in sorted({row["target"] for row in reports().values()}):
            cmd.extend(["--test", target])
    print(" ".join(cmd), flush=True)
    with (out / "native.log").open("w", encoding="utf-8") as log:
        with subprocess.Popen(
            cmd, stdout=subprocess.PIPE, stderr=subprocess.STDOUT,
            encoding="utf-8", errors="replace", env={**env, "CARGO_TERM_COLOR": "never", "CHRONO_PORTABILITY_DIR": str(out.resolve())},
        ) as cargo:
            for line in cargo.stdout:
                log.write(line)
                print(line, end="")
    with (out / "native.log").open(encoding="utf-8") as log:
        result = collect(log, cargo.returncode)
    result["sha"] = os.environ.get("GITHUB_SHA")
    result["full"] = full
    result["rustc"] = subprocess.check_output(["rustc", "-vV"], text=True)
    (out / "native.json").write_text(json.dumps(result, indent=2, sort_keys=True), encoding="utf-8")
    return cargo.returncode or int(bool(result["errors"]))


def compare(left, right, witnesses):
    problems = []
    if not left["sha"] or left["sha"] != right["sha"] or left["full"] != right["full"]:
        problems.append("Different or missing revisions or suite selections")
    if left["rustc"].splitlines()[0] != right["rustc"].splitlines()[0]:
        problems.append("Different rustc versions")
    summary = ["## Native portability", "", f"Revision `{left['sha']}`", ""]
    for host, result in [("Linux", left), ("Windows", right)]:
        states = list(result["tests"].values())
        summary.append(f"- {host} had {states.count('ok')} passes, {states.count('FAILED')} failures, "
                       f"{states.count('ignored')} ignored tests and exit code {result['status']}.")
        problems.extend(f"{host} {problem}" for problem in result["errors"])
        if result["status"]:
            problems.append(f"{host} cargo exited with {result['status']}")
        for target, state in result["targets"].items():
            if state != "ok":
                problems.append(f"{host} {target} {state}")
    if set(left["targets"]) != set(right["targets"]):
        problems.append("Different target sets")
    summary.extend(["", "| Test | Linux | Windows | Historical observation |",
                    "| --- | --- | --- | --- |"])
    names = set(left["tests"]) | set(right["tests"]) | set(witnesses)
    for name in sorted(names):
        pair = [side["tests"].get(name, "missing") for side in (left, right)]
        if pair[0] != pair[1] or "FAILED" in pair or (name in witnesses and pair != ["ok", "ok"]):
            problems.append(f"{name} {' / '.join(pair)}")
        elif name not in witnesses:
            continue
        row = witnesses.get(name)
        history = f"{row['revision']} {row['reported_difference']}" if row else ""
        summary.append(f"| `{name}` | {pair[0]} | {pair[1]} | {history} |")
    if problems:
        summary.extend(["", "### Outstanding differences", ""])
        summary.extend(f"- {problem}" for problem in problems)
    return "\n".join(summary) + "\n", bool(problems)


def compare_granular(paths):
    lines = ["", "### First granular rig differences", ""]
    for kind in ("smc-state", "smc-pairs", "nsc-state", "nsc-pairs"):
        one, two = [path.with_name(kind + ".txt") for path in paths]
        if not one.exists() or not two.exists():
            lines.append(f"- {kind} trace missing")
            continue
        with one.open(encoding="utf-8") as a, two.open(encoding="utf-8") as b:
            for left, right in zip_longest(a, b, fillvalue="EOF"):
                if left != right:
                    lines.append(f"- {kind} Linux `{left.strip()}` Windows `{right.strip()}`")
                    break
            else:
                lines.append(f"- {kind} matched")
    return "\n".join(lines) + "\n"


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    action = parser.add_subparsers(dest="action", required=True)
    record = action.add_parser("run")
    record.add_argument("out", type=Path)
    record.add_argument("--full", action="store_true")
    diff = action.add_parser("compare")
    diff.add_argument("paths", type=Path, nargs=2)
    args = parser.parse_args()
    if args.action == "run":
        return run(args.out, args.full)
    left, right = [json.loads(path.read_text(encoding="utf-8")) for path in args.paths]
    witnesses = reports()
    if probe(left["full"]):
        witnesses = {k: v for k, v in witnesses.items() if v["target"] in ("wheeled_reverse", "wheeled_parking")}
    summary, failed = compare(left, right, witnesses)
    if probe(left["full"]):
        for case in ("reverse", "parking"):
            for mode in (7,):
                a, b = (p.with_name(f"{case}-{mode}.txt") for p in args.paths)
                if not a.exists() or not b.exists():
                    summary += f"- {case}-{mode} missing trace\n"
                    failed = True
                    continue
                x, y = [p.read_text(encoding="utf-8").splitlines() for p in (a, b)]
                summary += f"- Linux {x[-1]} Windows {y[-1]}\n"
                seen = set()
                for i, (u, v) in enumerate(zip_longest(x[:-1], y[:-1], fillvalue="missing")):
                    kind = u.split()[0]
                    if u != v and kind not in seen:
                        seen.add(kind)
                        summary += f"- {case}-{mode} row {i} Linux {u[:220]} Windows {v[:220]}\n"
    else:
        summary += compare_granular(args.paths)
    print(summary)
    if "GITHUB_STEP_SUMMARY" in os.environ:
        with open(os.environ["GITHUB_STEP_SUMMARY"], "a", encoding="utf-8") as stream:
            stream.write(summary)
    return int(failed)


if __name__ == "__main__":
    sys.exit(main())
