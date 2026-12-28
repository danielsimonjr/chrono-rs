"""Run the ignored lifecycle test once per process, retaining all outcomes."""

import argparse
import collections
import json
import os
from pathlib import Path
import re
import signal
import subprocess
import sys


def run(binary, serial, index, timeout, out):
    command = [str(binary), "--ignored", "--exact", "device::lifecycle::transfer_and_release", "--nocapture"]
    env = dict(os.environ, CHRONO_RUN=str(index))
    env.pop("CHRONO_SERIAL_RELEASE", None)
    if serial:
        env["CHRONO_SERIAL_RELEASE"] = "1"
    record = dict(control=serial, attempt=index)
    try:
        result = subprocess.run(command, env=env, stdout=subprocess.PIPE, stderr=subprocess.STDOUT, timeout=timeout)
        log = result.stdout
        record["exit"] = result.returncode
        completed = re.search(rb"^LIFECYCLE completed (\d+) (\d+) (\d+)\s*$", log, re.M)
        if result.returncode < 0:
            record.update(status="signal", signal=signal.Signals(-result.returncode).name)
        elif result.returncode:
            record.update(status="failure")
        elif b"LIFECYCLE unavailable " in log:
            record.update(status="no_adapter")
        elif not completed:
            record.update(status="missing_report")
        else:
            opens, releases, overlap = map(int, completed.groups())
            record.update(opens=opens, releases=releases, overlap=overlap)
            if (opens, releases) != (60, 60) or overlap > releases or (serial and overlap):
                record.update(status="bad_count")
            elif not serial and not overlap:
                record.update(status="no_overlap")
            else:
                record.update(status="complete")
    except subprocess.TimeoutExpired as error:
        record.update(status="timeout")
        log = error.stdout or b""
    if index == 1 or record["status"] != "complete":
        prefix = "control" if serial else "transfer"
        (out / f"{prefix}-{index}.log").write_bytes(log)
    return record


def measure(binary, serial, requested, timeout, out):
    counts = collections.Counter()
    opened = released = overlaps = 0
    with (out / ("control.jsonl" if serial else "transfer.jsonl")).open("w") as stream:
        for index in range(1, requested + max(3, requested // 20) + 1):
            record = run(binary, serial, index, timeout, out)
            print(json.dumps(record), file=stream, flush=True)
            status = record["status"]
            counts[status] += 1
            if status == "complete":
                opened += record["opens"]
                released += record["releases"]
                overlaps += record["overlap"]
            if index % 50 == 0:
                print(f"control={serial} attempted={index} counts={dict(counts)}", flush=True)
            if counts["complete"] + counts["signal"] == requested:
                break
            # A broken harness or an absent adapter cannot provide a rate.
            if status not in ("complete", "signal", "no_overlap") or counts["signal"] >= 3:
                break
    valid = counts["complete"] + counts["signal"]
    summary = dict(control=serial, requested=requested, valid=valid, counts=dict(counts),
                   completed_opens=opened, completed_releases=released, overlapping_releases=overlaps)
    if valid == requested and not counts["signal"]:
        summary["zero_failure_upper_95"] = 1 - 0.05 ** (1 / valid)
    print(json.dumps(summary, sort_keys=True), flush=True)
    return summary


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("binary", type=Path)
    parser.add_argument("output", type=Path)
    parser.add_argument("--runs", type=int, default=1000)
    parser.add_argument("--controls", type=int, default=20)
    parser.add_argument("--timeout", type=float, default=45)
    args = parser.parse_args()
    if min(args.runs, args.controls, args.timeout) <= 0:
        parser.error("runs, controls and timeout must be positive")
    args.output.mkdir(parents=True, exist_ok=True)
    summaries = [measure(args.binary.resolve(), serial, n, args.timeout, args.output)
                 for serial, n in [(True, args.controls), (False, args.runs)]]
    (args.output / "summary.json").write_text(json.dumps(summaries, indent=2) + "\n")
    if any(s["counts"].get("complete", 0) != s["requested"] for s in summaries):
        sys.exit("Incomplete or failed lifecycle measurements. Inspect the JSONL and process logs.")


if __name__ == "__main__":
    main()
