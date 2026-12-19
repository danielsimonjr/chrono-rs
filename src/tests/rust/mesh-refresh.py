#!/usr/bin/env python3
"""Check Bullet's one-step mesh contact callbacks against C++ and Wasm.

Run from the checkout root for box and cylinder, keeping each shape's files
separate. For example, with a shared Chrono_core build and a release Wasm:

    bash src/tests/rust/mesh-box.sh build out/box --checkout
    bash src/tests/rust/mesh-refresh.sh build out/trace-box box
    python3 src/tests/rust/mesh-refresh.py box out/trace-box out/box
"""

import argparse
import csv
import math
import struct
from collections import Counter, defaultdict
from pathlib import Path


def f32(value):
    return struct.unpack("f", struct.pack("f", value))[0]


def rows(path):
    with path.open(newline="") as stream:
        yield from csv.DictReader(stream)


def check(shape, trace, comparison):
    stem = f"mesh-{shape}"
    original = comparison / f"{stem}.csv"
    raw = trace / "raw.csv"
    if raw.read_bytes() != original.read_bytes():
        raise ValueError(f"Instrumented {raw} differs from {original}")

    trials = list(rows(comparison / f"{stem}-comparison.csv"))
    events = defaultdict(list)
    for event in rows(trace / "trace.csv"):
        trial = int(event["trial"])
        assert 1 <= trial <= len(trials), trial
        assert int(event["ordinal"]) == len(events[trial]), trial
        events[trial].append(event)

    key = "eb" if shape == "box" else "ec"
    stats = [Counter(), Counter()]
    with raw.open(newline="") as stream:
        reader = csv.reader(stream)
        fields = next(reader)[:-1]  # Remaining columns repeat 11 values per hit.
        placements = list(reader)
    assert len(placements) == len(trials) == 2880
    for i, (row, expected) in enumerate(zip(placements, trials), 1):
        source = dict(zip(fields, row))
        label = f"{shape} trial {i} ({source['pose']})"
        assert source["pose"] == expected["pose"], label
        for field in ("sweep", "em", key, "bare", "reverse"):
            assert float(source[field]) == float(expected[field]), (label, field)
        margin = float(source["margin"])
        assert margin == float(expected["cppMargin"]) == float(expected["wasmMargin"]), label
        target = float(expected["cppTarget"])
        assert target == float(expected["wasmTarget"]), label
        sweep, em, ep = (float(source[field]) for field in ("sweep", "em", key))
        cutoff = target == em + ep
        counts = stats[cutoff]
        counts["placements"] += 1
        counts["started"] += len(events[i])
        reported = []

        # Bullet's breaking threshold uses float margins including envelopes.
        # Chrono instead promotes the two safe margins before adding them.
        threshold = f32(f32(0.3) * min(f32(sweep + em), f32(margin + ep)))
        report_margin = f32(sweep) + f32(margin)
        for event in events[i]:
            assert float(event["T"]) == threshold, label
            assert float(event["reportMargin"]) == report_margin, label
            initial = float(event["initial"])
            distance = float(event["refreshDistance"])
            drift2 = float(event["transverseSquared"])
            assert all(map(math.isfinite, (initial, distance, drift2))), label
            assert initial <= threshold and drift2 >= 0, label
            if distance > threshold:
                reason = "normal"
            elif drift2 > f32(threshold * threshold):
                reason = "transverse"
            else:
                reason = None

            # A survivor triggers the processed callback during collision and
            # again when Chrono reports contacts. Removed points trigger neither.
            assert int(event["ended"]) == int(reason is not None), label
            assert int(event["processed"]) == (0 if reason else 2), label
            if reason:
                counts[reason] += 1
                if not cutoff:
                    assert reason == "transverse" and threshold == 0, label
                continue
            counts["refreshed"] += 1
            if distance < report_margin:
                reported.append(distance + em + ep)
            else:
                counts["filtered"] += 1
                assert cutoff, label

        # Check every reported physical gap, including both sides of a seam.
        assert len(reported) == int(source["count"]) == int(expected["cppCount"]), label
        assert len(row) == len(fields) + 11 * len(reported), label
        assert sorted(reported) == sorted(map(float, row[len(fields)::11])), label
        if reported:
            assert min(reported) == float(expected["cppGap"]), label
        else:
            assert not expected["cppGap"], label
        wasm = int(expected["wasmCount"])
        assert 0 <= wasm <= 1 + int(source["seam"]), label
        # At exact cutoff the two engines can already differ before refresh.
        if not cutoff:
            assert len(events[i]) == wasm, (label, len(events[i]), wasm)
        counts["reported"] += len(reported)
        counts["wasm"] += wasm
        counts["countDifferences"] += len(reported) != wasm
        counts["presenceDifferences"] += bool(reported) != bool(wasm)

    assert [counts["placements"] for counts in stats] == [2624, 256]
    for category, counts in zip(("away", "cutoff"), stats):
        print(shape, category, dict(counts))


if __name__ == "__main__":
    parser = argparse.ArgumentParser(
        description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter
    )
    parser.add_argument("shape", choices=("box", "cylinder"))
    parser.add_argument("trace", type=Path, help="output directory of mesh-refresh.sh")
    parser.add_argument(
        "comparison", type=Path, help="output directory of mesh-box.sh or mesh-cylinder.sh"
    )
    args = parser.parse_args()
    if not __debug__:
        parser.error("Run Python with assertions enabled")
    check(args.shape, args.trace, args.comparison)
