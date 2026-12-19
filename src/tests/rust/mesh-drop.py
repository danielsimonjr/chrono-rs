"""Compare uninterrupted swept-mesh drops from Chrono, native Rust and Wasm."""
import argparse
import csv
import math
from pathlib import Path


def read(path):
    with path.open(newline="") as stream:
        rows = [list(map(float, row)) for row in csv.reader(stream)]
    assert len(rows) == 1024, path
    for i, row in enumerate(rows):
        scene, step = divmod(i, 256)
        assert row[:3] == [scene // 2 * 0.5, scene % 2, step], (path, i)
        assert all(map(math.isfinite, row)), (path, i)
        assert row[16] in range(4) and len(row) == 18 + 10 * row[16], (path, i)
        assert row[17] in range(301), (path, i)
    return rows


def compare(folder):
    reference = read(folder / "drop.csv")
    native = read(folder / "native.csv")
    wasm = read(folder / "wasm.csv")
    for i, (ref, a, b) in enumerate(zip(reference, native, wasm)):
        assert a == b, (i, "native and Wasm differ")
        # Chrono invokes the solver even when there are no constraint rows.
        assert a[17] == (ref[17] if ref[16] else 0), (i, "iterations")
        assert a[16] == ref[16] and a[18:] == ref[18:], (i, "ordered geometry")
        assert a[3:6] == ref[3:6] and a[10:16] == ref[10:16], (i, "body motion")
        # Chrono exports the raw quaternion, the ports expose a unit rotation.
        assert max(abs(a[j] - ref[j]) for j in range(6, 10)) < 1e-14, (i, "orientation")
    for scene, expected in enumerate([(97, 291, 0), (97, 291, 0), (162, 336, 60), (155, 323, 39)]):
        rows = reference[256 * scene:256 * (scene + 1)]
        active = [r for r in rows if r[16]]
        counts = len(active), sum(int(r[16]) for r in active), sum(r[17] == 300 for r in active)
        assert active[0][2] == 29 and counts == expected, (scene, counts)
        print("scene", scene, "active steps, contacts, solves at limit", counts)
    print("Matched 1,024 steps with 1,241 contacts and 511 active solves on both targets.")


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("folder", type=Path, nargs="?", default=Path("."))
    compare(parser.parse_args().folder)
