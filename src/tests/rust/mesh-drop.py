"""Compare uninterrupted swept-mesh drops from Chrono, native Rust and Wasm."""
import argparse
import csv
import math
from pathlib import Path


def read(path, seam):
    with path.open(newline="") as stream:
        rows = [list(map(float, row)) for row in csv.reader(stream)]
    assert len(rows) == 1024, path
    for i, row in enumerate(rows):
        scene, step = divmod(i, 256)
        assert len(row) >= 18, (path, i)
        assert row[:3] == [scene // 2 * 0.5, scene % 2, step], (path, i)
        assert all(map(math.isfinite, row)), (path, i)
        assert row[16] in range(9 if seam else 4) and len(row) == 18 + 10 * row[16], (path, i)
        assert row[17] in range(301), (path, i)
    return rows


def compare(folder, seam):
    reference = read(folder / "drop.csv", seam)
    native = read(folder / "native.csv", seam)
    wasm = read(folder / "wasm.csv", seam)
    for i, (ref, a, b) in enumerate(zip(reference, native, wasm)):
        assert a == b, (i, "native and Wasm differ")
        # Chrono invokes the solver even when there are no constraint rows.
        assert a[17] == (ref[17] if ref[16] else 0), (i, "iterations")
        assert a[16] == ref[16] and a[18:] == ref[18:], (i, "ordered geometry")
        assert a[3:6] == ref[3:6] and a[10:16] == ref[10:16], (i, "body motion")
        # Chrono exports the raw quaternion, the ports expose a unit rotation.
        assert max(abs(a[j] - ref[j]) for j in range(6, 10)) < 1e-14, (i, "orientation")
    expected = [(97, 291, 0)] * 2
    expected.extend([(163, 354, 49)] * 2 if seam else [(162, 336, 60), (155, 323, 39)])
    for scene, target in enumerate(expected):
        rows = reference[256 * scene:256 * (scene + 1)]
        active = [r for r in rows if r[16]]
        counts = len(active), sum(int(r[16]) for r in active), sum(r[17] == 300 for r in active)
        assert counts == target and active[0][2] == 29, (scene, counts)
        if seam:
            # The upper floor face reports moving vertices 1 and 2 before
            # the lower face reports vertex 0, in either insertion order.
            x = rows[28][3]  # moving center just before the first contact
            assert active[0][19::10] == [x, x + 0.25, x - 0.25], (scene, "impact order")
            if scene >= 2:
                assert rows[30][16] == 1 and rows[30][18] == 0, (scene, "tangent contact")
        print("scene", scene, "active steps, contacts, solves at limit", counts)
    contacts = sum(int(r[16]) for r in reference)
    solves = sum(r[16] > 0 for r in reference)
    print(f"Matched {len(reference):,} steps with {contacts:,} contacts and {solves} active solves on both targets.")


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("folder", type=Path, nargs="?", default=Path("."))
    parser.add_argument("--seam", action="store_true", help="check the indexed two-triangle floor")
    args = parser.parse_args()
    compare(args.folder, args.seam)
