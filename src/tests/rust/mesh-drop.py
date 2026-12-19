"""Compare uninterrupted swept-mesh drops from Chrono, native Rust and Wasm."""
import argparse
import csv
import math
from pathlib import Path


def read(path, max_hits):
    with path.open(newline="") as stream:
        rows = [list(map(float, row)) for row in csv.reader(stream)]
    assert len(rows) == 1024, path
    for i, row in enumerate(rows):
        scene, step = divmod(i, 256)
        assert len(row) >= 18, (path, i)
        assert row[:3] == [scene // 2 * 0.5, scene % 2, step], (path, i)
        assert all(map(math.isfinite, row)), (path, i)
        assert row[16] in range(max_hits + 1) and len(row) == 18 + 10 * row[16], (path, i)
        assert row[17] in range(301), (path, i)
    return rows


def square_order(rows, step):
    # The plate stays almost horizontal. Identify its corners by quadrant
    # relative to the pre-step center, using the moving witness coordinates.
    cx, cy = rows[step - 1][3:5]
    vertex = {(False, False): 0, (False, True): 1, (True, True): 2, (True, False): 3}
    return [vertex[x > cx, y > cy] for x, y in zip(rows[step][22::10], rows[step][23::10])]


def compare(folder, seam, square, tilt=False):
    if tilt:
        max_hits = 16
        expected = [(129, 270, 0), (136, 334, 0), (68, 142, 0), (73, 152, 0)]
    elif square:
        max_hits = 16
        expected = [(97, 388, 0), (97, 388, 0), (165, 440, 37), (152, 422, 38)]
    elif seam:
        max_hits = 8
        expected = [(97, 291, 0), (97, 291, 0), (163, 354, 49), (163, 354, 49)]
    else:
        max_hits = 3
        expected = [(97, 291, 0), (97, 291, 0), (162, 336, 60), (155, 323, 39)]
    reference = read(folder / "drop.csv", max_hits)
    native = read(folder / "native.csv", max_hits)
    wasm = read(folder / "wasm.csv", max_hits)
    for i, (ref, a, b) in enumerate(zip(reference, native, wasm)):
        assert a == b, (i, "native and Wasm differ")
        # Chrono invokes the solver even when there are no constraint rows.
        assert a[17] == (ref[17] if ref[16] else 0), (i, "iterations")
        assert a[16] == ref[16] and a[18:] == ref[18:], (i, "ordered geometry")
        assert a[3:6] == ref[3:6] and a[10:16] == ref[10:16], (i, "body motion")
        # Chrono exports the raw quaternion, the ports expose a unit rotation.
        assert max(abs(a[j] - ref[j]) for j in range(6, 10)) < 1e-14, (i, "orientation")
    for scene, target in enumerate(expected):
        rows = reference[256 * scene:256 * (scene + 1)]
        active = [r for r in rows if r[16]]
        counts = len(active), sum(int(r[16]) for r in active), sum(r[17] == 300 for r in active)
        assert counts == target and active[0][2] == (24 if tilt else 29), (scene, counts)
        if tilt:
            # The right edge touches first. The next impact loads just the
            # left edge without friction, or all four corners with friction.
            assert square_order(rows, 24) == [3, 2], (scene, "tilted impact")
            step, order = (55, [0, 1]) if scene < 2 else (56, [3, 2, 0, 1])
            assert active[1][2] == step and square_order(rows, step) == order, (scene, "second impact")
            if scene == 1:
                # The floor witnesses remain fixed as the plate moves across them.
                assert rows[198][16] == 4 and rows[197][19::10] == rows[198][19::10]
                assert rows[197][22::10] != rows[198][22::10]
        elif square:
            assert square_order(rows, 29) == [3, 2, 0, 1], (scene, "impact order")
            if scene == 2:
                # At step 153 only two child pairs keep their manifolds,
                # even though there are no hits. At 156 all pairs separate.
                assert rows[153][16] == rows[156][16] == 0
                for step in (154, 155):
                    assert square_order(rows, step) == [0, 1, 2, 3], (scene, step, "retained pairs")
                assert square_order(rows, 157) == [3, 2, 0, 1], (scene, "fresh pairs")
        elif seam:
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
    mode = parser.add_mutually_exclusive_group()
    mode.add_argument("--seam", action="store_true", help="check the indexed two-triangle floor")
    mode.add_argument("--square", action="store_true", help="check a two-triangle plate on the split floor")
    mode.add_argument("--tilt", action="store_true", help="check a two-triangle plate tilted 0.08 radians around Y")
    args = parser.parse_args()
    compare(args.folder, args.seam, args.square, args.tilt)
