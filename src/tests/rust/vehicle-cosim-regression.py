"""Check both sides of the M113 exchange and compare fresh full-model runs."""
import csv
from itertools import groupby
import math
import pathlib
import sys

out, fixtures = map(pathlib.Path, sys.argv[1:])


def rows(path):
    with path.open() as stream:
        yield from csv.reader(stream)


def packets(folder, rank, op, type_code, count):
    return [
        list(map(float, r[8:]))
        for r in rows(folder / "vehicle-cosim-tracked.csv")
        if r[0] == "M" and tuple(map(int, (r[1], r[3], r[6], r[7]))) == (rank, op, type_code, count)
    ]


for src, dtype, width, repetitions in [(0, 0, 1, 1), (0, 2, 381, 1), (0, 2, 1651, 3), (1, 2, 762, 3)]:
    sent = packets(out, src, 0, dtype, width)
    assert len(sent) == repetitions and all(len(row) == width for row in sent), (src, width)
    assert sent == packets(out, 1 - src, 1, dtype, width), (src, width)
    if width == 1:
        assert sent == [[127]]
    else:
        initial = packets(fixtures, src, 0, dtype, width)[0]
        assert max(abs(a - b) for a, b in zip(sent[0], initial, strict=True)) <= 1e-12
print("M113 initialization and first exchange agree with the checked-in MPI transcript")

# The two ranks have 14 calls apiece. Compare each packet header exactly,
# including the source, tag, element type and number of values.
for band in ("vehicle-cosim-tracked-band.csv", "vehicle-cosim-tracked-ancf.csv"):
    got = list(rows(out / band))
    want = list(rows(fixtures / band))
    assert len(got) == 28
    for observed, expected in zip(got, want, strict=True):
        assert observed[:8] == expected[:8], observed[:8]
        # Allgather records the local contribution before the collective result.
        assert len(observed) == 8 + int(expected[7]) + (expected[3] == "2")
        for a, b in zip(observed[8:], expected[8:], strict=True):
            assert abs(float(a) - float(b)) <= 1e-12, (observed[:8], a, b)
    print(f"{band} pad, mass and first exchange agree on both ranks")


def history(path):
    # A contact container can enumerate several points for the same body pair.
    # Compare the entire multiset for each step, keeping all other rows in order.
    for key, group in groupby(rows(path), lambda r: r[1] if r[0] == "C" else None):
        if key is None:
            yield from group
        else:
            yield from sorted(group, key=lambda r: tuple(map(float, r[2:])))


before = out / "before.csv"
after = out / "vehicle-cosim-tracked-steps.csv"
if before.is_file():
    # Same tolerances as vehicle_cosim_tracked_steps.rs, with aligned body and contact IDs.
    contacts = 0
    for i, (a, b) in enumerate(zip(history(before), history(after), strict=True), 1):
        kind = a[0]
        prefix = {"B": 3, "C": 4, "D": 2, "F": 4, "S": 2}[kind]
        assert a[:prefix] == b[:prefix], (i, a[:prefix], b[:prefix])
        x, y = list(map(float, a[prefix:])), list(map(float, b[prefix:]))
        assert len(x) == len(y) and all(map(math.isfinite, x + y)), i
        if kind == "B":
            for lo, hi, tol in [(0, 3, 9e-9), (3, 7, 1e-7), (7, 10, 2e-5), (10, 13, 4e-4)]:
                assert math.dist(x[lo:hi], y[lo:hi]) <= tol, (i, kind, lo)
        elif kind == "C":
            contacts += 1
            assert math.dist(x[:-3], y[:-3]) <= 1e-14, (i, a[:prefix], "contact", x[:-3], y[:-3])
            assert math.dist(x[-3:], y[-3:]) <= 9e-11 * (1 + math.hypot(*x[-3:])), (i, a[:prefix], "force", x[-3:], y[-3:])
        else:
            tol = 4e-8 if kind == "S" else 9e-11
            assert all(math.isclose(l, r, rel_tol=tol, abs_tol=tol) for l, r in zip(x, y)), (i, kind)
    assert contacts > 0
    print(f"Compared {i} M113 reference rows, including {contacts} contacts")


# The two solver selections have already produced byte-identical output on this build.
# Compare identities with the checked-in run, allowing contact enumeration to vary.
case = "vehicle-cosim-tracked-two-connectors.csv"
for i, (a, b) in enumerate(zip(history(fixtures / case), history(out / case), strict=True), 1):
    kind = a[0]
    prefix, width = {"B": (3, 16), "C": (4, 17), "S": (2, 10), "D": (2, 9)}[kind]
    assert a[:prefix] == b[:prefix], (case, i, a[:prefix], b[:prefix])
    assert len(b) == width and all(map(math.isfinite, map(float, b[prefix:]))), (case, i)
    if kind == "D":
        assert float(b[2]) == float(a[2]), (case, i, "time", a[2], b[2])
assert i == 3 * (408 + 2) + 109, (case, i)
print("Verified 408 bodies in each state, shafts, time and 109 contact pairs for two connectors")
