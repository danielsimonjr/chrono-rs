"""Check both sides of the M113 exchange and compare fresh full-model runs."""
import csv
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

before = out / "before.csv"
after = out / "vehicle-cosim-tracked-steps.csv"
if before.is_file():
    # Same tolerances as vehicle_cosim_tracked_steps.rs, with aligned body and contact IDs.
    contacts = 0
    for i, (a, b) in enumerate(zip(rows(before), rows(after), strict=True), 1):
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
            assert math.dist(x[:-3], y[:-3]) <= 1e-14, (i, kind, "contact")
            assert math.dist(x[-3:], y[-3:]) <= 9e-11 * (1 + math.hypot(*x[-3:])), (i, kind, "force")
        else:
            tol = 4e-8 if kind == "S" else 9e-11
            assert all(math.isclose(l, r, rel_tol=tol, abs_tol=tol) for l, r in zip(x, y)), (i, kind)
    assert contacts > 0
    print(f"Compared {i} M113 reference rows, including {contacts} contacts")
