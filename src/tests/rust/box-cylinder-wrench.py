"""Check the optional M113 idler sweep from vehicle-cosim-tracked-steps.sh."""

import csv
import math
import sys
from collections import Counter
from pathlib import Path


def wrench(rows, center):
    """Sum the forces on the idler and moments about its pre-step COM."""
    loads = []
    for row in rows:
        # C rows give the force on B in world coordinates.
        if row[0] == 89:
            point = row[2:5]
            force = [-v for v in row[12:15]]
        elif row[1] == 89:
            point = row[5:8]
            force = row[12:15]
        else:
            continue
        x, y, z = (a - b for a, b in zip(point, center))
        u, v, w = force
        loads.append(force + [y * w - z * v, z * u - x * w, x * v - y * u])
    return [math.fsum(column) for column in zip(*loads)]


def read(path, scale, initial):
    with path.open(newline="") as stream:
        data = list(csv.reader(stream))

    def rows(kind, n=1):
        return [list(map(float, r[2:])) for r in data if r[:2] == [kind, str(n)]]

    state = rows("B")
    if [b[0] for b in state] != list(range(154)) or (initial and initial != state):
        raise ValueError(f"{path}: inconsistent pre-step state")
    initial[:] = state
    center = state[89][1:4]
    q = state[89][4:8]
    expected = q.copy()
    for i, target in [(1, -2.451058868619425e-8), (3, 1.6242901458265034e-8)]:
        expected[i] += scale * (target - q[i])
    if rows("Q") != [[89] + expected] or (scale and expected == q):
        raise ValueError(f"{path}: wrong idler perturbation")

    contacts = rows("C")
    # Join both world witnesses to the manifold. Do not infer the child
    # from the lateral coordinate or from pointer equality of its shape.
    points = [r[2:] for r in rows("I") if r[:2] == [1, 1]]
    hits = [r for r in contacts if r[:2] == [89, 123] and r[2:8] in points]
    if len(points) != 1 or len(hits) != 1:
        raise ValueError(f"{path}: missing or ambiguous child (1, 1) contact")
    target = hits[0]
    pairs = Counter(tuple(r[:2]) for r in rows("C", 2))
    if not pairs:
        raise ValueError(f"{path}: no contacts at label 2")
    return target, wrench([target], center), wrench(contacts, center), pairs


def compare(label, reference, other, corrected):
    a, target, net, pairs = reference
    b, moved_target, moved_net, moved_pairs = other
    errors = [abs(a[11] - b[11]), math.dist(a[2:5], b[2:5]), math.dist(a[5:8], b[5:8])]
    for before, after in [(target, moved_target), (net, moved_net)]:
        errors.extend([math.dist(before[:3], after[:3]), math.dist(before[3:], after[3:])])
    print(label, "depth, point A/B (m), target and net force (N), moment (N m):",
          *errors, "next contacts:", sum(pairs.values()), sum(moved_pairs.values()))
    # Report stock sensitivity without requiring a defect in future builds.
    if not all(map(math.isfinite, errors)):
        raise ValueError(f"{label}: non-finite difference")
    if corrected and (max(errors[:3]) > 1e-7 or max(errors[3:]) > 1e-5 or pairs != moved_pairs):
        raise ValueError(f"{label}: idler contact, wrench or subsequent pairs changed")


def main(directory, scales):
    initial = []
    stock = read(directory / "legacy-rotate0.csv", 0, initial)
    compare("legacy", stock, read(directory / "legacy-rotate2.csv", 1, initial), False)
    baseline = read(directory / "face-rotate0.csv", 0, initial)
    compare("face", baseline, read(directory / "face-rotate2.csv", 1, initial), True)
    for scale in scales:
        moved = read(directory / f"face-scale{scale}.csv", float(scale), initial)
        compare(f"face {scale}", baseline, moved, True)


if __name__ == "__main__":
    main(Path(sys.argv[1]), sys.argv[2:])
