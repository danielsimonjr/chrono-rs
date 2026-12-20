"""Compare all moving bodies and both interfaces in mesh-rounded-drop.sh."""
import argparse
import csv
import itertools
import math
from pathlib import Path

PAIRS = ("sphere-box", "sphere-cylinder", "capsule-cylinder", "sphere-sphere",
         "sphere-capsule", "capsule-capsule", "capsule-box")
STEPS = 128


class Layout:
    def __init__(self, mobile=False):
        self.mobile = mobile
        bodies = 3 if mobile else 2
        self.impulse = 4 + 13 * bodies
        self.states = range(4, self.impulse, 13)
        self.count = self.impulse + 3 * bodies
        self.hits = self.count + 2


def cases(filtered):
    for pair, mu in itertools.product(PAIRS, (0, 0.5)):
        for variant in range(12 if filtered and pair == "sphere-capsule" else 2):
            yield pair, mu, variant


def traces(path, layout, filtered):
    with path.open(newline="") as stream:
        reader = csv.reader(stream)
        for pair, mu, variant in cases(filtered):
            rows = []
            for step in range(STEPS):
                key = pair, mu, variant, step
                line = next(reader, [])
                if not line or line[0] != pair:
                    raise ValueError((path, key, "missing or out of order"))
                row = [pair, *map(float, line[1:])]
                if tuple(row[:4]) != key or len(row) < layout.hits or not all(map(math.isfinite, row[1:])):
                    raise ValueError((path, key, "invalid step"))
                count, iterations = row[layout.count:layout.hits]
                if count not in range(21) or len(row) != layout.hits + 12 * count:
                    raise ValueError((path, key, "contact count", count))
                if iterations not in (range(1, 301) if count else [1]):
                    raise ValueError((path, key, "iterations", iterations))
                rows.append(row)
            yield rows
        if next(reader, None) is not None:
            raise ValueError((path, "extra rows"))


def validate(rows, layout, cohesive, filtered):
    # In a stack the probe impulses sum to the floor impulse. With
    # mutual contact disabled each probe receives only its floor impulse.
    pairs = ((0, 1), (0, 2) if filtered else (1, 2))
    velocities = [(0.125, 0, -0.375), (0, 0, -0.75)]
    if layout.mobile:
        velocities.append((0, 0, 0))
    first = layout.impulse
    together = loaded = contacts = iterations = 0
    for row in rows:
        key = row[:4]
        interfaces = {}
        for k in range(layout.hits, len(row), 12):
            ids = tuple(row[k:k + 2])
            if ids not in pairs or abs(math.hypot(*row[k + 9:k + 12]) - 1) > 1e-14:
                raise ValueError((key, "invalid interface or normal", ids))
            # When the shifted cone points upward, its lowest vertical
            # impulse is the projection of its tensile tip onto Z.
            nx, ny, nz = row[k + 9:k + 12]
            if cohesive and nz < row[1] * math.hypot(nx, ny):
                raise ValueError((key, ids, "cone permits unbounded downward impulse"))
            interfaces[ids] = interfaces.get(ids, 0.) + nz
        for body, start in enumerate(layout.states):
            v = row[start + 7:start + 10]
            impulse = [2 * (x - y - g / 256) for x, y, g in zip(v, velocities[body], (0, 0, -9.81))]
            if math.dist(impulse, row[first + 3 * body:first + 3 * (body + 1)]) > 1e-9:
                raise ValueError((key, body, "momentum change", impulse, row[first:layout.count]))
            velocities[body] = v
        if layout.mobile:
            total = [sum(row[first + axis:layout.count:3]) for axis in range(3)]
            if math.hypot(*total) > 1e-9:
                raise ValueError((key, "unbalanced contact impulses", total))
        top = row[first + 5]
        floor = row[first + 2] if filtered else row[first + 2] + top
        for ids, impulse in zip(pairs, (floor, top)):
            capacity = interfaces.get(ids, 0) / 256 if cohesive else 0.
            if impulse < -capacity - 1e-9 or (ids not in interfaces and abs(impulse) > 1e-9):
                raise ValueError((key, ids, "unsupported impulse", impulse))
        together += len(interfaces) == 2
        loaded += min(floor, top) > 1e-9
        contacts += int(row[layout.count])
        iterations += int(row[layout.count + 1])
    if not loaded:
        raise ValueError((rows[0][:3], "no simultaneous impulse"))
    return contacts, iterations, together, loaded


def compare(ref, native, wasm, layout):
    for expected, actual, web in zip(ref, native, wasm, strict=True):
        key = expected[:4]
        if actual != web:
            raise ValueError((key, "native and Wasm differ"))
        if expected[layout.count:] != actual[layout.count:]:
            detail = slice(layout.count, layout.hits + 2)
            raise ValueError((key, "contact count, iterations or ordered geometry", expected[detail], actual[detail]))
        for start in layout.states:
            if (actual[start:start + 3] != expected[start:start + 3]
                    or actual[start + 7:start + 13] != expected[start + 7:start + 13]):
                raise ValueError((key, start, "position, velocity or spin"))
            q = expected[start + 3:start + 7]
            length = math.hypot(*q)
            if abs(length - 1) > 1e-14 or math.dist(actual[start + 3:start + 7], [x / length for x in q]) > 1e-15:
                raise ValueError((key, start, "orientation"))
        if actual[layout.impulse:layout.count] != expected[layout.impulse:layout.count]:
            raise ValueError((key, "impulse", actual[layout.impulse:layout.count], expected[layout.impulse:layout.count]))


def fixture(rows, layout):
    # Each step stores the BB iteration count followed by the upper probe
    # index of each contact (0 for A, 1 for B). Store the final states in full.
    schedule = []
    for row in rows:
        sequence = "".join(str(int(i) - 1) for i in row[layout.hits + 1::12])
        schedule.append(f"{int(row[layout.count + 1])}:{sequence}")
    pair, mu, variant = rows[0][:3]
    return [pair, f"{mu:g}", int(variant), " ".join(schedule), *rows[-1][4:layout.impulse]]


def main(folder, output, cohesive, mobile, filtered):
    layout = Layout(mobile or filtered)
    sources = [traces(folder / filename, layout, filtered) for filename in ("cpp.csv", "native.csv", "wasm.csv")]
    totals = []
    fixtures = []
    tension = at_limit = 0
    for ref, native, wasm in zip(*sources, strict=True):
        stats = validate(ref, layout, cohesive, filtered)
        compare(ref, native, wasm, layout)
        if cohesive:
            z = layout.impulse + 2
            tension += sum(min(row[z] + row[z + 3], row[z + 3]) < -1e-9 for row in ref)
            at_limit += sum(row[layout.count + 1] == 300 for row in ref)
        totals.append(stats)
        fixtures.append(fixture(ref, layout))
        print(*ref[0][:3], *stats)
    if cohesive:
        if not tension:
            raise ValueError("Cohesive stacks never carried tension")
        print("Steps with tension, steps at iteration limit:", tension, at_limit)
    if output:
        with output.open("w", newline="") as stream:
            csv.writer(stream, lineterminator="\n").writerows(fixtures)
    print("Steps, contacts, iterations, simultaneous contact steps, simultaneous impulse steps:",
          len(totals) * STEPS, *map(sum, zip(*totals)))


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("folder", type=Path)
    parser.add_argument("--fixture", type=Path, help="write the compact CI reference from cpp.csv")
    mode = parser.add_mutually_exclusive_group()
    mode.add_argument("--filtered", action="store_true", help="both probes contact only the free floor")
    mode.add_argument("--mobile", action="store_true", help="include the free floor as a third mover")
    mode.add_argument("--cohesive", action="store_true", help="allow 1/256 N s of tension per contact")
    args = parser.parse_args()
    main(args.folder, args.fixture, args.cohesive, args.mobile, args.filtered)
