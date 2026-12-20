"""Compare the two free movers and both interfaces in mesh-rounded-drop.sh."""
import argparse
import csv
import itertools
import math
from pathlib import Path

PAIRS = ("sphere-box", "sphere-cylinder", "capsule-cylinder", "sphere-sphere",
         "sphere-capsule", "capsule-capsule", "capsule-box")
STEPS = 128


def traces(path):
    with path.open(newline="") as stream:
        reader = csv.reader(stream)
        for pair, mu, reverse in itertools.product(PAIRS, (0, 0.5), (0, 1)):
            rows = []
            for step in range(STEPS):
                key = pair, mu, reverse, step
                line = next(reader, [])
                if not line or line[0] != pair:
                    raise ValueError((path, key, "missing or out of order"))
                row = [pair, *map(float, line[1:])]
                if tuple(row[:4]) != key or len(row) < 38 or not all(map(math.isfinite, row[1:])):
                    raise ValueError((path, key, "invalid step"))
                count, iterations = row[36:38]
                if count not in range(21) or len(row) != 38 + 12 * count:
                    raise ValueError((path, key, "contact count", count))
                if iterations not in (range(1, 301) if count else [1]):
                    raise ValueError((path, key, "iterations", iterations))
                rows.append(row)
            yield rows
        if next(reader, None) is not None:
            raise ValueError((path, "extra rows"))


def validate(rows, cohesive=False):
    # Only the upper interface can accelerate B beyond gravity. The
    # summed momentum change cancels both sides of its contact impulse.
    velocities = [(0.125, 0, -0.375), (0, 0, -0.75)]
    together = loaded = contacts = iterations = 0
    for row in rows:
        key = row[:4]
        interfaces = {}
        for k in range(38, len(row), 12):
            ids = tuple(row[k:k + 2])
            if ids not in ((0, 1), (1, 2)) or abs(math.hypot(*row[k + 9:k + 12]) - 1) > 1e-14:
                raise ValueError((key, "invalid interface or normal", ids))
            # When the shifted cone points upward, its lowest vertical
            # impulse is the projection of its tensile tip onto Z.
            nx, ny, nz = row[k + 9:k + 12]
            if cohesive and nz < row[1] * math.hypot(nx, ny):
                raise ValueError((key, ids, "cone permits unbounded downward impulse"))
            interfaces[ids] = interfaces.get(ids, 0.) + nz
        for body, start in enumerate((4, 17)):
            v = row[start + 7:start + 10]
            impulse = [2 * (x - y - g / 256) for x, y, g in zip(v, velocities[body], (0, 0, -9.81))]
            if math.dist(impulse, row[30 + 3 * body:33 + 3 * body]) > 1e-9:
                raise ValueError((key, body, "momentum change", impulse, row[30:36]))
            velocities[body] = v
        floor = row[32] + row[35]
        top = row[35]
        for ids, impulse in [((0, 1), floor), ((1, 2), top)]:
            capacity = interfaces.get(ids, 0) / 256 if cohesive else 0.
            if impulse < -capacity - 1e-9 or (ids not in interfaces and abs(impulse) > 1e-9):
                raise ValueError((key, ids, "unsupported impulse", impulse))
        together += len(interfaces) == 2
        loaded += min(floor, top) > 1e-9
        contacts += int(row[36])
        iterations += int(row[37])
    if not loaded:
        raise ValueError((rows[0][:3], "no simultaneous impulse"))
    return contacts, iterations, together, loaded


def compare(ref, native, wasm):
    for expected, actual, web in zip(ref, native, wasm):
        key = expected[:4]
        if actual != web:
            raise ValueError((key, "native and Wasm differ"))
        if expected[36:] != actual[36:]:
            raise ValueError((key, "contact count, iterations or ordered geometry", expected[36:40], actual[36:40]))
        for start in (4, 17):
            if (actual[start:start + 3] != expected[start:start + 3]
                    or actual[start + 7:start + 13] != expected[start + 7:start + 13]):
                raise ValueError((key, start, "position, velocity or spin"))
            q = expected[start + 3:start + 7]
            length = math.hypot(*q)
            if abs(length - 1) > 1e-14 or math.dist(actual[start + 3:start + 7], [x / length for x in q]) > 1e-15:
                raise ValueError((key, start, "orientation"))
        if actual[30:36] != expected[30:36]:
            raise ValueError((key, "impulse", actual[30:36], expected[30:36]))


def fixture(rows):
    # Each step stores the BB iteration count followed by the lower ID
    # of each contact (0 floor, 1 direct). Store the final states in full.
    schedule = []
    for row in rows:
        sequence = "".join(str(int(i)) for i in row[38::12])
        schedule.append(f"{int(row[37])}:{sequence}")
    pair, mu, reverse = rows[0][:3]
    return [pair, f"{mu:g}", int(reverse), " ".join(schedule), *rows[-1][4:30]]


def main(folder, output, cohesive):
    sources = [traces(folder / filename) for filename in ("cpp.csv", "native.csv", "wasm.csv")]
    totals = []
    fixtures = []
    tension = at_limit = 0
    for ref, native, wasm in zip(*sources, strict=True):
        stats = validate(ref, cohesive)
        compare(ref, native, wasm)
        if cohesive:
            tension += sum(min(row[32] + row[35], row[35]) < -1e-9 for row in ref)
            at_limit += sum(row[37] == 300 for row in ref)
        totals.append(stats)
        fixtures.append(fixture(ref))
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
    parser.add_argument("--cohesive", action="store_true", help="allow 1/256 N s of tension per contact")
    args = parser.parse_args()
    main(args.folder, args.fixture, args.cohesive)
