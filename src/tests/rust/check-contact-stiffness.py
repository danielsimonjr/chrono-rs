"""Check the current SMC columns in the mixed historical and corrected contact fixture."""

import argparse
import csv
import math
from pathlib import Path

parser = argparse.ArgumentParser(description=__doc__)
parser.add_argument("generated", type=Path, help="CSV from core-contact-objects.sh")
parser.add_argument("--refresh", action="store_true", help="update only the corrected SMC fields")
args = parser.parse_args()
fixture = Path(__file__).resolve().parents[3] / "rust/tests/core-contact-objects.csv"


def rows(path):
    with path.open(newline="") as stream:
        return list(csv.reader(stream))


def check(name, actual, expected, tolerance):
    assert len(actual) == len(expected), name
    reference = list(map(float, expected))
    scale = max(1., *map(abs, reference))
    for j, (v, w) in enumerate(zip(map(float, actual), reference)):
        assert math.isfinite(v) and abs(v - w) <= tolerance * scale, (name, j, v, w)


saved = rows(fixture)
fresh = rows(args.generated)
assert len(saved) == len(fresh) == 359
for kind, count in [("1", 24), ("9", 12)]:
    assert sum(r[0] == kind for r in saved) == count
for i, (old, new) in enumerate(zip(saved, fresh)):
    assert old[0] == new[0] and len(old) == len(new), i
    if old[0] == "1":
        assert len(old) == 831
        check((i, "inputs and forces"), new[:87], old[:87], 1e-12)
        # Keep the archived Q, K, R and combined block for compiled_quirks.
        for name, actual, independent, size, tol in [
            ("Q", 87, 99, 12, 1e-11),
            ("K", 111, 399, 144, 1e-7),
            ("R", 255, 543, 144, 1e-7),
        ]:
            values = new[actual:actual + size]
            check((i, name, "independent"), values, new[independent:independent + size], tol)
            if args.refresh:
                old[independent:independent + size] = values
            check((i, name, "fixture"), values, old[independent:independent + size], tol)
    elif old[0] == "9":
        assert len(old) == 34
        check((i, "step inputs"), new[:-12], old[:-12], 1e-13)
        if args.refresh:
            old[-12:] = new[-12:]
        check((i, "stiff step"), new[-12:], old[-12:], 4e-11)
if args.refresh:
    with fixture.open("w", newline="") as stream:
        csv.writer(stream, lineterminator="\n").writerows(saved)
print("Checked 24 SMC contacts and 12 stiff steps")
