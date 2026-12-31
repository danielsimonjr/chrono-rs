#!/usr/bin/env python3
"""Usage: compare-vsg.py OUT FIXTURES. Compare the images of vsg-offscreen.sh with the recorded llvmpipe images.

Times, flags and vertex buffers are exact. A color channel can differ by one level, as in rust/tests/vsg_offscreen.rs.
The depth of perspective.csv is not compared: it depends on the subpixel rounding of the GPU, and
rust/gpu/tests/render.rs compares it with a bound for that rounding.
"""

import csv
import pathlib
import sys

PIXELS = 32 * 16
# Output, fixture, and the column of the first pixel (None for a table without pixels).
TABLES = [("cpp.csv", "vsg-offscreen.csv", 4), ("wave.csv", "vsg-wave-pixels.csv", 2),
          ("perspective.csv", "vsg-perspective.csv", 5), ("buffers.csv", "vsg-buffers.csv", None)]


def read(path):
    with open(path, newline="") as stream:
        return [[float(v) for v in row] for row in csv.reader(stream)]


def differs(a, b):
    return any(abs(x - y) > 1 for x, y in zip(int(a).to_bytes(4, "little"), int(b).to_bytes(4, "little")))


def main():
    out, fixtures = map(pathlib.Path, sys.argv[1:3])
    failures = 0
    for name, fixture, first in TABLES:
        actual, expected = read(out / name), read(fixtures / fixture)
        if [len(r) for r in actual] != [len(r) for r in expected]:
            print(f"{name}: another shape than {fixture}")
            failures += 1
            continue
        for i, (a, b) in enumerate(zip(actual, expected)):
            exact = len(b) if first is None else first
            if a[:exact] != b[:exact]:
                print(f"{name} row {i}: different values before the pixels")
                failures += 1
            if first is not None:
                count = sum(map(differs, a[first:first + PIXELS], b[first:first + PIXELS]))
                if count:
                    print(f"{name} row {i}: {count} of {PIXELS} pixels differ by more than 1")
                    failures += 1
        print(f"{name}: compared {len(actual)} rows")
    return 1 if failures else 0


if __name__ == "__main__":
    sys.exit(main())
