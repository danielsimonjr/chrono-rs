"""Check a host or CUDA run against the two-face fixture used by both ports."""

import csv
import math
import sys
from pathlib import Path


def rays(path):
    with path.open(newline="") as source:
        rows = [list(map(float, row)) for row in csv.reader(source)]
    if len(rows) != 24 or any(len(row) != 11 or not all(map(math.isfinite, row)) for row in rows):
        raise ValueError(f"{path} must contain 24 finite, eleven-field records")
    return rows


def compare(reference, actual):
    # Keep the same strict absolute bounds as scm.rs and scm.mjs.
    bounds = {32: 2e-9, 64: 1e-14}
    for i, (expected, result) in enumerate(zip(rays(reference), rays(actual)), start=1):
        bits = 32 if i <= 12 else 64
        if expected[0] != bits or result[:-1] != expected[:-1]:
            raise ValueError(f"row {i} differs in precision, query geometry or winning body")
        error = abs(result[-1] - expected[-1])
        if error >= bounds[bits]:
            raise ValueError(f"row {i} FP{bits} height error {error:g} must be below {bounds[bits]:g}")
    print(f"{actual} matched all 12 FP32 and 12 FP64 rays")


if __name__ == "__main__":
    root = Path(__file__).resolve().parents[3]
    compare(root / "rust/tests/scm-face-rays.csv", Path(sys.argv[1]))
