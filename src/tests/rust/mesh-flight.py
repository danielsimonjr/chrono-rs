"""Compare free trajectories and individual steps driven from Chrono states."""
import csv
import math
from pathlib import Path
import sys


def read(path):
    with path.open(newline="") as stream:
        rows = csv.reader(stream)
        header = next(rows)
        values = [list(map(float, row)) for row in rows]
    assert len(header) == 43 and len(values) == 2048, path
    for i, row in enumerate(values):
        case, step = divmod(i, 256)
        assert len(row) == 43 and all(map(math.isfinite, row)), (path, i)
        assert row[:4] == [case // 4, case // 2 % 2, case % 2 / 64, step], (path, i)
        assert row[30] in (0, 1), (path, i)
        # Check vertical momentum independently of the reference trace.
        assert abs(2 * (row[26] - row[13] + 9.81 / 256) - row[42]) < 1e-9, (path, i)
        if not row[30]:
            assert not any(row[31:]), (path, i)
    return values


def delta(a, b):
    return max(abs(x - y) for x, y in zip(a, b))


def errors(ref, row):
    # Both signs of a quaternion encode the same rotation.
    q = ref[20:24]
    rot = min(delta(q, row[20:24]), delta([-v for v in q], row[20:24]))
    return [
        delta(ref[17:20], row[17:20]), rot,
        delta(ref[24:27], row[24:27]), delta(ref[27:30], row[27:30]),
        delta(ref[31:41], row[31:41]) if ref[30] and row[30] else 0.,
        delta(ref[41:], row[41:]),
    ]


def compare(ref, data, label, driven):
    for start in range(0, len(ref), 256):
        peak = [0.] * 6
        first = None
        mismatches = hits = 0
        for i in range(start, start + 256):
            r, row = ref[i], data[i]
            initial = r[4:17] if driven or i == start else data[i-1][17:30]
            assert delta(initial, row[4:17]) <= 1e-12, (label, i, "initial state")
            change = errors(r, row)
            peak = list(map(max, peak, change))
            hits += int(row[30])
            mismatches += int(row[30] != r[30])
            if first is None and (mismatches or max(change) > 1e-9 or change[4] > 1e-12):
                first = i - start
        print(label, start // 256, hits, mismatches, first, *(f"{v:.3g}" for v in peak))
        assert first is None, (label, "scene", start // 256, "first difference", first, peak)


def main(folder):
    ref = read(folder / "flight.csv")
    for start, count in enumerate([34, 232, 47, 232, 110, 232, 136, 232]):
        scene = ref[256 * start:256 * (start + 1)]
        assert sum(r[30] for r in scene) == count
        assert all(a[17:30] == b[4:17] for a, b in zip(scene, scene[1:]))
    print("run scene contacts count_diffs first_diff position rotation velocity spin witness impulse")
    for mode in ["step", "free"]:
        native = read(folder / f"native-{mode}.csv")
        wasm = read(folder / f"wasm-{mode}.csv")
        for name, data in [("native", native), ("wasm", wasm)]:
            compare(ref, data, f"{name}-{mode}", mode == "step")
        compare(native, wasm, f"cross-{mode}", mode == "step")


if __name__ == "__main__":
    main(Path(sys.argv[1] if len(sys.argv) > 1 else "."))
