"""Compare free trajectories and individual steps driven from Chrono states."""
import argparse
import csv
import math
from pathlib import Path


def impulse(row):
    # Integrate gravity separately to recover the net contact impulse from
    # the change of momentum of the two-kilogram moving body.
    return [2 * (row[24+i] - row[11+i] + g / 256) for i, g in enumerate((0, 0, 9.81))]


def tangent(row):
    return [j - n * row[41] for j, n in zip(impulse(row), row[38:41])]


def read(path, mu, seam):
    width = 53 if seam else 43
    with path.open(newline="") as stream:
        rows = csv.reader(stream)
        header = next(rows)
        values = [list(map(float, row)) for row in rows]
    assert len(header) == width and len(values) == 2048, path
    for i, row in enumerate(values):
        case, step = divmod(i, 256)
        assert len(row) == width and all(map(math.isfinite, row)), (path, i)
        assert row[:4] == [case // 4, case // 2 % 2, case % 2 / 64, step], (path, i)
        assert row[30] in range(3 if seam else 2), (path, i)
        j = impulse(row)
        if seam:
            # Neither individual normal represents the combined reaction.
            assert abs(math.hypot(*j) - row[51]) < 1e-9, (path, i)
            assert abs(j[2] - row[52]) < 1e-9, (path, i)
            if row[30] < 2:
                assert not any(row[41:51]), (path, i)
            if not row[30]:
                assert not any(row[31:]), (path, i)
            continue
        normal = sum(v * n for v, n in zip(j, row[38:41]))
        assert abs(j[2] - row[42]) < 1e-9 and abs(normal - row[41]) < 1e-9, (path, i)
        assert row[41] >= -1e-9 and math.hypot(*tangent(row)) <= mu * row[41] + 1e-9, (path, i)
        if not row[30]:
            assert not any(row[31:]), (path, i)
    return values


def delta(a, b):
    return max(abs(x - y) for x, y in zip(a, b))


def errors(ref, row):
    # Both signs of a quaternion encode the same rotation.
    q = ref[20:24]
    rot = min(delta(q, row[20:24]), delta([-v for v in q], row[20:24]))
    seam = len(ref) == 53
    end = 51 if seam else 41
    vector = impulse if seam else tangent
    return [
        delta(ref[17:20], row[17:20]), rot,
        delta(ref[24:27], row[24:27]), delta(ref[27:30], row[27:30]),
        delta(ref[31:end], row[31:end]) if ref[30] and row[30] else 0.,
        delta(ref[end:], row[end:]), delta(vector(ref), vector(row)),
    ]


def compare(ref, data, label, driven):
    failures = []
    for start in range(0, len(ref), 256):
        peak = [0.] * 7
        first = None
        mismatches = hits = 0
        geometry = None
        for i in range(start, start + 256):
            r, row = ref[i], data[i]
            initial = r[4:17] if driven or i == start else data[i-1][17:30]
            assert delta(initial, row[4:17]) <= 1e-12, (label, i, "initial state")
            change = errors(r, row)
            peak = list(map(max, peak, change))
            hits += int(row[30])
            mismatches += int(row[30] != r[30])
            if geometry is None and (mismatches or change[4] > 1e-12):
                geometry = i - start
            if first is None and (mismatches or max(change) > 1e-9 or change[4] > 1e-12):
                first = i - start
        print(label, start // 256, hits, mismatches, first, *(f"{v:.3g}" for v in peak))
        if first is not None:
            failures.append((label, start // 256, first, geometry))
    return failures


def compare_restarts(folder, reference, mu):
    ref = read(reference / "flight.csv", mu, True)

    def iterations(path, port=False):
        with path.open(newline="") as stream:
            rows = csv.reader(stream)
            header = ["scene", "step", "count", "iterations"]
            if port:
                header.append("continuous_iterations")
            assert next(rows) == header
            data = [list(map(int, row)) for row in rows]
        assert len(data) == len(ref)
        for i, row in enumerate(data):
            assert row[:3] == [*divmod(i, 256), ref[i][30]], (path, i)
            assert len(row) == len(header) and 0 <= row[3] <= 300
        # Chrono still invokes BB without contacts. Rust skips that solve.
        return [row[3] for row in data if row[2]]

    expected = iterations(reference / "iterations.csv")
    assert len(expected) == (1414 if mu == 0.5 else 1282)
    for target in ("native", "wasm"):
        data = read(folder / f"{target}-step.csv", mu, True)
        peak = 0.
        for i, (a, b) in enumerate(zip(ref, data)):
            assert a[4:14] == b[4:14] and a[30] == b[30], (target, i)
            # Reading back world spin from the C++ derivative can round again.
            error = max(delta(a[14:17], b[14:17]), *errors(a, b))
            assert error <= 1e-14, (target, i, error)
            peak = max(peak, error)
        assert iterations(folder / f"{target}-iterations.csv", True) == expected, target
        print(target, len(data), "restarts, peak error", peak,
              len(expected), "matching iteration counts")


def compare_continuous(folder, reference, mu, ref):
    expected = {}
    with reference.open(newline="") as stream:
        for row in csv.reader(stream):
            if float(row[0]) != mu:
                continue
            scene, step, count, iterations = map(int, row[1:5])
            assert (scene, step) not in expected and 1 <= iterations <= 300
            expected[scene, step] = (count, iterations)
    assert len(expected) == (1414 if mu == 0.5 else 1282)
    for target in ("native", "wasm"):
        data = read(folder / f"{target}-free.csv", mu, True)
        failures = compare(ref, data, f"{target}-free", False)
        assert not failures, failures
        with (folder / f"{target}-iterations.csv").open(newline="") as stream:
            rows = csv.DictReader(stream)
            for i, (r, a, stats) in enumerate(zip(ref, data, rows, strict=True)):
                key = divmod(i, 256)
                assert (int(stats["scene"]), int(stats["step"])) == key
                assert (a[30], int(stats["continuous_iterations"])) == expected.get(key, (0, 0)), key
                # The public quaternion is normalized. Positions, linear
                # velocities and world spin must match the raw C++ trace.
                assert r[17:20] == a[17:20] and r[24:30] == a[24:30], (target, key)
        print(target, len(data), "continuous steps,", len(expected), "matching active solves")


def main(folder, mu, seam, geometry_only, cross_exact, restart_reference=None, continuous_reference=None):
    ref = read(folder / "flight.csv", mu, seam)
    counts = {
        0: [34, 232, 47, 232, 110, 232, 136, 232],
        0.5: [64, 232, 50, 232, 103, 232, 100, 232],
        1/32: [57, 232, 49, 232, 76, 232, 66, 232],
    }
    if seam:
        counts = {
            0: [116, 462, 116, 462, 138, 462, 138, 462],
            1/32: [110, 462, 110, 462, 141, 462, 141, 462],
            0.5: [159, 462, 159, 462, 156, 462, 156, 462],
        }
        doubles = {0: 1052, 1/32: 1068, 0.5: 1064}
        assert sum(row[30] == 2 for row in ref) == doubles[mu]
    for start, count in enumerate(counts[mu]):
        scene = ref[256 * start:256 * (start + 1)]
        assert sum(r[30] for r in scene) == count
        assert all(a[17:30] == b[4:17] for a, b in zip(scene, scene[1:]))
    if continuous_reference:
        assert seam and mu, "use --seam-slide or --seam-friction"
        return compare_continuous(folder, continuous_reference, mu, ref)
    if restart_reference:
        assert seam and mu, "use --seam-slide or --seam-friction"
        return compare_restarts(folder, restart_reference, mu)
    if mu and not seam:
        loaded = [r for r in ref if r[41] > 1e-9]
        capped = sum(abs(math.hypot(*tangent(r)) - mu * r[41]) < 1e-9 for r in loaded)
        print(f"mu={mu} loaded={len(loaded)} at_limit={capped}")
        assert 0 < capped < len(loaded)
        if mu == 1/32:
            assert capped > 0.9 * len(loaded)
    if not cross_exact:
        print("run scene contacts count_diffs first_diff position rotation velocity spin witness impulse",
              "net_xyz" if seam else "tangent")
    failures = []
    for mode in (["step"] if geometry_only else ["step", "free"]):
        native = read(folder / f"native-{mode}.csv", mu, seam)
        wasm = read(folder / f"wasm-{mode}.csv", mu, seam)
        if cross_exact:
            # The last two fields are load summaries. In particular the JS
            # reporter uses Math.hypot, independent of the Wasm simulation.
            for i, (a, b) in enumerate(zip(native, wasm)):
                if a[:-2] != b[:-2]:
                    column = next(j for j, (x, y) in enumerate(zip(a, b)) if x != y)
                    raise SystemExit(f"{mode} row {i} field {column}: {a[column]} != {b[column]}")
            print(f"{mode}: {len(native)} identical state and contact records across targets")
            continue
        for name, data in [("native", native), ("wasm", wasm)]:
            failures.extend(compare(ref, data, f"{name}-{mode}", mode == "step"))
        failures.extend(compare(native, wasm, f"cross-{mode}", mode == "step"))
    if geometry_only:
        print("Checking restarted contact count and ordered geometry only. Dynamics are diagnostic.")
        failures = [f for f in failures if f[3] is not None]
    if failures:
        raise SystemExit(f"Failed scenes (run, scene, first difference, first geometry difference): {failures}")


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("folder", type=Path, nargs="?", default=Path("."))
    check = parser.add_mutually_exclusive_group()
    check.add_argument("--cross-exact", action="store_true",
                       help="compare native and Wasm state and geometry exactly, independently of C++ dynamics")
    check.add_argument("--geometry-only", action="store_true",
                        help="check ordered witnesses at C++ poses without asserting solver parity")
    check.add_argument("--continuous-reference", type=Path,
                       help="check continuous motion and BB iteration counts against mesh-bb.sh bb.csv")
    check.add_argument("--restart-reference", type=Path,
                       help="compare fresh worlds against mesh-restart.sh friction or slide directory")
    mode = parser.add_mutually_exclusive_group()
    for flag, friction, shared in [
        ("--friction", 0.5, False), ("--slide", 1/32, False), ("--seam", 0, True),
        ("--seam-friction", 0.5, True), ("--seam-slide", 1/32, True),
    ]:
        mode.add_argument(flag, dest="scene", action="store_const", const=(friction, shared))
    args = parser.parse_args()
    main(args.folder, *(args.scene or (0, False)), args.geometry_only, args.cross_exact, args.restart_reference, args.continuous_reference)
