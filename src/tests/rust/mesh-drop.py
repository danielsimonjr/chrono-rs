"""Compare uninterrupted mesh drops from Chrono, native Rust and Wasm."""
import argparse
import csv
import math
from collections import Counter
from itertools import groupby
from pathlib import Path


DUAL_COUNTS = {
    "dual": [(97, 582, 0), (97, 582, 0), (173, 669, 62), (184, 630, 76)],
    "dual-late": [(107, 606, 0), (107, 606, 0), (207, 694, 83), (201, 676, 95)],
    "dual-split": [(185, 1468, 95), (179, 1467, 81), (183, 1471, 110), (179, 1393, 105)],
    "dual-split-late": [(206, 1537, 104), (202, 1492, 94), (203, 1516, 116), (204, 1474, 124)],
    "dual-append": [(215, 1546, 82), (215, 1614, 116), (214, 1561, 134), (217, 1593, 147)],
    "dual-append-late": [(216, 1609, 100), (218, 1644, 110), (216, 1555, 128), (213, 1614, 139)],
}

# Active (step, contacts, BB iterations) for friction 0 and 0.5, respectively.
# The insertion order changes the edge witnesses but not this schedule.
IMPACT_SOLVES = {
    "impact": ([(22, 3, 2)], [(22, 3, 2)]),
    "impact-spin": ([(22, 3, 6), (23, 2, 1)], [(22, 3, 43)]),
    "impact-edge": ([(22, 4, 104), (23, 3, 1)], [(22, 4, 125), (23, 3, 1)]),
    "impact-edge-spin": ([(22, 4, 13), (23, 3, 1)], [(22, 4, 89)]),
    "plates": ([(22, 6, 2)], [(22, 6, 2)]),
    "plates-spin": ([(22, 4, 2)], [(22, 4, 300)]),
    "plates-offset": ([(22, 4, 8), (23, 4, 1)], [(22, 4, 11)]),
    "plates-offset-spin": ([(22, 4, 300), (23, 2, 1)], [(22, 4, 300), (23, 4, 1)]),
}

# Active steps, contacts, solves at limit, total iterations, steps touching
# both interfaces, and steps transferring impulse at both interfaces.
STACK_COUNTS = {
    "stack": [(1, 6, 0, 265, 1, 1)] * 4,
    "stack-spin": [(2, 8, 0, 273, 2, 1)] * 2 + [(2, 7, 1, 555, 1, 1)] * 2,
    "stack-gravity": [(138, 465, 0, 566, 17, 15), (119, 402, 0, 550, 15, 15)] * 2,
    "stack-gravity-spin": [
        (211, 419, 0, 2040, 85, 74), (210, 433, 0, 2140, 80, 72),
        (170, 361, 34, 13818, 62, 51), (204, 432, 52, 19382, 62, 49),
    ],
    "stack-append": [(96, 297, 0, 383, 3, 3)] * 4,
    "stack-append-spin": [
        (196, 399, 0, 1957, 67, 57), (185, 392, 0, 2031, 80, 72),
        (185, 386, 36, 14248, 31, 27), (177, 358, 23, 10554, 37, 31),
    ],
    "mixed": [(2, 10, 0, 315, 2, 1)] * 2 + [(2, 9, 0, 346, 2, 1)] * 2,
    "mixed-spin": [(2, 8, 0, 274, 2, 1)] * 2 + [(2, 8, 1, 555, 1, 1)] * 2,
    "mixed-gravity": [
        (208, 450, 0, 2230, 84, 72), (207, 426, 0, 1986, 82, 66),
        (171, 334, 28, 12356, 39, 34), (186, 369, 33, 14073, 70, 62),
    ],
    "mixed-gravity-spin": [
        (211, 419, 0, 2040, 85, 74), (206, 426, 0, 2204, 93, 85),
        (160, 319, 23, 10730, 46, 40), (158, 330, 33, 12753, 47, 38),
    ],
    "mixed-late": [
        (8, 18, 0, 280, 0, 0), (8, 18, 0, 280, 0, 0),
        (8, 18, 0, 348, 0, 0), (8, 18, 0, 350, 0, 0),
    ],
    "mixed-late-spin": [
        (9, 19, 0, 289, 0, 0), (9, 19, 0, 289, 0, 0),
        (9, 14, 0, 400, 0, 0), (9, 14, 0, 403, 0, 0),
    ],
    "mixed-late-gravity": [
        (169, 356, 0, 1503, 23, 19), (168, 338, 0, 1375, 16, 14),
        (169, 334, 47, 16582, 18, 14), (168, 382, 55, 18978, 29, 26),
    ],
    "mixed-late-gravity-spin": [
        (159, 291, 0, 1336, 17, 13), (162, 308, 0, 1427, 20, 16),
        (140, 286, 26, 10449, 28, 25), (150, 308, 27, 11344, 33, 30),
    ],
    "interleaved": [
        (43, 100, 0, 353, 1, 1), (43, 100, 0, 353, 1, 1),
        (20, 26, 2, 1068, 0, 0), (20, 26, 1, 738, 0, 0),
    ],
    "interleaved-spin": [
        (32, 66, 0, 491, 2, 1), (32, 66, 0, 491, 2, 1),
        (10, 13, 2, 990, 0, 0), (10, 13, 0, 412, 0, 0),
    ],
    "fan-stack": [
        (173, 464, 0, 1165, 54, 40), (185, 486, 0, 1277, 58, 44),
        (190, 420, 24, 11973, 48, 41), (187, 433, 24, 10810, 46, 38),
    ],
    "fan-stack-spin": [
        (211, 419, 0, 2040, 85, 74), (206, 426, 0, 2204, 93, 85),
        (160, 319, 23, 10730, 46, 40), (158, 330, 33, 12753, 47, 38),
    ],
    "fan-stack-crossing": [
        (138, 465, 0, 566, 17, 15), (119, 402, 0, 550, 15, 15),
        (200, 434, 40, 17293, 77, 69), (184, 385, 29, 13813, 62, 51),
    ],
    "fan-stack-crossing-spin": [
        (201, 420, 0, 2093, 89, 77), (212, 467, 0, 2478, 104, 95),
        (178, 405, 41, 17920, 71, 61), (184, 411, 47, 17819, 71, 59),
    ],
    "plate-stack": [
        (183, 519, 1, 1845, 68, 52), (212, 454, 0, 2248, 99, 81),
        (212, 567, 31, 12957, 74, 61), (220, 520, 34, 13552, 52, 44),
    ],
    "plate-stack-spin": [
        (223, 622, 4, 6010, 155, 142), (220, 590, 4, 5449, 152, 136),
        (208, 541, 48, 17842, 92, 76), (206, 543, 43, 17753, 96, 80),
    ],
    "plate-stack-crossing": [
        (200, 579, 4, 2936, 71, 57), (217, 631, 12, 6486, 118, 103),
        (202, 516, 44, 17387, 87, 80), (207, 592, 59, 22938, 123, 105),
    ],
    "plate-stack-crossing-spin": [
        (223, 581, 3, 4755, 148, 134), (224, 617, 6, 6118, 161, 150),
        (211, 621, 58, 22466, 115, 102), (214, 611, 60, 23467, 114, 94),
    ],
}

# Counts of consecutive contact groups on steps touching both interfaces.
# 0 denotes the floor-plate pair, 1 the plate-top pair. Columns follow
# the orders 10, 01, 010, 101, and 1010.
PLATE_PAIR_ORDERS = {
    "plate-stack": [(39, 29, 0, 0, 0), (89, 6, 4, 0, 0), (69, 5, 0, 0, 0), (43, 8, 1, 0, 0)],
    "plate-stack-spin": [(90, 49, 16, 0, 0), (104, 36, 11, 1, 0), (44, 47, 1, 0, 0), (59, 37, 0, 0, 0)],
    "plate-stack-crossing": [(42, 29, 0, 0, 0), (81, 27, 10, 0, 0), (56, 29, 2, 0, 0), (59, 54, 10, 0, 0)],
    "plate-stack-crossing-spin": [(82, 51, 15, 0, 0), (89, 35, 36, 0, 1), (26, 74, 15, 0, 0), (83, 29, 1, 1, 0)],
}

# In the frictionless scenes the upper pair (T) reports between the left
# and right floor triangles (0 and 1), in both body insertion orders.
INTERLEAVED_ORDER = {
    "interleaved": {54: "00TTT1"},
    "interleaved-spin": {54: "0TTT1", 55: "0TT1"},
}

# Delaying the top triangle lets the floor manifolds form first. Each scene
# lists the simultaneous steps with floor witnesses first, followed by the
# first simultaneous step with the upper pair first after manifold removal.
LATE_ORDER = {
    "mixed-late-gravity": [
        ((54, 55, 128, 129), 159), ((54, 55, 128, 129), 159),
        ((54, 55, 128), 157), ((54, 55), 128),
    ],
    "mixed-late-gravity-spin": [
        ((54, 55), 92), ((54, 55), 92), ((54,), 112), ((54,), 112),
    ],
}

# The first four columns follow STACK_COUNTS. The remaining three count
# steps touching multiple interfaces, touching all, and loading all.
TRIO_COUNTS = {
    "trio": [(1, 6, 0, 257, 1, 1, 1)] * 4,
    "trio-spin": [(2, 8, 0, 267, 2, 2, 1)] * 2 + [(2, 9, 1, 555, 1, 1, 1)] * 2,
    "trio-late": [(3, 9, 0, 259, 0, 0, 0)] * 4,
    "trio-late-spin": [
        (7, 13, 0, 279, 0, 0, 0), (7, 13, 0, 279, 0, 0, 0),
        (4, 9, 0, 454, 0, 0, 0), (4, 9, 2, 883, 0, 0, 0),
    ],
    "trio-floor": [
        (103, 411, 0, 659, 31, 3, 3), (162, 705, 0, 1107, 64, 9, 9),
        (103, 411, 0, 658, 31, 3, 3), (162, 705, 0, 1107, 64, 9, 9),
    ],
    "trio-floor-spin": [
        (166, 407, 0, 1943, 105, 20, 14), (165, 371, 0, 1658, 88, 14, 12),
        (144, 299, 35, 15416, 47, 7, 5), (148, 320, 24, 11911, 63, 11, 10),
    ],
    "trio-append": [(119, 456, 0, 708, 29, 4, 3), (236, 1116, 0, 1674, 123, 13, 12)] * 2,
    "trio-append-spin": [
        (211, 559, 0, 2851, 131, 40, 30), (226, 635, 0, 3277, 137, 37, 32),
        (216, 576, 64, 25530, 123, 32, 26), (223, 552, 72, 27201, 107, 24, 21),
    ],
}


def read(path, max_hits, count):
    # Traces with multiple movers include two IDs per witness.
    stride = 10 if count == 16 else 12
    with path.open(newline="") as stream:
        rows = [list(map(float, row)) for row in csv.reader(stream)]
    assert len(rows) == 1024, path
    for i, row in enumerate(rows):
        scene, step = divmod(i, 256)
        assert len(row) >= count + 2, (path, i)
        assert row[:3] == [scene // 2 * 0.5, scene % 2, step], (path, i)
        assert all(map(math.isfinite, row)), (path, i)
        hits, iterations = row[count:count + 2]
        assert hits in range(max_hits + 1) and len(row) == count + 2 + stride * hits, (path, i)
        assert iterations in range(1, 301), (path, i)
        if not hits:
            assert iterations == 1, (path, i, "empty step")
    return rows


def check_trio(rows, mode, scene):
    append = "append" in mode
    floor = "floor" in mode or append
    late = "late" in mode
    spin = mode.endswith("-spin")
    gravity = 9.81 if floor else 0
    interfaces = 3 if floor else 2
    previous = [0, -0.375, -0.75]
    if append:
        # The two existing bodies are rebounding after 32 warm-up steps.
        # Their first recorded step is ballistic, so recover the starting speeds.
        first = rows[0]
        assert 0 < first[12] < first[25] and first[5] < 0 < first[18], (scene, "rebound")
        previous[:2] = [first[j] + gravity / 256 for j in (12, 25)]
        assert abs(first[41] - (-0.5 if spin else 0)) < 1e-15, (scene, "appended spin")
        # Warm-up friction arrests the middle triangle's initial spin.
        assert abs(first[28] - (0.5 if spin and scene < 2 else 0)) < 1e-9, (scene, "middle spin")
    else:
        assert rows[0][15] == 0 and rows[0][28] == -rows[0][41]
        assert abs(rows[0][28] - (0.5 if spin else 0)) < 1e-15
    for n, row in enumerate(rows, 1):
        if row[42]:
            break
        for i, column in enumerate((5, 18, 31)):
            if append and i < 2:
                z = rows[0][column] + (n - 1) * rows[0][column + 7] / 256
                z -= gravity * n * (n - 1) / (2 * 256**2)
            else:
                z = i * (3 / 32 - n * 0.375 / 256) - gravity * n * (n + 1) / (2 * 256**2)
                if late and i == 2:
                    z += 1 / 32
            assert abs(row[column] - z) < 1e-15, (scene, n, "free flight")

    multiple = together = loaded = 0
    for step, row in enumerate(rows):
        pairs = list(zip(row[44::12], row[45::12]))
        blocks = [pair for pair, _ in groupby(pairs)]
        assert len(blocks) == len(set(blocks)), (scene, step, "interleaved manifolds")
        if append:
            # Reversing the original three layers leaves the appended pair last.
            assert blocks == [p for p in ((1, 2), (0, 1), (2, 3)) if p in blocks], (
                scene, step, "appended pair order")
        for a, b in blocks:
            assert a in range(interfaces) and b == a + 1 and pairs.count((a, b)) <= 4, (
                scene, step, "adjacent bodies")
        multiple += len(blocks) > 1
        together += len(blocks) == interfaces
        # Sum momentum changes above each interface to cancel internal loads.
        # With no fixed floor, all three axes conserve total momentum.
        vz = [row[12], row[25], row[38]]
        net = [2 * (v - old + gravity / 256) for v, old in zip(vz, previous)]
        previous = vz
        impulses = [sum(net[i:]) for i in range(3 - interfaces, 3)]
        for i, impulse in enumerate(impulses):
            assert impulse >= -1e-9 and ((i, i + 1) in blocks or abs(impulse) < 1e-9), (
                scene, step, "vertical impulse")
        loaded += min(impulses) > 1e-9
        if not floor:
            velocity_sum = [row[j] + row[j + 13] + row[j + 26] for j in range(10, 13)]
            assert math.dist(velocity_sum, (0, 0, -1.125)) < 1e-10, (scene, step, "momentum")

    if append:
        assert [(int(r[2]), r[44::12]) for r in rows[:24] if r[42]] == [
            (13, [2] * 3), (14, [1] * 3 + [2] * 3), (15, [1] * 3), (23, [0] * 3),
        ], (scene, "impact sequence")
        first_all = (39, 38, 76, 39) if spin else (135, 41, 135, 41)
        first_step = next((i for i, r in enumerate(rows) if len(set(r[44::12])) == 3), None)
        assert first_step == first_all[scene], (scene, "first simultaneous contacts")
    elif floor:
        assert rows[20][44::12] == [0] * 3 and rows[21][44::12] == [1] * 3
        order = (2, 1, 0) if scene % 2 else (1, 0, 2)
        assert rows[22][44::12] == [i for i in order for _ in range(3)], (scene, "first joint solve")
    elif late:
        upper = 33 if spin and scene >= 2 else 34
        assert rows[22][44::12] == [0] * 3 and rows[upper][44::12] == [1] * 3
        assert not any(1 in row[44::12] for row in rows[:upper]), (scene, "early upper impact")
    else:
        assert rows[22][44::12] == [1] * 3 + [0] * 3 and rows[22][46::12] == [-1 / 1024] * 6
    observed = sum(row[43] for row in rows), multiple, together, loaded
    assert observed == TRIO_COUNTS[mode][scene][3:], (scene, "trio solves and impulses", observed)


def check_mixed_floor(rows, scene, gravity, spin, late):
    first = rows[13 if gravity else 22]
    hits = [k for k in range(31, len(first), 12) if first[k] == 0]
    assert all(first[k + 5] == 1 / 32 for k in hits), (scene, "swept floor")
    points = [(first[k + 3], first[k + 4]) for k in hits]
    # The right vertex lies on both floor triangles until spin moves it
    # across the diagonal x + 2y = 0. The two faces report in the same order.
    if spin:
        assert [x + 2 * y > 0 for x, y in points] == [True, True, False]
        assert points[0][0] > points[1][0] > points[2][0]
    else:
        assert points == [(0.5, -0.25), (0, 0.5), (-0.5, -0.25), (0.5, -0.25)]
    if gravity:
        assert rows[14][31::12] == [0, 0]
        if late:
            assert rows[54][31::12] == [0] * (2 if spin else 3) + [1] * 3
        else:
            assert rows[17][31::12] == [1] * 3 + [0] * (1 if spin and scene < 2 else 2)
    else:
        # The second step retains contacts without another impulse.
        if late:
            retained = ([0], []) if spin else ([0, 0], [0, 0])
        else:
            retained = ([1, 0], [0, 0]) if spin else ([1, 0, 0], [1, 0])
        assert rows[23][31::12] == retained[scene // 2]
        assert rows[23][10:13] == first[10:13] and rows[23][23:26] == first[23:26]


def stack_floor_limit(mode):
    # Each triangle pair contributes a separate four-point manifold.
    if mode in PLATE_PAIR_ORDERS:
        return 32
    if mode.startswith("fan-stack"):
        return 16
    return 8 if mode.startswith("mixed") or mode in INTERLEAVED_ORDER else 4


def check_plate_stack(rows, mode, scene, together):
    spin = mode.endswith("-spin")
    crossing = "crossing" in mode
    reverse = scene % 2
    sliding = crossing and scene >= 2
    assert together and together[0] == (40 if sliding else 17), (scene, "first joint solve")

    # At the first floor impact, repeated corners belong to both faces
    # meeting along the diagonal. Reversing insertion swaps the middle hits.
    center = rows[12][3]
    corners = {(False, False): 0, (False, True): 1, (True, True): 2, (True, False): 3}
    floor = [corners[x > center, y > 0] for x, y in zip(rows[13][37::12], rows[13][38::12])]
    if crossing:
        expected = [3, 0, 1, 2]
    elif spin:
        expected = [3, 1, 2, 0]
    else:
        expected = [3, 2, 3, 0, 1, 2, 1, 0] if reverse else [3, 3, 2, 0, 1, 2, 1, 0]
        vertices = [(-0.5, -0.25), (-0.5, 0.25), (0.5, 0.25), (0.5, -0.25)]
        assert list(zip(rows[13][34::12], rows[13][35::12])) == [vertices[i] for i in expected]
    assert floor == expected, (scene, "plate corners")

    # On step 15 the top triangle's left vertex can touch both plate faces.
    center = rows[14][16]
    top = "".join("A" if y > 0 else "L" if x < center else "R"
                  for x, y in zip(rows[15][37::12], rows[15][38::12]))
    if spin:
        expected = "LAR" if reverse and not sliding else "RLA"
    elif sliding:
        expected = "LRA"
    else:
        expected = "LALR" if reverse else "LRLA"
    assert rows[15][31::12] == [1] * len(expected) and top == expected, (scene, "top vertices")

    orders = Counter("".join(str(int(pair)) for pair, _ in groupby(rows[j][31::12])) for j in together)
    patterns = ("10", "01", "010", "101", "1010")
    assert tuple(orders[p] for p in patterns) == PLATE_PAIR_ORDERS[mode][scene], (scene, orders)
    if spin and reverse:
        if crossing and scene == 1:
            assert rows[181][31::12] == [1, 0, 1, 0, 0, 0]
        elif crossing:
            assert rows[223][31::12] == [1, 1, 0, 0, 0, 1]
        elif scene == 1:
            assert rows[149][31::12] == [1, 0, 0, 1]


def check_fan_stack(rows, mode, scene, together):
    crossing = "crossing" in mode
    spin = mode.endswith("-spin")
    first = (18, 18, 70, 61)[scene] if crossing and not spin else 17
    assert together and together[0] == first, (scene, "first joint solve")
    assert rows[15][31::12] == [1] * 3
    if not crossing and not spin:
        # Both lower corners lie on seams. The right and left faces report
        # them first, then the top face reports the apex, then the bottom
        # face reports the same two corners in reverse order.
        points = [(0.5, -0.25), (-0.5, -0.25), (0, 0.5), (-0.5, -0.25), (0.5, -0.25)]
        full = [j for j, row in enumerate(rows) if row[31::12].count(0) == 5]
        assert full == ([13, 16] if scene < 2 else [13]), (scene, "four-face contacts")
        for j in full:
            assert list(zip(rows[j][34::12], rows[j][35::12])) == points, (scene, j, "shared corners")
        return

    # Away from the seams, the diagonals x = +/-2y identify the reporting
    # face. Faces 0, 1, 2, 3 are bottom, right, top, left respectively.
    orders = []
    for row in rows:
        order = []
        for k in range(31, len(row), 12):
            if row[k] == 0:
                x, y = row[k + 3:k + 5]
                assert abs(x) != 2 * abs(y)
                if abs(x) > 2 * abs(y):
                    order.append(1 if x > 0 else 3)
                else:
                    order.append(2 if y > 0 else 0)
        orders.append(order)
    assert orders[13] == ([3, 2, 0] if crossing else [1, 2, 0]), (scene, "first floor faces")
    if crossing:
        # Friction stops the lower triangle before it reaches the right face.
        right = next((j for j, order in enumerate(orders) if 1 in order), None)
        expected = (94, 90, None, None) if spin else (129, 130, None, None)
        assert right == expected[scene], (scene, "first right-face contact")
        if not spin and scene == 0:
            assert orders[215] == [1, 2, 0] and orders[233] == [1, 0, 2]
        if spin and scene == 1:
            assert orders[213] == [1, 0, 2] and orders[216] == [0, 2]


def check_stack(rows, mode, scene):
    interleaved = mode in INTERLEAVED_ORDER
    fan = mode.startswith("fan-stack")
    plate = mode in PLATE_PAIR_ORDERS
    append = mode.startswith("stack-append")
    gravity = 9.81 if "gravity" in mode or interleaved or fan or plate or append else 0
    floor_limit = stack_floor_limit(mode)
    spin = mode.endswith("-spin")
    mixed = mode.startswith("mixed")
    late = mode.startswith("mixed-late")
    if append:
        assert abs(rows[0][15] - (0.5 if spin and scene < 2 else 0)) < 1e-9, (scene, "warm-up spin")
        assert abs(rows[0][28] - (-0.5 if spin else 0)) < 1e-15, (scene, "appended spin")
    else:
        assert abs(rows[0][15] - (0.5 if spin else 0)) < 1e-15 and rows[0][15] == -rows[0][28]
    for i, column in enumerate((5, 18), 1):
        initial = 0.5 if (late or interleaved) and i == 2 else i * 3 / 32
        for n, row in enumerate(rows, 1):
            if i - 1 in row[31::12]:
                break
            z = initial - i * n * 0.375 / 256 - gravity * n * (n + 1) / (2 * 256**2)
            assert abs(row[column] - z) < 1e-15, (scene, n, "free flight")
            if interleaved:
                assert row[column - 2] == 5 * n / 256 and row[column + 5] == 5, (scene, n, "forward motion")
            if fan or plate:
                start, vx = (-0.6875, 1.375) if "crossing" in mode else (0, 0)
                assert row[column - 2] == start + vx * n / 256 and row[column + 5] == vx, (scene, n, "fan motion")

    together = []
    crossing = INTERLEAVED_ORDER[mode] if interleaved and scene < 2 else {}
    floor_first, switch = LATE_ORDER[mode][scene] if late and gravity else ((), None)
    loaded = 0
    mid_v, top_v = -0.375, -0.75
    for step, row in enumerate(rows):
        pairs = list(zip(row[31::12], row[32::12]))
        upper, lower = pairs.count((1, 2)), pairs.count((0, 1))
        assert upper <= (8 if plate else 4) and lower <= floor_limit, (scene, step, "stack manifold size")
        expected = [(1, 2)] * upper + [(0, 1)] * lower
        if append or step in floor_first:
            expected.reverse()
        if step in crossing:
            # The vertical seam at X = 1.5 separates the floor witnesses.
            order = crossing[step]
            expected = [(1, 2) if c == "T" else (0, 1) for c in order]
            for c, x in zip(order, row[34::12]):
                if c != "T":
                    assert (x < 1.5 if c == "0" else x > 1.5), (scene, step, "floor triangle order")
        if plate:
            # Multiple child manifolds can split either body pair into two groups.
            assert upper + lower == len(pairs), (scene, step, "adjacent plate contacts")
        else:
            assert pairs == expected, (scene, step, "stack dispatch order")
        if upper and lower:
            together.append(step)
        if append and step == 0:
            # The pre-step speed of the middle triangle is outside the trace.
            # Check its penetration recovery and the top's free fall directly.
            assert lower == 3 and not upper and row[33::12] == [-0.00013322010636329651] * 3
            assert abs(row[12] + 256 * row[33]) < 1e-12, (scene, "floor recovery")
            assert row[25] == top_v - gravity / 256
            mid_v, top_v = row[12], row[25]
            continue
        # Both movers have mass 2. The top receives only the upper impulse,
        # and summing their momenta cancels the middle-top interaction.
        top_impulse = 2 * (row[25] - top_v + gravity / 256)
        floor_impulse = top_impulse + 2 * (row[12] - mid_v + gravity / 256)
        mid_v, top_v = row[12], row[25]
        assert top_impulse >= -1e-9 and (upper or abs(top_impulse) < 1e-9), (scene, step, "upper impulse")
        if interleaved and not spin and scene >= 2 and step == 214:
            # The middle body catches the underside of the outer floor edge.
            # Opposing floor normals produce a downward net impulse.
            assert lower == 2 and row[42] < -0.95 and row[54] == 1
            assert row[34] > 1.99 and row[36] < 0 and floor_impulse < -11
        else:
            assert floor_impulse >= -1e-9 and (lower or abs(floor_impulse) < 1e-9), (scene, step, "floor impulse")
        loaded += min(abs(top_impulse), abs(floor_impulse)) > 1e-9

    floor_hits = 4 if mixed and not spin else 3
    if mode == "fan-stack":
        floor_hits = 5
    if plate:
        floor_hits = 8 if mode == "plate-stack" else 4
    if late:
        top_step = 54 if gravity else (99 if spin and scene >= 2 else 102)
        assert not any(1 in row[31::12] for row in rows[:top_step]), (scene, "early upper impact")
        assert rows[top_step][31::12].count(1) == 3, (scene, "first upper impact")
    if append:
        assert not any(1 in row[31::12] for row in rows[:16]), (scene, "early upper impact")
        assert rows[16][31::12] == [0] * (2 if spin and scene < 2 else 3) + [1] * 3
        if spin:
            assert together[:3] == [16, 17, 61 if scene < 2 else 80], (scene, "first joint solves")
        else:
            assert together == [16, 80, 201], (scene, "joint solves")
    elif gravity:
        assert rows[13][31::12] == [0] * floor_hits
        if plate:
            check_plate_stack(rows, mode, scene, together)
        elif fan:
            check_fan_stack(rows, mode, scene, together)
        elif interleaved:
            assert together == list(crossing), (scene, "interleaved steps")
            first = 54 if scene < 2 else 38
            assert not any(1 in row[31::12] for row in rows[:first]), (scene, "early upper impact")
            assert rows[first][31::12].count(1) == (2 if spin and scene >= 2 else 3)
        elif late:
            assert together[:len(floor_first) + 1] == [*floor_first, switch], (scene, "pair order change")
        else:
            assert together and together[0] == (17 if spin or mixed else 18), (scene, "first joint solve")
            assert rows[15][31::12] == [1] * 3
    else:
        upper_hits = 0 if late else 3
        assert rows[22][31::12] == [1] * upper_hits + [0] * floor_hits
        assert rows[22][33::12] == [-1 / 1024] * (upper_hits + floor_hits)
    if mixed:
        check_mixed_floor(rows, scene, gravity, spin, late)
    observed = sum(row[30] for row in rows), len(together), loaded
    assert observed == STACK_COUNTS[mode][scene][3:], (scene, "stack solves and impulses", observed)


def check_plate_order(rows, scene, spin, offset):
    # Upper-plate vertices in mesh order, starting at the lower left.
    corners = {(False, False): 0, (False, True): 1, (True, True): 2, (True, False): 3}

    def order(row):
        return [corners[x > offset, y > 0] for x, y in zip(row[37::12], row[38::12])]

    first, following = rows[22:24]
    if not spin and not offset:
        # The two vertices on the lower plate's diagonal each touch both faces.
        expected = [3, 1, 2, 3, 0, 1] if scene % 2 else [3, 3, 1, 2, 0, 1]
        vertices = [(-0.25, -0.125), (-0.25, 0.125), (0.25, 0.125), (0.25, -0.125)]
        assert list(zip(first[34::12], first[35::12])) == [vertices[i] for i in expected]
    else:
        expected = [1, 2, 3, 0] if scene % 2 and not offset else [3, 1, 2, 0]
    assert order(first) == expected, (scene, "plate dispatch order")
    if offset:
        assert first[14] > 0 and first[27] > 0, (scene, "offset pitching motion")
    if following[29]:
        # Retained witnesses on the separating plates produce no new impulse.
        assert order(following) == ([3, 0] if spin and scene < 2 else expected)
        assert following[10:13] == first[10:13] and following[23:26] == first[23:26]


def check_impact(rows, mode, scene):
    solves = IMPACT_SOLVES[mode][scene // 2]
    offset = 0.125 if "offset" in mode else 0
    low_x, high_x = 0, offset
    assert [(r[2], r[29], r[30]) for r in rows if r[29]] == solves, (scene, "impact schedule")
    assert sum(r[29:31] == [0, 1] for r in rows) == 256 - len(solves), (scene, "empty solves")
    for step, row in enumerate(rows):
        # Equal masses and no gravity. Offset plates can acquire opposite
        # horizontal velocities, so check their integrated X positions.
        assert all(row[i] == -row[i + 13] for i in (4, 5, 10, 11, 12)), (scene, step, "symmetry")
        if offset:
            low_x += row[10] / 256
            high_x += row[23] / 256
            assert (row[3], row[16]) == (low_x, high_x), (scene, step, "plate X positions")
        else:
            assert row[3] == -row[16], (scene, step, "X symmetry")
        if step < 22:
            assert row[5] == -1 / 16 + (step + 1) * 0.375 / 256 and row[12] == 0.375
        for k in range(31, len(row), 12):
            assert row[k:k + 2] == [0, 1], (scene, step, "lower and upper IDs")
            gap = sum(row[k + 9 + j] * (row[k + 6 + j] - row[k + 3 + j]) for j in range(3))
            # Bullet stores a float gap before Chrono normalizes the tilted
            # contact normal. All recorded geometry is still compared exactly.
            if offset and step == 23:
                assert math.isclose(gap, row[k + 2], rel_tol=2**-23), (scene, step, "tilted witness gap")
            else:
                assert abs(gap - row[k + 2]) < 1e-20, (scene, step, "signed witness gap")
    first = rows[22]
    assert first[12] < 0 < first[25], (scene, "separating velocities")
    for k in range(31, len(first), 12):
        assert first[k + 2] == -1 / 512 and first[k + 5] == 1 / 1024 and first[k + 8] == -1 / 1024
    spin = mode.endswith("-spin")
    if spin:
        assert abs(rows[0][15] - 0.5) < 1e-14 and rows[0][15] == -rows[0][28]
        if scene >= 2:
            assert 0 < first[15] < 0.4 and -0.4 < first[28] < 0, (scene, "frictional spin transfer")
    else:
        assert rows[0][15] == rows[0][28] == 0
    if mode.startswith("plates"):
        check_plate_order(rows, scene, spin, offset)
        return
    xs, ys = first[34::12], first[35::12]
    if "edge" in mode:
        # Reversing insertion mirrors the four selected edge intersections.
        signs = [0, 1, 1, -1] if spin else [1, 1, 0, -1]
        direction = -1 if scene % 2 else 1
        assert [(y > 0) - (y < 0) for y in ys] == [direction * sign for sign in signs]
        assert [x > 0 for x in xs] == [False, True, not spin, True]
    else:
        assert xs[0] < xs[1] < xs[2] and ys[0] < 0 < ys[1] and ys[2] < 0, (scene, "vertex order")


def check_dual(rows, mode, scene):
    append = "append" in mode
    split = "split" in mode or append
    late = mode.endswith("-late")
    reverse = bool(scene % 2)
    # A mover already in the tree after the 32 warm-up steps visits the
    # floors in the opposite order to the newly appended mover.
    upper_first = (not reverse if append else reverse, reverse)
    if append:
        assert rows[0][12] > 0 and rows[0][25] == -9.81 / 256, (scene, "rebound and new launch")
        z = 0.15625 if late else 0.125
        assert rows[0][16:19] == [1.25 + 1 / 1024, 0.625, z - 9.81 / 256**2]
    for step, row in enumerate(rows):
        pairs = list(zip(row[31::12], row[32::12]))
        assert all(m in (0, 1) and f in range(1 + split) for m, f in pairs), (scene, step, "body ID")
        assert all(pairs.count(pair) <= 4 for pair in set(pairs)), (scene, step, "manifold size")
        order = [(m, -f if upper_first[int(m)] else f) for m, f in pairs]
        assert order == sorted(order), (scene, step, "dispatch order")
    for mover, step in enumerate((32 if append else 29, 35 if late else 29)):
        assert not any(mover in row[31::12] for row in rows[:step]), (scene, mover, "early impact")
        row = rows[step]
        hits = [k for k in range(31, len(row), 12) if row[k] == mover]
        x, y = 0.5 + 0.75 * mover + step / 1024, 1.375 - 0.75 * mover
        if append and mover == 0:
            # Friction stops the first mover at its original impact (step 29).
            x = 0.5 + (64 if scene < 2 else 29) / 1024
        corners = [(x - 0.25, y - 0.125), (x, y + 0.25), (x + 0.25, y - 0.125)]
        points = [(row[k + 3], row[k + 4]) for k in hits]
        if split:
            # Both floor triangles independently report the two seam crossings.
            floors = [row[k + 1] for k in hits]
            expected = [0] * 3 + [1] * 4
            assert floors == (expected[::-1] if upper_first[mover] else expected), (scene, mover, "first pairs")
            lower = [point for f, point in zip(floors, points) if f == 0]
            upper = [point for f, point in zip(floors, points) if f == 1]
            assert lower[1:] == upper[2:], (scene, mover, "shared edge witnesses")
            assert all(abs(u + v - 2) < 2e-7 for u, v in lower[1:]), (scene, mover, "seam")
            points = lower[:1] + upper[:2]
        assert points == corners, (scene, mover, "first vertices")
    together = [i for i, row in enumerate(rows) if len(set(row[31::12])) == 2]
    if append:
        first = 35 if late else (64, 64, 64, 65)[scene]
        expected = (137, 147, 140, 148) if late else (123, 136, 134, 137)
        assert len(together) == expected[scene], (scene, "joint solves")
    else:
        delayed = (64, 64, 64, 65) if split else (67, 67, 64, 64)
        first = delayed[scene] if late else 29
    assert together and together[0] == first, (scene, "first joint solve")


def check_fixed_append(rows, scene):
    # Initial tangency does not report a contact on the first step after
    # insertion. The mover advances under gravity before either floor hits.
    start, first = rows[:2]
    x = 0.875 + 0.25 / 256
    assert start[3:6] == [x, 1, 1 / 16 - 9.81 / 256**2] and start[16:18] == [0, 1]
    assert start[10:13] == [0.25, 0, -9.81 / 256]
    # Each floor owns one vertex and both seam crossings. The order along
    # the seam reverses on the upper triangle.
    seam = [(0.8255859613418579, 1.174414038658142), (1.125, 0.875)]
    lower = [(x - 0.25, 0.875)] + seam
    upper = [(x, 1.25)] + seam[::-1]
    points = list(zip(first[19::10], first[20::10]))
    assert points == (upper + lower if scene % 2 else lower + upper), (scene, "appended floor order")
    assert first[18::10] == [-0.00014968961477279663] * 6
    assert first[21::10] == [1 / 32] * 6 and first[17] == (18 if scene < 2 else 33)
    if scene < 2:
        assert rows[2][16:19] == [1, 1, 0] and rows[2][19:21] == [x - 0.25 + 1 / 1024, 0.875]
    else:
        assert not any(r[16] for r in rows[2:8]) and rows[8][16] == 6
    for previous, row in zip(rows, rows[1:]):
        impulse = 2 * (row[12] - previous[12] + 9.81 / 256)
        assert impulse >= -1e-9 and (row[16] or abs(impulse) < 1e-9), (scene, row[2], "floor impulse")
    assert sum(r[17] for r in rows) == (21812, 15133, 31065, 29196)[scene], (scene, "iterations")


def square_order(rows, step, centers=False):
    # The plate stays almost horizontal. Identify its corners by quadrant
    # relative to the pre-step center, using the moving witness coordinates.
    cx, cy = rows[step - 1][3:5]
    vertex = {(False, False): 0, (False, True): 1, (True, True): 2, (True, False): 3}
    order = []
    for x, y in zip(rows[step][22::10], rows[step][23::10]):
        if centers and (x, y) == (1, 1):
            order.append(5)  # shared floor vertex
        elif centers and abs(x - cx) < 1e-6 and abs(y - cy) < 1e-6:
            order.append(4)  # plate center, rounded to single precision
        else:
            order.append(vertex[x > cx, y > cy])
    return order


def compare(folder, mode):
    dual = mode in DUAL_COUNTS or mode in IMPACT_SOLVES or mode in STACK_COUNTS
    count = 29 if dual else 16
    if mode in TRIO_COUNTS:
        count = 42
        max_hits = 12 if "floor" in mode or "append" in mode else 8
        expected = [counts[:3] for counts in TRIO_COUNTS[mode]]
    elif mode in STACK_COUNTS:
        max_hits = (8 if mode in PLATE_PAIR_ORDERS else 4) + stack_floor_limit(mode)
        expected = [counts[:3] for counts in STACK_COUNTS[mode]]
    elif mode in IMPACT_SOLVES:
        max_hits = 16 if mode.startswith("plates") else 4
        expected = [(len(events), sum(n for _, n, _ in events), sum(it == 300 for _, _, it in events))
                    for events in IMPACT_SOLVES[mode] for _ in range(2)]
    elif mode in DUAL_COUNTS:
        max_hits = 16 if "split" in mode or "append" in mode else 8
        expected = DUAL_COUNTS[mode]
    elif mode == "fan-bodies":
        max_hits = 16
        expected = [(156, 1423, 65), (158, 1423, 74), (161, 1414, 84), (169, 1436, 83)]
    elif mode == "fan-bodies-reversed":
        max_hits = 16
        expected = [(158, 1478, 68), (154, 1517, 75), (161, 1457, 84), (166, 1454, 84)]
    elif mode == "fan-bodies-crossing":
        max_hits = 16
        expected = [(157, 944, 42), (152, 936, 49), (164, 351, 46), (156, 317, 39)]
    elif mode == "fan-bodies-crossing-reversed":
        max_hits = 16
        expected = [(162, 977, 40), (157, 967, 44), (164, 351, 46), (156, 317, 39)]
    elif mode in ("wide-floor", "wide-reversed", "offset-floor", "offset-reversed"):
        max_hits = 8
        expected = [(158, 720, 38), (155, 744, 44), (164, 722, 82), (162, 702, 73)]
    elif mode in ("raised-floor", "raised-reversed"):
        max_hits = 8
        expected = [(122, 139, 0), (122, 142, 0), (130, 160, 10), (120, 156, 6)]
    elif mode == "split-floor":
        max_hits = 8
        expected = [(149, 706, 34), (155, 744, 44), (164, 744, 78), (162, 702, 73)]
    elif mode == "split-reversed":
        max_hits = 8
        expected = [(158, 720, 38), (163, 723, 53), (164, 722, 82), (163, 722, 74)]
    elif mode == "fixed-append":
        max_hits = 8
        expected = [(216, 911, 52), (209, 882, 32), (215, 825, 93), (211, 813, 87)]
    elif mode == "parallel-crossing":
        max_hits = 16
        expected = [(75, 136, 1), (57, 118, 0), (175, 359, 0), (87, 183, 6)]
    elif mode == "shallow-crossing":
        max_hits = 16
        expected = [(171, 511, 22), (168, 484, 27), (165, 549, 81), (171, 516, 72)]
    elif mode == "micro-crossing":
        max_hits = 16
        expected = [(97, 582, 0), (97, 582, 0), (165, 463, 33), (95, 214, 8)]
    elif mode == "bare-crossing":
        max_hits = 0
        expected = [(0, 0, 0)] * 4
    elif mode == "bare-envelope":
        max_hits = 16
        expected = [(218, 872, 0)] * 2 + [(15, 60, 0)] * 2
    elif mode == "bare-floor":
        max_hits = 16
        expected = [(105, 420, 0)] * 2 + [(169, 472, 38), (84, 225, 10)]
    elif mode == "bare-plate":
        max_hits = 16
        expected = [(105, 420, 0)] * 2 + [(180, 466, 32), (173, 465, 28)]
    elif mode == "edge-envelope":
        max_hits = 16
        expected = [(231, 924, 0)] * 4
    elif mode == "edge-crossing":
        max_hits = 16
        expected = [(97, 388, 0), (97, 388, 0), (161, 446, 27), (156, 416, 30)]
    elif mode == "tilted-fan":
        max_hits = 64
        expected = [(87, 90, 0), (86, 88, 0), (112, 114, 0), (112, 114, 0)]
    elif mode == "double-fan":
        max_hits = 64
        expected = [(157, 587, 12), (165, 564, 13), (156, 499, 31), (157, 527, 36)]
    elif mode == "plate-crossing":
        max_hits = 32
        expected = [(161, 516, 2), (159, 561, 0), (160, 452, 28), (159, 442, 29)]
    elif mode == "crossing":
        max_hits = 16
        expected = [(161, 378, 1), (161, 378, 1), (164, 351, 46), (164, 351, 46)]
    elif mode == "offset-fan":
        max_hits = 16
        expected = [(156, 414, 2), (156, 414, 2), (158, 407, 63), (158, 407, 63)]
    elif mode == "fan":
        max_hits = 16
        expected = [(163, 395, 2), (163, 395, 2), (163, 399, 54), (163, 399, 54)]
    elif mode == "tilt":
        max_hits = 16
        expected = [(129, 270, 0), (136, 334, 0), (68, 142, 0), (73, 152, 0)]
    elif mode == "square":
        max_hits = 16
        expected = [(97, 388, 0), (97, 388, 0), (165, 440, 37), (152, 422, 38)]
    elif mode == "seam":
        max_hits = 8
        expected = [(97, 291, 0), (97, 291, 0), (163, 354, 49), (163, 354, 49)]
    else:
        max_hits = 3
        expected = [(97, 291, 0), (97, 291, 0), (162, 336, 60), (155, 323, 39)]
    reference = read(folder / "drop.csv", max_hits, count)
    native = read(folder / "native.csv", max_hits, count)
    wasm = read(folder / "wasm.csv", max_hits, count)
    normalize = (mode in STACK_COUNTS or mode in TRIO_COUNTS or mode == "fixed-append"
                 or (mode and mode.startswith(("plates", "dual-append"))))
    for i, (ref, a, b) in enumerate(zip(reference, native, wasm)):
        assert a == b, (i, "native and Wasm differ")
        assert a[count + 1] == ref[count + 1], (i, "iterations")
        assert a[count] == ref[count] and a[count + 2:] == ref[count + 2:], (i, "ordered geometry")
        for start in range(3, count, 13):
            assert a[start:start + 3] == ref[start:start + 3], (i, start, "position")
            assert a[start + 7:start + 13] == ref[start + 7:start + 13], (i, start, "velocity and spin")
            # Chrono exports the raw quaternion, the ports expose a unit rotation.
            q = ref[start + 3:start + 7]
            tolerance = 1e-14
            if normalize:
                norm = math.hypot(*q)
                drift = 1.25e-14 if mode in TRIO_COUNTS else 1.2e-14
                assert abs(norm - 1) < drift, (i, start, "raw quaternion drift")
                q = [x / norm for x in q]
                tolerance = 1e-15
            assert max(abs(a[start + 3 + j] - q[j]) for j in range(4)) < tolerance, (i, start, "orientation")
    impact = {
        "fixed-append": 1,
        "dual-append-late": 32,
        "tilted-fan": 19, "tilt": 24, "edge-envelope": 25,
        "raised-floor": 25, "raised-reversed": 25,
        "bare-floor": 35, "bare-plate": 35, "bare-envelope": 38,
        "stack": 22, "stack-spin": 22, "stack-gravity": 13, "stack-gravity-spin": 13,
        "stack-append": 0, "stack-append-spin": 0,
        "mixed": 22, "mixed-spin": 22, "mixed-gravity": 13, "mixed-gravity-spin": 13,
        "mixed-late": 22, "mixed-late-spin": 22, "mixed-late-gravity": 13, "mixed-late-gravity-spin": 13,
        "interleaved": 13, "interleaved-spin": 13,
        "fan-stack": 13, "fan-stack-spin": 13, "fan-stack-crossing": 13, "fan-stack-crossing-spin": 13,
        "plate-stack": 13, "plate-stack-spin": 13, "plate-stack-crossing": 13, "plate-stack-crossing-spin": 13,
        "trio-floor": 20, "trio-floor-spin": 20,
        "trio-append": 13, "trio-append-spin": 13,
    }.get(mode, 22 if mode in IMPACT_SOLVES or mode in TRIO_COUNTS else 29)
    for scene, target in enumerate(expected):
        rows = reference[256 * scene:256 * (scene + 1)]
        active = [r for r in rows if r[count]]
        counts = len(active), sum(int(r[count]) for r in active), sum(r[count + 1] == 300 for r in active)
        assert counts == target, (scene, counts)
        if mode == "bare-crossing":
            # With no sweep or envelope the strict upper distance bound is zero.
            for n, row in enumerate(rows, 1):
                z = 0.125 - 9.81 * n * (n + 1) / (2 * 256**2)
                assert abs(row[5] - z) < 1e-12, (scene, n, "free fall")
            continue
        assert active[0][2] == impact, (scene, "first contact")
        if mode in TRIO_COUNTS:
            check_trio(rows, mode, scene)
        elif mode in STACK_COUNTS:
            check_stack(rows, mode, scene)
        elif mode in IMPACT_SOLVES:
            check_impact(rows, mode, scene)
        elif mode in DUAL_COUNTS:
            check_dual(rows, mode, scene)
        elif mode == "fixed-append":
            check_fixed_append(rows, scene)
        elif mode in ("fan-bodies", "fan-bodies-reversed"):
            first = active[0]
            assert first[16] == 15
            centers = [i for i, xy in enumerate(zip(first[19::10], first[20::10])) if xy == (1, 1)]
            slots = ([0, 3, 7, 11], [0, 4, 8, 12]) if mode == "fan-bodies" else ([0, 4, 8, 12], [1, 5, 8, 12])
            assert centers == slots[scene % 2], (scene, "independent center witnesses")
        elif mode in ("fan-bodies-crossing", "fan-bodies-crossing-reversed"):
            assert active[0][16] == 3
            if scene < 2:
                # The left and lower corner hits distinguish the three
                # reporting bodies even where their edge contacts coincide.
                xs = rows[64][19::10]
                slots = [(0, 4), (4, 1)] if mode == "fan-bodies-crossing" else [(4, 0)] * 2
                assert len(xs) == 8 and (xs.index(0.5), xs.index(1.0)) == slots[scene]
        elif mode in ("raised-floor", "raised-reversed"):
            assert active[0][21::10] == [3 / 64] * 4
            # The upper triangle makes contact first. When the lower
            # triangle joins, its witnesses follow those on the upper one.
            both = []
            for row in active:
                upper = [z > 5 / 128 for z in row[21::10]]
                if any(upper) and not all(upper):
                    assert upper == sorted(upper, reverse=True)
                    both.append(row[2])
            assert both[0] == (97 if scene < 2 else 72), (scene, both)
        elif mode in ("split-floor", "split-reversed", "wide-floor", "wide-reversed",
                      "offset-floor", "offset-reversed"):
            # Both independent triangles own the seam. Each reports both
            # edge crossings in addition to its own vertex contacts.
            x = rows[impact - 1][3]
            seam = [(0.841992199420929, 1.1580078601837158), (1.125, 0.875)]
            lower = [(x - 0.25, 0.875)] + seam
            upper = [(x, 1.25), (x + 0.25, 0.875)] + seam
            lower_first = not mode.startswith("split-") or bool(scene % 2) != (mode == "split-reversed")
            if mode.startswith("offset-") and scene < 2:
                assert rows[247][3] > 1.0625 and rows[248][16] == (3 if scene == 0 else 6)
            points = list(zip(active[0][19::10], active[0][20::10]))
            assert points == (lower + upper if lower_first else upper + lower), (scene, "floor order")
        elif mode == "parallel-crossing":
            order = [2, 1, 2, 3, 0] if scene % 2 else [2, 3, 1, 2, 0]
            assert square_order(rows, impact) == order, (scene, "duplicate corner")
            if scene == 0:
                assert rows[83][16:18] == [1, 2]
            elif scene == 1:
                assert rows[85][16:18] == [4, 32]
        elif mode in ("shallow-crossing", "micro-crossing"):
            first = rows[impact]
            assert first[16] == 6
            # The two long edges intersect near the center of the plate.
            center = rows[impact - 1][3]
            offset = 1 / 16384 if mode == "shallow-crossing" else (1 / 8388608 if scene % 2 else 0)
            middle = [(x, y) for x, y in zip(first[19::10], first[20::10]) if abs(x - center) < 0.001]
            expected_middle = [(center + offset, 0.875), (center - offset, 1.125)]
            if scene % 2:
                expected_middle.reverse()
            assert middle == expected_middle, (scene, "edge intersections")
        elif mode in ("edge-crossing", "edge-envelope", "bare-floor", "bare-plate", "bare-envelope"):
            # The plate overhangs both sides. The four contacts are on the
            # strip edges, halfway between the plate center and its corners in Y.
            order = [2, 3, 1, 0] if scene % 2 == 0 else [2, 1, 3, 0]
            assert square_order(rows, impact) == order, (scene, "edge contact order")
            first = rows[impact]
            x = rows[impact - 1][3]
            points = {(x + dx, y) for dx in (-0.25, 0.25) for y in (0.9375, 1.0625)}
            floor_z = 0 if mode in ("bare-floor", "bare-envelope") else 1 / 32
            for k in range(18, len(first), 10):
                gap, px, py, pz, qx, qy, qz, nx, ny, nz = first[k:k + 10]
                assert (px, py) == (qx, qy) and (nx, ny, nz) == (0, 0, 1)
                assert pz == floor_z and abs(gap - (qz - pz)) < 1e-12
                points.remove((px, py))
            assert not points, (scene, "missing strip edge")
            if mode == "bare-envelope":
                # Friction changes whether the plate passes through the strip.
                last = 255 if scene < 2 else 52
                assert all(r[16] == 4 for r in rows[impact:last + 1])
                assert min(first[18::10]) > 0
                assert abs(rows[-1][5]) < 1e-9 if scene < 2 else rows[-1][5] < -3
            elif mode == "edge-envelope":
                # Four contacts persist after entering the combined envelopes.
                # The first normal impulse acts while the surfaces are separated.
                assert all(r[16] == 4 for r in rows[impact:]), (scene, "persistent contacts")
                gaps = [d for r in active for d in r[18::10]]
                assert max(gaps) < 2 / 128 and sum(d > 0 for d in gaps) == (16 if scene < 2 else 112)
                impulse = 28 if scene < 2 else 27
                assert min(rows[impulse][18::10]) > 0, (scene, "positive gap")
                for step in range(impact, impulse + 1):
                    dv = rows[step][12] - rows[step - 1][12] + 9.81 / 256
                    assert (dv > 1e-10 if step == impulse else abs(dv) < 1e-10), (scene, step, "impulse")
        elif mode == "tilted-fan":
            # The first three impacts each load a single corner. The left
            # edge then touches at both ends.
            steps = [19, 31, 41] if scene < 2 else [19, 44, 59]
            corners = [[3], [3], [3]] if scene < 2 else [[3], [3], [0]]
            assert [r[2] for r in active[:3]] == steps, (scene, "corner impacts")
            assert [square_order(rows, step) for step in steps] == corners, (scene, "tilted corners")
            assert square_order(rows, 84 if scene < 2 else 85) == [0, 1], (scene, "left edge")
        elif mode == "double-fan":
            assert square_order(rows, 29, centers=True) == [3, 2, 0, 1, 4], (scene, "plate center")
            if scene < 2:
                order = [2, 5, 3, 0, 1, 4] if scene == 0 else [2, 0, 1, 4, 3, 5]
                assert square_order(rows, 64, centers=True) == order, (scene, "both centers")
                # At step 209 three pairs with floor face 3 leave the cache.
                order = [3, 0, 4, 2, 1] if scene == 0 else [0, 3, 2, 4, 1]
                assert square_order(rows, 209, centers=True) == order, (scene, "after release")
            else:
                assert max(r[3] for r in rows) < 0.625, (scene, "stopping distance")
        elif mode == "plate-crossing":
            assert square_order(rows, 29) == [3, 0, 1, 2], (scene, "impact order")
            if scene < 2:
                # The shared floor vertex is the first or last of five hits.
                points = list(zip(rows[64][19::10], rows[64][20::10]))
                center = 0 if scene == 0 else 4
                assert len(points) == 5 and points[center] == (1, 1), (scene, "center contact")
                # Both pairs with floor face 3 leave the cache at step 209.
                # The two insertion orders then report the upper corners differently.
                assert square_order(rows, 207) == [3, 1, 2, 0], (scene, "before release")
                order = [0, 3, 2, 1] if scene == 0 else [0, 3, 1, 2]
                assert square_order(rows, 211) == order, (scene, "after release")
            else:
                assert max(r[3] for r in rows) < 0.625, (scene, "stopping distance")
                if scene == 3:
                    # Three pairs survive the separation and the other three return.
                    assert rows[233][16] == 0 and square_order(rows, 234) == [3, 0, 1, 2], (scene, "return")
        elif mode == "crossing":
            x = rows[28][3]
            assert rows[29][19::10] == [x - 0.25, x, x + 0.25], (scene, "initial face")
            if scene < 2:
                # At the shared edge both floor faces report the upper corner.
                assert rows[64][16] == 4 and rows[64][28:38] == rows[64][38:48], (scene, "edge")
                # As face 3 leaves the cache, face 0 moves from last to first.
                # The left corner now precedes the right one.
                before, after = rows[208][19::10], rows[209][19::10]
                assert len(before) == 3 and before[2] < before[0] < before[1], (scene, "before release")
                assert len(after) == 2 and after[0] < after[1], (scene, "after release")
            else:
                # Friction stops the same triangle before it reaches the seam.
                assert max(r[3] for r in rows) < 0.625, (scene, "stopping distance")
        elif mode in ("fan", "offset-fan"):
            # The centered fan visits faces 3,2,1,0 and the offset fan 1,3,2,0.
            # Face 0 owns the shared vertex and contributes the fourth hit.
            x = rows[28][3]
            expected_x = [x - 0.25, x, x + 0.25, 1]
            if mode == "offset-fan":
                expected_x = [x + 0.25, x, x - 0.25, 1.015625]
            assert rows[29][19::10] == expected_x, (scene, "fan impact X")
            assert rows[29][20::10] == [0.875, 1.25, 0.875, 1], (scene, "fan impact Y")
            assert rows[30][16] == 1 and rows[30][18] == 0, (scene, "tangent contact")
        elif mode == "tilt":
            # The right edge touches first. The next impact loads just the
            # left edge without friction, or all four corners with friction.
            assert square_order(rows, 24) == [3, 2], (scene, "tilted impact")
            step, order = (55, [0, 1]) if scene < 2 else (56, [3, 2, 0, 1])
            assert active[1][2] == step and square_order(rows, step) == order, (scene, "second impact")
            if scene == 1:
                # The floor witnesses remain fixed as the plate moves across them.
                assert rows[198][16] == 4 and rows[197][19::10] == rows[198][19::10]
                assert rows[197][22::10] != rows[198][22::10]
        elif mode == "square":
            assert square_order(rows, 29) == [3, 2, 0, 1], (scene, "impact order")
            if scene == 2:
                # At step 153 only two child pairs keep their manifolds,
                # even though there are no hits. At 156 all pairs separate.
                assert rows[153][16] == rows[156][16] == 0
                for step in (154, 155):
                    assert square_order(rows, step) == [0, 1, 2, 3], (scene, step, "retained pairs")
                assert square_order(rows, 157) == [3, 2, 0, 1], (scene, "fresh pairs")
        elif mode == "seam":
            # The upper floor face reports moving vertices 1 and 2 before
            # the lower face reports vertex 0, in either insertion order.
            x = rows[28][3]  # moving center just before the first contact
            assert active[0][19::10] == [x, x + 0.25, x - 0.25], (scene, "impact order")
            if scene >= 2:
                assert rows[30][16] == 1 and rows[30][18] == 0, (scene, "tangent contact")
        print("scene", scene, "active steps, contacts, solves at limit", counts)
    contacts = sum(int(r[count]) for r in reference)
    solves = sum(r[count] > 0 for r in reference)
    print(f"Matched {len(reference):,} steps with {contacts:,} contacts and {solves} active solves on both targets.")


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("folder", type=Path, nargs="?", default=Path("."))
    mode = parser.add_mutually_exclusive_group()
    for name, help_text in [
        ("plate-stack", "drop a triangle and a two-face plate onto a four-face floor"),
        ("plate-stack-spin", "drop a counter-rotating triangle and plate onto a four-face floor"),
        ("plate-stack-crossing", "move a triangle and plate across a four-face floor"),
        ("plate-stack-crossing-spin", "move a counter-rotating triangle and plate across a four-face floor"),
        ("fan-stack", "drop two vertically stacked triangles onto a four-face floor"),
        ("fan-stack-spin", "drop counter-rotating triangles onto a four-face floor"),
        ("fan-stack-crossing", "move stacked triangles across a four-face floor"),
        ("fan-stack-crossing-spin", "move counter-rotating triangles across a four-face floor"),
        ("interleaved", "check upper impacts between contacts on opposite sides of the floor seam"),
        ("interleaved-spin", "check interleaved seam contacts with opposing spins"),
        ("mixed-late", "delay the upper impact above a split floor"),
        ("mixed-late-spin", "delay the upper spinning triangle above a split floor"),
        ("mixed-late-gravity", "drop the top triangle from 0.5 m above the split floor"),
        ("mixed-late-gravity-spin", "drop the top spinning triangle from 0.5 m above the split floor"),
        ("mixed", "collide two moving triangles above a split floor"),
        ("mixed-spin", "counter-rotate two moving triangles above a split floor"),
        ("mixed-gravity", "drop two vertically stacked triangles onto a split floor"),
        ("mixed-gravity-spin", "drop two counter-rotating stacked triangles onto a split floor"),
        ("plates", "collide two moving two-triangle plates"),
        ("plates-spin", "counter-rotate two moving plates before impact"),
        ("plates-offset", "shift the upper moving plate by 1/8 m along X"),
        ("plates-offset-spin", "counter-rotate two moving plates with a 1/8 m offset"),
        ("trio", "collide three vertically aligned moving triangles"),
        ("trio-spin", "collide three moving triangles with opposing upper spins"),
        ("trio-late", "delay the upper triangle in a free three-body impact"),
        ("trio-late-spin", "delay the upper spinning triangle in a free three-body impact"),
        ("trio-floor", "drop three vertically aligned moving triangles onto a fixed floor"),
        ("trio-floor-spin", "drop three moving triangles with opposing upper spins onto a fixed floor"),
        ("trio-append", "add the top triangle after 32 steps of the two lower triangles on a fixed floor"),
        ("trio-append-spin", "spin the middle triangle and append a counter-rotating top triangle"),
        ("stack", "collide two moving triangles with each other and a fixed floor"),
        ("stack-spin", "check simultaneous impacts with counter-rotating triangles"),
        ("stack-gravity", "drop two vertically stacked triangles under gravity"),
        ("stack-gravity-spin", "drop two counter-rotating stacked triangles under gravity"),
        ("stack-append", "add the top triangle after 32 steps of the middle triangle on a fixed floor"),
        ("stack-append-spin", "warm up the spinning middle triangle and add a counter-rotating top triangle"),
        ("impact", "collide two moving triangles in zero gravity"),
        ("impact-spin", "collide two counter-rotating triangles"),
        ("impact-edge", "check the edge intersections of two moving triangles"),
        ("impact-edge-spin", "check edge intersections with opposite initial spins"),
        ("dual", "drop two moving triangles onto a single floor"),
        ("dual-late", "delay the second triangle's impact on the single floor"),
        ("dual-split", "drop two moving triangles onto independent floor triangles"),
        ("dual-split-late", "delay the second triangle's impact on the independent floor triangles"),
        ("dual-append", "add the second triangle after 32 steps on two independent floor triangles"),
        ("dual-append-late", "raise the second triangle added after the 32-step warm-up"),
        ("seam", "check the indexed two-triangle floor"),
        ("square", "check a two-triangle plate on the split floor"),
        ("tilt", "check a two-triangle plate tilted 0.08 radians around Y"),
        ("fan", "check four floor faces sharing a center vertex"),
        ("offset-fan", "check a reordered floor fan with its shared vertex shifted 1/64 m along X"),
        ("crossing", "check a triangle moving across the centered fan at 1 m/s"),
        ("plate-crossing", "check a two-triangle plate moving across the centered fan at 1 m/s"),
        ("double-fan", "check a four-triangle plate moving across the centered fan at 1 m/s"),
        ("tilted-fan", "check the four-triangle plate tilted about both X and Y"),
        ("fan-bodies", "use four independent triangle bodies for the fan"),
        ("fan-bodies-reversed", "insert the four fan bodies in reverse"),
        ("fan-bodies-crossing", "cross the independent fan at 1 m/s"),
        ("fan-bodies-crossing-reversed", "cross the independent fan inserted in reverse"),
        ("wide-floor", "widen the upper triangle of the independent floor"),
        ("wide-reversed", "insert the wider upper triangle first"),
        ("raised-floor", "raise the upper triangle by 1/64 m"),
        ("raised-reversed", "insert the raised triangle first"),
        ("offset-floor", "move past the midpoint of the floor bounds centers"),
        ("offset-reversed", "insert the offset upper triangle first"),
        ("split-floor", "put the two floor triangles on independent fixed bodies"),
        ("split-reversed", "insert the upper floor body before the lower one"),
        ("fixed-append", "step the two fixed floors once before adding a touching triangle"),
        ("parallel-crossing", "align the plate edges with the strip boundaries"),
        ("shallow-crossing", "yaw the aligned plate by 1/1024 radian"),
        ("micro-crossing", "yaw the aligned plate by 1/1048576 radian"),
        ("bare-floor", "sweep only the moving plate"),
        ("bare-plate", "sweep only the fixed strip"),
        ("bare-envelope", "use only collision envelopes on the strip and plate"),
        ("bare-crossing", "drop the plate without sweeps or envelopes"),
        ("edge-crossing", "check a two-triangle plate overhanging both sides of a narrow strip"),
        ("edge-envelope", "check the strip and plate with a 1/128 m envelope on each"),
    ]:
        mode.add_argument("--" + name, dest="mode", action="store_const", const=name, help=help_text)
    args = parser.parse_args()
    compare(args.folder, args.mode)
