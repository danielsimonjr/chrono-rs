"""Compare both Chrono Lock pendulums at 10 ms intervals."""
import copy
import csv
import math
import sys
from chrono_native import World


def replay(library, table):
    with open(table, newline="", encoding="ascii") as data:
        rows = list(csv.reader(data))
    if len(rows) != 1002:
        raise ValueError("Expected two trajectories")
    for case in (0, 1):
        with World(library, gravity=(0, 0, -9.80665), iterations=300, tolerance=5e-8) as world:
            p = (1., 2., 3.) if case else (0., 0., 0.)
            h = -math.pi / (8 if case else 4)
            q = (math.cos(h), math.sin(h), 0., 0.)
            for duplicate in (copy.copy, copy.deepcopy):
                try:
                    duplicate(world)
                except TypeError:
                    continue
                raise AssertionError("Duplicated handle ownership")
            base = world.add_body(fixed=True)
            bob = world.add_body(position=(p[0] + 2., p[1], p[2]), rotation=q, inertia=(.04, .1, .1))
            world.add_revolute(bob, base, p, q)
            for i in range(501):
                if i:
                    for _ in range(20):
                        world.step(.0005)
                motion = world.motion(bob)
                actual = [case, motion.time, *motion.position, *motion.velocity]
                row = rows[case * 501 + i]
                if len(row) != 8 or not all(abs(float(a) - b) < 1e-9 for a, b in zip(row, actual)):
                    raise AssertionError((i, row, actual))
        try:
            world.motion(bob)
        except IndexError:
            continue
        raise AssertionError("A released world returned data")


if __name__ == "__main__":
    replay(*sys.argv[1:])
