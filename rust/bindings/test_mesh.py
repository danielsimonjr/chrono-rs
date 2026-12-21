"""Compare scalar mesh contact against the two C++ spinning-tip traces."""
import csv
from pathlib import Path
import sys
from unittest import TestCase

from chrono_native import World


DT = 1 / 1024
SWEEP = 1 / 32


def add_mesh(world, lower, flat):
    if lower:
        h = 0 if flat else .5
        body = world.add_body(mass=5)
        vertices = [(0, 0, 0), (-2, -2, h), (2, -2, h), (0, 2, h)]
        faces = [(0, 1, 2), (0, 2, 3), (0, 3, 1)]
        world.set_velocity(body, (-.25, .125, 0), (-.125, .25, -.5))
    else:
        body = world.add_body(mass=3, position=(-1 / 16, 0, 2 * SWEEP - 1 / 1024))
        vertices = [(.0625, 0, 0), (-.2, .2, .25), (.2, .2, .25), (0, .375, .375)]
        faces = [(0, 1, 2), (1, 3, 2)]
        world.set_velocity(body, (1.25, -.25, -.125), (.5, 1, 2))
    world.attach_mesh(body, vertices, faces, SWEEP)
    return body


def replay(library, table, flat):
    with table.open(newline="", encoding="ascii") as data:
        rows = [list(map(float, row)) for row in csv.reader(data)]
    if len(rows) != 128:
        raise AssertionError((table, len(rows)))
    for nsc in (0, 1):
        for reverse in (0, 1):
            with World(library, gravity=(0, 0, 0)) as world:
                if nsc:
                    world.set_mesh_nsc(friction=1 / 16, max_recovery_speed=.01)
                else:
                    world.set_mesh_hertz()
                if reverse:
                    tip = add_mesh(world, False, flat)
                    plate = add_mesh(world, True, flat)
                else:
                    plate = add_mesh(world, True, flat)
                    tip = add_mesh(world, False, flat)
                for step in range(1, 33):
                    index = 64 * nsc + 32 * reverse + step - 1
                    row = rows[index]
                    if row[:4] != [nsc, reverse, step, step * DT] or len(row) != 43 + 17 * row[4]:
                        raise AssertionError((table, index, row[:5]))
                    push = 64 if step <= 12 else -512
                    world.apply_force(plate, (0, 0, push))
                    world.apply_force(tip, (0, 0, -push))
                    world.step(DT)
                    # Both files store the tip first regardless of insertion order.
                    for body, offset in ((tip, 5), (plate, 24)):
                        motion = world.motion(body)
                        load = world.contact_load(body)
                        if motion.time != row[3] or load.time != row[3]:
                            raise AssertionError((table, index, motion.time, load.time))
                        for start, vector, tol in (
                            (offset, motion.position, 1e-12),
                            (offset + 7, motion.velocity, 1e-12),
                            (offset + 13, load.force, 1e-10),
                            (offset + 16, load.torque, 1e-10),
                        ):
                            for j, value in enumerate(vector, start):
                                if not abs(value - row[j]) < tol:
                                    raise AssertionError((table, index, j, value, row[j]))


def validation(library):
    check = TestCase()
    vertices = [(0, 0, 0), (1, 0, 0), (0, 1, 0)]
    faces = [(0, 1, 2)]

    def interrupted():
        yield vertices[0]
        raise RuntimeError("Source interrupted")

    with World(library) as world:
        body = world.add_body()
        other = world.add_body()
        check.assertRaises(RuntimeError, world.attach_mesh, body, interrupted(), faces)
        for face in [(0, 1), (0, 1, 1), (0, 1, 3), (-1, 1, 2), (2**32, 1, 2), (False, 1, 2)]:
            check.assertRaises(ValueError, world.attach_mesh, body, vertices, [face])
        check.assertRaises(ValueError, world.attach_mesh, body, vertices, faces, -1)
        check.assertRaises(ValueError, world.attach_mesh, body, [(0, 1, float("nan"))], faces)
        check.assertRaises(ValueError, world.set_mesh_nsc, -1)
        check.assertRaises(ValueError, world.set_mesh_nsc, .5, float("inf"))
        check.assertRaises(ValueError, world.set_velocity, body, (1, 2))
        check.assertRaises(ValueError, world.apply_force, body, (float("inf"), 0, 0))
        check.assertRaises(IndexError, world.contact_load, 2**32)
        check.assertRaises(IndexError, world.contact_load, other + 1)
        world.attach_mesh(body, iter(vertices), iter(faces))
        check.assertRaises(ValueError, world.attach_mesh, body, vertices, faces)
        world.set_mesh_nsc()
        world.set_velocity(body, (1, 0, 0))
        world.step(DT)
        check.assertRaises(ValueError, world.set_mesh_hertz)
        check.assertRaises(ValueError, world.attach_mesh, other, vertices, faces)
    check.assertRaises(IndexError, world.contact_load, body)


if __name__ == "__main__":
    library, directory = sys.argv[1:]
    validation(library)
    replay(library, Path(directory) / "mesh-vertex-spin.csv", False)
    replay(library, Path(directory) / "mesh-vertex-flat.csv", True)
