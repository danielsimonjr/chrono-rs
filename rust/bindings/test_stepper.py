"""Replay the timesteppers of a compiled ChSystem and a custom collision callback through the C ABI."""
import csv
import gc
import math
import sys
from chrono_native import TIMESTEPPERS, CustomCollisionCallback, World

TOLERANCE = 1e-11


def table(path, rows):
    with open(path, newline="", encoding="ascii") as data:
        result = [[float(v) for v in row] for row in csv.reader(data)]
    if len(result) != rows:
        raise ValueError("Unexpected table")
    return result


def refused(kind, call, *args, **options):
    try:
        call(*args, **options)
    except kind as error:
        return error
    raise AssertionError("A call was accepted")


def rotation(axis, angle):
    n = math.sqrt(sum(x * x for x in axis))
    return (math.cos(angle / 2), *(math.sin(angle / 2) * x / n for x in axis))


def row(world, body):
    motion, turn = world.motion(body), world.rotation(body)
    return [motion.time, *motion.position, *turn.orientation, *motion.velocity, *turn.angular_velocity]


def difference(expected, actual):
    if len(expected) != len(actual):
        raise AssertionError("Row lengths")
    return max(abs(a - b) if math.isfinite(b) else math.inf for a, b in zip(expected, actual))


def scene(world, kind, name):
    """The free body (0) and the rod pendulums (1, 3) of core-system-implicit.sh."""
    ground = world.add_body(fixed=True)
    free = kind == 0
    body = world.add_body(2. if free else 1.5, position=(1, .5, 0), rotation=rotation((1, 2, 3), .3),
                          inertia=(.4, .7, 1.1) if free else (.2, .3, .4))
    world.set_velocity(body, (1, .5, 0) if free else (0, 0, .5), (1.5, -2, 3))
    if not free:
        world.add_rod(ground, body, (0, 0, 0), (-.2, .1, 0))
        world.step(.02 if kind == 3 else .01)
    if kind == 3:
        world.set_timestepper(name, alpha=-.3, gamma=.5, beta=.25, max_iterations=3, relative_tolerance=1e-6,
                              state_tolerance=1e-6, multiplier_tolerance=1e-6)
    else:
        world.set_timestepper(name)
    # ChSystemNSC keeps its PSOR solver in scene 0; without constraints the direct solve gives the same step, but
    # that solver ignores the mass factor of HHT.
    world.set_solver("sparse_qr" if kind else "sparse_lu")
    return body


def timesteppers(library, path):
    worst, count, world, last = 0., 0, None, None
    for values in table(path, 423):
        kind, name, step = int(values[0]), TIMESTEPPERS[int(values[1])], int(values[2])
        if kind == 2 or kind == 0 and name == "HHT":
            continue
        if last != (kind, name):
            if world:
                world.close()
            world, last = World(library, gravity=(0, -9.81, 0)), (kind, name)
            body = scene(world, kind, name)
            assert step == 1 and world.timestepper == name
        dt = .02 if kind == 3 else .01
        if len(values) == 4:
            before = row(world, body)
            refused(ValueError, world.step, dt)
            assert row(world, body) == before
            continue
        world.step(dt)
        worst = max(worst, difference([values[3], *values[11:24]], row(world, body)))
        count += 1
    world.close()
    print(f"timesteppers: {count} states, {worst:.1e}")
    assert count > 300 and worst < TOLERANCE


class Plane(CustomCollisionCallback):
    calls = 0

    def __init__(self, ball):
        self.ball = ball

    def on_custom_collision(self, world):
        Plane.calls += 1
        x, y, z = world.motion(self.ball).position
        if z - .25 >= .03:
            return ()
        return [(0, self.ball, z - .25, (0, 0, 1), (x, y, 0), (x, y, z - .25))]


def callback(library, path):
    rows, worst = table(path, 61), 0.
    with World(library, iterations=300, tolerance=5e-8) as world:
        world.add_body(fixed=True)
        ball = world.add_body(2., position=(.1, -.2, .6), inertia=(.05, .05, .05))
        world.set_velocity(ball, (1, .3, 0), (1, -2, 3))
        # Only the world holds the callback (%ChKeepPythonDirector).
        world.register_custom_collision_callback(Plane(ball))
        gc.collect()
        for i, expected in enumerate(rows):
            for _ in range(5 if i else 0):
                world.step(.002)
            worst = max(worst, difference(expected[:14], row(world, ball)))
            assert len(world.contact_reports()) == expected[14]
        assert Plane.calls == 300
        failures(world, ball)
    print(f"collision callback: {len(rows)} states, {worst:.1e}")
    assert worst < TOLERANCE


def failures(world, ball):
    plane, = world._callbacks
    world.unregister_custom_collision_callback(plane)
    refused(ValueError, world.unregister_custom_collision_callback, plane)
    refused(TypeError, world.register_custom_collision_callback, plane.on_custom_collision)

    class Broken(CustomCollisionCallback):
        def on_custom_collision(self, world):
            raise KeyError("callback")

    class Slanted(CustomCollisionCallback):
        def on_custom_collision(self, world):
            return [(0, ball, 0., (0, 0, 2), (0, 0, 0), (0, 0, 0))]

    class Nested(CustomCollisionCallback):
        def on_custom_collision(self, world):
            world.step(.001)
            return ()

    before = row(world, ball)
    for kind, error in ((Broken, KeyError), (Slanted, ValueError)):
        item = kind()
        world.register_custom_collision_callback(item)
        refused(error, world.step, .002)
        assert row(world, ball) == before
        world.unregister_custom_collision_callback(item)
    world.register_custom_collision_callback(Nested())
    world.step(.002)
    assert abs(world.motion(ball).time - before[0] - .003) < 1e-12 and Plane.calls == 300


def validation(library):
    with World(library) as world:
        a, b = world.add_body(fixed=True), world.add_body(position=(1, 0, 0))
        assert world.timestepper == "EULER_IMPLICIT_LINEARIZED"
        for solver in ("sparse_lu", "sparse_qr", "unknown"):
            refused(ValueError, world.set_solver, solver)
        for solver in ("pjacobi", "bb", "apgd", "gmres", "bicgstab", "minres", "psor"):
            world.set_solver(solver)
        for name in ("CUSTOM", "EULER_EXPLICIT_I"):
            refused(ValueError, world.set_timestepper, name)
        for options in ({"alpha": .1}, {"alpha": math.nan}, {"max_iterations": 1001}, {"max_iterations": -1},
                        {"relative_tolerance": -1.}, {"state_tolerance": math.inf}):
            refused(ValueError, world.set_timestepper, "HHT", **options)
            assert world.timestepper == "EULER_IMPLICIT_LINEARIZED"
        refused(ValueError, world.add_rod, a, a, (0, 0, 0), (1, 0, 0))
        refused(ValueError, world.add_rod, a, b, (1, 0, 0), (0, 0, 0))
        refused(ValueError, world.add_rod, a, 2, (0, 0, 0), (0, 0, 0))
        world.set_timestepper("HHT")
        world.set_solver("sparse_lu")
        # Another type goes back to the PSOR solver, which the revolute pendulum of test_pendulum.py replays.
        world.set_timestepper("EULER_IMPLICIT_LINEARIZED")
        refused(ValueError, world.set_solver, "sparse_lu")


if __name__ == "__main__":
    lib, tables = sys.argv[1:]
    timesteppers(lib, tables + "/core-system-implicit.csv")
    callback(lib, tables + "/binding-callback.csv")
    validation(lib)
