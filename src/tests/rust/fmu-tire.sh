#!/usr/bin/env bash
# Usage: bash src/tests/rust/fmu-tire.sh BUILD OUT
# BUILD is the static Chrono FMI build of fmi-description.sh with the target
# FMU2cs_ForceElementTire built. The real FMU library is loaded through its
# FMI 2.0 C interface with its own resources (TMeasyTire.json).
#
# Headerless fmu-tire.csv, 17 significant digits, one row per DoStep:
#   scene, k, time, interval, step_size,
#   pos xyz, rot e0..e3, lin_vel xyz, ang_vel xyz, terrain_height, normal xyz, terrain_mu,
#   wheel_load.point xyz, wheel_load.force xyz, wheel_load.moment xyz, query_point xyz
# The inputs are set before the DoStep and the outputs read after it.
#   scene 0: step_size 1 ms, intervals of 1 ms, flat terrain at height 0: rolling with
#            slip, camber, a lift off the ground and a landing.
#   scene 1: step_size 1 ms, intervals of 2.5 ms (steps of 1, 1 and 0.5 ms), a tilted
#            normal, terrain heights other than 0 and a wheel center below the terrain.
#   scene 2: step_size 4 ms, intervals of 10 ms and 3 ms.
#   scene 3: as scene 2 on level terrain at height 0, creeping through standstill, where the
#            bristles and the friction coefficient shape the force.
#   scene 4: as scene 3 with step_size 1 ms and intervals of 1 ms.
#   scene 5: as scene 1 with a lateral tilt: the normal leans along Y as well as X.
set -euo pipefail
build=$(realpath "${1:?Provide the static Chrono FMI build directory}")
mkdir -p "${2:?Provide the output directory}"
out=$(realpath "$2")
python3 - "$build/bin/vehicleFMU" "$out/fmu-tire.csv" <<'PY'
import ctypes as c, math, sys
from pathlib import Path
from xml.etree import ElementTree

root_dir = Path(sys.argv[1])
logger_t = c.CFUNCTYPE(None, c.c_void_p, c.c_char_p, c.c_int, c.c_char_p, c.c_char_p)
alloc_t = c.CFUNCTYPE(c.c_void_p, c.c_size_t, c.c_size_t)
free_t = c.CFUNCTYPE(None, c.c_void_p)
libc = c.CDLL(None)
libc.calloc.restype = c.c_void_p
libc.calloc.argtypes = c.c_size_t, c.c_size_t
libc.free.argtypes = (c.c_void_p,)
class Callbacks(c.Structure):
    _fields_ = [("logger", logger_t), ("allocate", alloc_t), ("free", free_t), ("step", c.c_void_p), ("env", c.c_void_p)]
keep = [logger_t(lambda *a: None), alloc_t(lambda n, s: libc.calloc(n, s)), free_t(lambda p: libc.free(p))]
callbacks = Callbacks(keep[0], keep[1], keep[2], None, None)
name = "FMU2cs_ForceElementTire"
d = root_dir / name
desc = ElementTree.parse(d / "modelDescription.xml").getroot()
refs = {v.get("name"): int(v.get("valueReference")) for v in desc.find("ModelVariables")}
lib = c.CDLL(str(d / "binaries" / "linux64" / f"{name}.so"))

def unit():
    def fn(n, res, *args):
        f = getattr(lib, "fmi2" + n); f.argtypes = args; f.restype = res; return f
    h = c.c_void_p
    inst = fn("Instantiate", h, c.c_char_p, c.c_int, c.c_char_p, c.c_char_p, c.POINTER(Callbacks), c.c_int, c.c_int)
    comp = inst(b"tire", 1, desc.get("guid").encode(), (d / "resources").as_uri().encode(), c.byref(callbacks), 0, 0)
    assert comp
    api = {n: fn(n, c.c_int, h, *a) for n, a in {
        "SetupExperiment": (c.c_int, c.c_double, c.c_double, c.c_int, c.c_double),
        "EnterInitializationMode": (), "ExitInitializationMode": (),
        "DoStep": (c.c_double, c.c_double, c.c_int),
        "SetReal": (c.POINTER(c.c_uint32), c.c_size_t, c.POINTER(c.c_double)),
        "GetReal": (c.POINTER(c.c_uint32), c.c_size_t, c.POINTER(c.c_double)),
    }.items()}
    def call(n, *a):
        status = api[n](comp, *a)
        assert status == 0, (n, status)
    def set_real(values):
        names = list(values)
        call("SetReal", (c.c_uint32 * len(names))(*[refs[k] for k in names]), len(names),
             (c.c_double * len(names))(*[values[k] for k in names]))
    def get_real(names):
        o = (c.c_double * len(names))()
        call("GetReal", (c.c_uint32 * len(names))(*[refs[k] for k in names]), len(names), o)
        return list(o)
    return call, set_real, get_real

def vec(p):
    return [f"{p}.x", f"{p}.y", f"{p}.z"]
INPUTS = vec("wheel_state.pos") + [f"wheel_state.rot.e{i}" for i in range(4)] + vec("wheel_state.lin_vel") + \
    vec("wheel_state.ang_vel") + ["terrain_height"] + vec("terrain_normal") + ["terrain_mu"]
OUTPUTS = vec("wheel_load.point") + vec("wheel_load.force") + vec("wheel_load.moment") + vec("query_point")

def state(scene, t):
    """Spindle and terrain inputs at time t."""
    radius = 0.4699
    camber = 0.06 * math.sin(2.1 * t)
    yaw = 0.08 * math.sin(1.3 * t + 0.2)
    # rotation: yaw about Z, then camber about X
    cy, sy, cc, sc = math.cos(yaw / 2), math.sin(yaw / 2), math.cos(camber / 2), math.sin(camber / 2)
    rot = [cy * cc, cy * sc, sy * sc, sy * cc]
    speed = 0.3 * math.sin(6.0 * t) if scene in (3, 4) else 6.0 + 2.0 * math.sin(0.9 * t)
    lin = [speed, 0.6 * math.sin(8.0 * t), 0.05 * math.cos(3.0 * t)]
    # spin: driving slip, then braking slip
    slip = 0.08 * math.sin(9.0 * t)
    spin = (1.0 + slip) * speed / 0.45
    axle = [2 * (rot[1] * rot[2] - rot[0] * rot[3]), rot[0] ** 2 - rot[1] ** 2 + rot[2] ** 2 - rot[3] ** 2,
            2 * (rot[2] * rot[3] + rot[0] * rot[1])]
    ang = [spin * a + 0.2 * k for a, k in zip(axle, [0.0, 0.0, math.cos(1.3 * t)])]
    z = 0.448 + 0.006 * math.sin(4.0 * t)
    if scene == 0 and 0.30 < t < 0.42:
        z = radius + 0.02          # lifted: no contact
    height, normal = 0.0, [0.0, 0.0, 1.0]
    if scene in (1, 2, 5):
        tilt = 0.05 * math.sin(0.7 * t)
        normal = [math.sin(tilt), 0.0, math.cos(tilt)]
        if scene == 5:
            roll = 0.07 * math.sin(1.1 * t + 0.3) + 0.04
            normal = [math.sin(tilt) * math.cos(roll), math.sin(roll), math.cos(tilt) * math.cos(roll)]
        height = 0.03 * math.sin(1.9 * t)
        if 0.25 < t < 0.275:
            height = z + 0.01      # wheel center below the terrain height
        elif 0.275 <= t < 0.3:
            height = z             # at the terrain height: still no contact
    mu = 0.8 if t < 0.2 else 0.55 + 0.1 * math.sin(5.0 * t)
    return [speed * t, 0.1 * math.sin(t), z] + rot + lin + ang + [height] + normal + [mu]

def g(v):
    return f"{float(v):.17g}"

rows = []
for scene, step_size, intervals in ((0, 1e-3, [1e-3] * 600), (1, 1e-3, [2.5e-3] * 240),
                                     (2, 4e-3, [1e-2 if k % 3 else 3e-3 for k in range(90)]),
                                     (3, 4e-3, [1e-2 if k % 3 else 3e-3 for k in range(90)]),
                                     (4, 1e-3, [1e-3] * 300), (5, 1e-3, [2.5e-3] * 240)):
    call, set_real, get_real = unit()
    call("SetupExperiment", 0, 0.0, 0.0, 0, 0.0)
    call("EnterInitializationMode")
    set_real({"step_size": step_size})
    call("ExitInitializationMode")
    t = 0.0
    for k, interval in enumerate(intervals):
        values = state(scene, t)
        set_real(dict(zip(INPUTS, values)))
        call("DoStep", t, interval, 1)
        rows.append([scene, k, t, interval, step_size] + values + get_real(OUTPUTS))
        t += interval

with open(sys.argv[2], "w") as f:
    for r in rows:
        f.write(",".join(g(v) if isinstance(v, float) else str(v) for v in r) + "\n")
PY
