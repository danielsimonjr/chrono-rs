#!/usr/bin/env bash
# Usage: bash src/tests/rust/fmi-units.sh BUILD OUT
# BUILD is the static Chrono FMI build of fmi-description.sh with the targets
# FMU2cs_PathFollowerDriver and FMU2me_PathFollowerDriver built. The real FMU
# libraries are loaded through their FMI 2.0 C interface.
#
# Headerless fmi-units.csv, 17 significant digits:
#   cs, k, time, interval, x, y, yaw, speed, target_speed, steering, throttle, braking
#     (co-simulation: the reference frame moves along a weaving line; each row is
#      one DoStep of `interval` and the outputs after it. k = 0 holds init_loc.x,
#      init_loc.y and init_yaw after initialization in place of x, y, yaw.)
#   cs2, 0, 0, 0, init_loc.x, init_loc.y, init_yaw, 0, 0, steering, throttle, braking
#     (co-simulation on data/vehicle/paths/sample.txt, whose first segment rises)
#   me, k, time, h, x, y, yaw, speed, target_speed, steering, throttle, braking,
#      sentinel xyz, target xyz, err_lat, err_long, der0, der1
#     (model exchange: SetTime, SetContinuousStates, inputs, GetDerivatives, then
#      an explicit Euler update of both states by the driver.)
set -euo pipefail
build=$(realpath "${1:?Provide the static Chrono FMI build directory}")
mkdir -p "${2:?Provide the output directory}"
out=$(realpath "$2")
setting() { sed -n "s/^$1:[^=]*=//p" "$build/CMakeCache.txt"; }
python3 - "$build/bin/vehicleFMU" "$out/fmi-units.csv" "$(setting CMAKE_HOME_DIRECTORY)" <<'PY'
import ctypes as c, math, sys
from pathlib import Path
from xml.etree import ElementTree

root_dir = Path(sys.argv[1])
rows = []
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

def load(name, kind):
    d = root_dir / name
    desc = ElementTree.parse(d / "modelDescription.xml").getroot()
    refs = {v.get("name"): int(v.get("valueReference")) for v in desc.find("ModelVariables")}
    lib = c.CDLL(str(d / "binaries" / "linux64" / f"{name}.so"))
    def fn(n, res, *args):
        f = getattr(lib, "fmi2" + n); f.argtypes = args; f.restype = res; return f
    h = c.c_void_p
    inst = fn("Instantiate", h, c.c_char_p, c.c_int, c.c_char_p, c.c_char_p, c.POINTER(Callbacks), c.c_int, c.c_int)
    comp = inst(b"unit", kind, desc.get("guid").encode(), (d / "resources").as_uri().encode(), c.byref(callbacks), 0, 0)
    assert comp
    api = {n: fn(n, c.c_int, h, *a) for n, a in {
        "SetupExperiment": (c.c_int, c.c_double, c.c_double, c.c_int, c.c_double),
        "EnterInitializationMode": (), "ExitInitializationMode": (),
        "DoStep": (c.c_double, c.c_double, c.c_int), "SetTime": (c.c_double,),
        "SetContinuousStates": (c.POINTER(c.c_double), c.c_size_t),
        "GetDerivatives": (c.POINTER(c.c_double), c.c_size_t),
        "SetReal": (c.POINTER(c.c_uint32), c.c_size_t, c.POINTER(c.c_double)),
        "GetReal": (c.POINTER(c.c_uint32), c.c_size_t, c.POINTER(c.c_double)),
        "SetString": (c.POINTER(c.c_uint32), c.c_size_t, c.POINTER(c.c_char_p)),
    }.items()}
    def call(n, *a):
        status = api[n](comp, *a)
        assert status == 0, (n, status)
    def set_real(values):
        names = list(values)
        call("SetReal", (c.c_uint32 * len(names))(*[refs[k] for k in names]), len(names),
             (c.c_double * len(names))(*[values[k] for k in names]))
    def get_real(names):
        out = (c.c_double * len(names))()
        call("GetReal", (c.c_uint32 * len(names))(*[refs[k] for k in names]), len(names), out)
        return list(out)
    def set_string(name, value):
        call("SetString", (c.c_uint32 * 1)(refs[name]), 1, (c.c_char_p * 1)(value.encode()))
    call.set_string = set_string
    return call, set_real, get_real

def frame(t):
    # A weaving reference frame along the path start, into the lane change: unit quaternion about Z, speed through the target.
    x = -40.0 + 9.0 * t
    y = -125.0 + 0.6 * math.sin(0.9 * t) - 0.2
    yaw = 0.15 * math.sin(1.3 * t + 0.4)
    speed = 9.0 + 4.0 * math.sin(0.7 * t)
    # Full throttle, then a target just below the speed (the throttle-above-threshold
    # branch), then braking.
    target = 14.0 if t < 1.0 else 11.5 if t < 1.5 else 10.0 if t < 3.0 else 6.0
    return x, y, yaw, speed, target

def frame_values(x, y, yaw, speed):
    return {"ref_frame.pos.x": x, "ref_frame.pos.y": y, "ref_frame.pos.z": 0.3,
            "ref_frame.rot.e0": math.cos(yaw / 2), "ref_frame.rot.e1": 0.0, "ref_frame.rot.e2": 0.0,
            "ref_frame.rot.e3": math.sin(yaw / 2),
            "ref_frame.pos_dt.x": speed * math.cos(yaw), "ref_frame.pos_dt.y": speed * math.sin(yaw),
            "ref_frame.pos_dt.z": 0.0}

def g(v):
    return f"{float(v):.17g}"

# Co-simulation: steering gains with integral and derivative action, a step of
# 4 ms and communication intervals that are not multiples of it. The speed loop
# keeps Ki = Kd = 0: ChSpeedController leaves m_err, m_erri and m_errd
# uninitialized (ChSpeedController.cpp:33) and the unit never calls Reset, so
# any other gain multiplies indeterminate memory.
call, set_real, get_real = load("FMU2cs_PathFollowerDriver", 1)
call("SetupExperiment", 0, 0.0, 0.0, 0, 0.0)
call("EnterInitializationMode")
set_real({"step_size": 0.004, "Ki_steering": 0.05, "Kd_steering": 0.02, "Kp_speed": 0.6,
          "throttle_threshold": 0.3, "look_ahead_dist": 4.5})
call("ExitInitializationMode")
init = get_real(["init_loc.x", "init_loc.y", "init_yaw"])
rows.append(["cs", 0, 0.0, 0.0] + init + [0.0, 0.0] + get_real(["steering", "throttle", "braking"]))
t = 0.0
for k in range(1, 241):
    interval = 0.025 if k % 7 else 0.0137
    x, y, yaw, speed, target = frame(t)
    set_real(dict(frame_values(x, y, yaw, speed), target_speed=target))
    call("DoStep", t, interval, 1)
    t += interval
    rows.append(["cs", k, t, interval, x, y, yaw, speed, target] + get_real(["steering", "throttle", "braking"]))

# A path whose first segment rises (data/vehicle/paths/sample.txt): init_yaw
# and the frame CreateDriver places at the path start.
call, set_real, get_real = load("FMU2cs_PathFollowerDriver", 1)
call("SetupExperiment", 0, 0.0, 0.0, 0, 0.0)
call("EnterInitializationMode")
call.set_string("path_file", sys.argv[3] + "/data/vehicle/paths/sample.txt")
call("ExitInitializationMode")
rows.append(["cs2", 0, 0.0, 0.0] + get_real(["init_loc.x", "init_loc.y", "init_yaw"]) + [0.0, 0.0] +
            get_real(["steering", "throttle", "braking"]))

# Model exchange, with the explicit Euler integration of a simple importer.
call, set_real, get_real = load("FMU2me_PathFollowerDriver", 0)
call("SetupExperiment", 0, 0.0, 0.0, 0, 0.0)
call("EnterInitializationMode")
set_real({"Ki_steering": 0.05, "Ki_speed": 0.1, "throttle_threshold": 0.3, "look_ahead_dist": 4.5})
call("ExitInitializationMode")
q = [0.01, -0.02]
h = 0.01
outputs = ["steering", "throttle", "braking", "sentinel_loc.x", "sentinel_loc.y", "sentinel_loc.z",
           "target_loc.x", "target_loc.y", "target_loc.z", "err_lat", "err_long"]
for k in range(200):
    t = k * h
    call("SetTime", t)
    call("SetContinuousStates", (c.c_double * 2)(*q), 2)
    x, y, yaw, speed, target = frame(t)
    set_real(dict(frame_values(x, y, yaw, speed), target_speed=target))
    d = (c.c_double * 2)()
    call("GetDerivatives", d, 2)
    rows.append(["me", k, t, h, x, y, yaw, speed, target] + get_real(outputs) + list(d))
    q = [q[0] + h * d[0], q[1] + h * d[1]]

with open(sys.argv[2], "w") as f:
    for r in rows:
        f.write(",".join([r[0], str(r[1])] + [g(v) for v in r[2:]]) + "\n")
PY
