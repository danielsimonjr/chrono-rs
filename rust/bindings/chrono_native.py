"""Standard-library adapter to the chrono_rs rigid-body C ABI."""
from ctypes import CDLL, Structure, c_double, c_int32, c_uint32
from math import isfinite


class Motion(Structure):
    _fields_ = [(k, c_double) for k in ("time", "x", "y", "z", "vx", "vy", "vz")]

    @property
    def position(self):
        return (self.x, self.y, self.z)

    @property
    def velocity(self):
        return (self.vx, self.vy, self.vz)


def _vector(values, n=3):
    v = tuple(values)
    if len(v) != n or not all(map(isfinite, v)):
        raise ValueError("Expected finite coordinates")
    return v


def _index(i):
    if type(i) is not int or not 0 <= i <= 0x7fffffff:
        raise IndexError("Invalid body index")
    return i


class World:
    """Use as a context manager, or call close() after use."""

    _id = 0

    def __copy__(self):
        raise TypeError("World handles cannot be copied")

    def __deepcopy__(self, memo):
        raise TypeError("World handles cannot be copied")

    def __init__(self, library, gravity=(0, 0, -9.81), iterations=50, tolerance=0.):
        self._id = 0
        if type(iterations) is not int or not 0 < iterations <= 0xffffffff:
            raise ValueError("Invalid iteration count")
        lib = CDLL(str(library))
        u, i, f = c_uint32, c_int32, c_double
        for name, result, args in [
            ("create", u, [f, f, f, u, f]),
            ("destroy", i, [u]),
            ("body", i, [u, f, i] + [f] * 10),
            ("revolute", i, [u, u, u] + [f] * 7),
            ("step", i, [u, f]),
            ("motion", Motion, [u, u]),
        ]:
            func = getattr(lib, "chrono_rs_" + name)
            func.restype, func.argtypes = result, args
        self._lib = lib
        self._id = lib.chrono_rs_create(*_vector(gravity), iterations, tolerance)
        if not self._id:
            raise ValueError("Invalid system configuration")

    def close(self):
        if self._id:
            self._lib.chrono_rs_destroy(self._id)
            self._id = 0

    def __enter__(self):
        if not self._id:
            raise RuntimeError("World already closed")
        return self

    def __exit__(self, *_):
        self.close()

    def __del__(self):
        self.close()

    def add_body(self, mass=1., *, fixed=False, position=(0, 0, 0),
                 rotation=(1, 0, 0, 0), inertia=(1, 1, 1)):
        if not isinstance(fixed, bool):
            raise ValueError("fixed must be a Boolean")
        body = self._lib.chrono_rs_body(self._id, mass, fixed, *_vector(position),
                                        *_vector(rotation, 4), *_vector(inertia))
        if body < 0:
            raise ValueError("Body creation failed")
        return body

    def add_revolute(self, a, b, pivot, rotation):
        joint = self._lib.chrono_rs_revolute(self._id, _index(a), _index(b),
                                              *_vector(pivot), *_vector(rotation, 4))
        if joint < 0:
            raise ValueError("Revolute joint creation failed")
        return joint

    def step(self, dt):
        if not self._lib.chrono_rs_step(self._id, dt):
            raise ValueError("Invalid time step or simulation failure")

    def motion(self, body):
        state = self._lib.chrono_rs_motion(self._id, _index(body))
        if not isfinite(state.time):
            raise IndexError("Unknown body or closed world")
        return state
