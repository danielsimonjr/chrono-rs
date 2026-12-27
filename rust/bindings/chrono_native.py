"""Standard-library adapter to the chrono_rs rigid-body C ABI."""
from ctypes import CDLL, CFUNCTYPE, Structure, c_double, c_int32, c_uint32, c_uint64
from math import isfinite
from weakref import ref


class Motion(Structure):
    _fields_ = [(k, c_double) for k in ("time", "x", "y", "z", "vx", "vy", "vz")]

    @property
    def position(self):
        return (self.x, self.y, self.z)

    @property
    def velocity(self):
        return (self.vx, self.vy, self.vz)


class Rotation(Structure):
    """Local-to-world unit quaternion and world angular velocity (rad/s)."""

    _fields_ = [(k, c_double) for k in ("time", "w", "x", "y", "z", "wx", "wy", "wz")]

    @property
    def orientation(self):
        return (self.w, self.x, self.y, self.z)

    @property
    def angular_velocity(self):
        return (self.wx, self.wy, self.wz)


class Wrench(Structure):
    """Net contact force and moment at the current mass center in world axes."""

    _fields_ = [(k, c_double) for k in ("time", "fx", "fy", "fz", "tx", "ty", "tz")]

    @property
    def force(self):
        return (self.fx, self.fy, self.fz)

    @property
    def torque(self):
        return (self.tx, self.ty, self.tz)


class _ContactCount(Structure):
    _fields_ = [("time", c_double), ("count", c_int32), ("reserved", c_int32)]


class ContactReport(Structure):
    """Pre-step geometry in world coordinates and reaction on body b.

    The normal points from a to b. Torque is the direct contact couple,
    excluding the moment of the force. Time identifies the completed step.
    """

    _fields_ = [("time", c_double), ("a", c_uint32), ("b", c_uint32)] + [
        (k, c_double) for k in ("depth", "nx", "ny", "nz", "ax", "ay", "az",
                                "bx", "by", "bz", "radius", "fx", "fy", "fz",
                                "tx", "ty", "tz")
    ]

    @property
    def normal(self):
        return (self.nx, self.ny, self.nz)

    @property
    def point_a(self):
        return (self.ax, self.ay, self.az)

    @property
    def point_b(self):
        return (self.bx, self.by, self.bz)

    @property
    def force(self):
        return (self.fx, self.fy, self.fz)

    @property
    def torque(self):
        return (self.tx, self.ty, self.tz)


SOLVERS = ("psor", "pjacobi", "bb", "apgd", "sparse_lu", "sparse_qr", "gmres", "bicgstab", "minres")
# ChTimestepper::Type in the order of its values.
TIMESTEPPERS = ("EULER_EXPLICIT_I", "EULER_EXPLICIT_II", "EULER_SEMI_IMPLICIT", "RUNGE_KUTTA", "HEUN", "LEAPFROG",
                "EULER_IMPLICIT", "EULER_IMPLICIT_LINEARIZED", "EULER_IMPLICIT_PROJECTED", "TRAPEZOIDAL",
                "TRAPEZOIDAL_LINEARIZED", "NEWMARK", "HHT")
_Callback = CFUNCTYPE(c_int32, c_uint32, c_uint32)


class CustomCollisionCallback:
    """Base class of ChSystem::CustomCollisionCallback: override on_custom_collision.

    It runs before each step and returns the contacts to add, each
    (a, b, distance, normal, point_a, point_b) in world axes with the unit
    normal from a to b and a negative distance for penetration.
    """

    def on_custom_collision(self, world):
        return ()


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
    _callbacks = ()

    def __copy__(self):
        raise TypeError("World handles cannot be copied")

    def __deepcopy__(self, memo):
        raise TypeError("World handles cannot be copied")

    def __init__(self, library, gravity=(0, 0, -9.81), iterations=50, tolerance=0.):
        self._id = 0
        if type(iterations) is not int or not 0 < iterations <= 0xffffffff:
            raise ValueError("Invalid iteration count")
        self._bind(library)
        self._id = self._lib.chrono_rs_create(*_vector(gravity), iterations, tolerance)
        if not self._id:
            raise ValueError("Invalid system configuration")

    def _bind(self, library):
        lib = CDLL(str(library))
        u, i, f = c_uint32, c_int32, c_double
        for name, result, args in [
            ("create", u, [f, f, f, u, f]),
            ("destroy", i, [u]),
            ("body", i, [u, f, i] + [f] * 10),
            ("revolute", i, [u, u, u] + [f] * 7),
            ("step", i, [u, f]),
            ("motion", Motion, [u, u]),
            ("mesh_begin", u, []),
            ("mesh_drop", None, [u]),
            ("vertex", i, [u, f, f, f]),
            ("triangle", i, [u, u, u, u]),
            ("mesh_attach", i, [u, u, u, f]),
            ("mesh_contact", i, [u, i, f, f]),
            ("velocity", i, [u, u] + [f] * 6),
            ("force", i, [u, u, f, f, f]),
            ("contact_load", Wrench, [u, u]),
        ]:
            func = getattr(lib, "chrono_rs_" + name)
            func.restype, func.argtypes = result, args
        self._has_reports = hasattr(lib, "chrono_rs_contact_count") and hasattr(lib, "chrono_rs_contact_report")
        if self._has_reports:
            lib.chrono_rs_contact_count.restype = _ContactCount
            lib.chrono_rs_contact_count.argtypes = [u]
            lib.chrono_rs_contact_report.restype = ContactReport
            lib.chrono_rs_contact_report.argtypes = [u, f, u]
        if hasattr(lib, "chrono_rs_rotation"):
            lib.chrono_rs_rotation.restype = Rotation
            lib.chrono_rs_rotation.argtypes = [u, u]
        if hasattr(lib, "chrono_rs_contact_resistance"):
            lib.chrono_rs_contact_resistance.restype = i
            lib.chrono_rs_contact_resistance.argtypes = [u, u, f, f]
        if hasattr(lib, "chrono_rs_collision_envelope"):
            lib.chrono_rs_collision_envelope.restype = i
            lib.chrono_rs_collision_envelope.argtypes = [u, u, f]
        self._has_steppers = hasattr(lib, "chrono_rs_collision_callback")
        if self._has_steppers:
            for name, args in [
                ("rod", [u, u, u] + [f] * 6),
                ("solver", [u, u]),
                ("timestepper", [u, u]),
                ("timestepper_type", [u]),
                ("implicit_timestepper", [u, u, f, f, i, f, f, f]),
                ("collision_callback", [u, _Callback]),
                ("custom_contact", [u, u, u] + [f] * 10),
            ]:
                func = getattr(lib, "chrono_rs_" + name)
                func.restype, func.argtypes = i, args
        self._has_checkpoint = hasattr(lib, "chrono_rs_checkpoint_save")
        if self._has_checkpoint:
            for name, result, args in [
                ("save", u, [u]),
                ("begin", u, [u]),
                ("size", u, [u]),
                ("word", c_uint64, [u, u]),
                ("push", i, [u, u, c_uint64]),
                ("restore", u, [u]),
                ("drop", None, [u]),
            ]:
                func = getattr(lib, "chrono_rs_checkpoint_" + name)
                func.restype, func.argtypes = result, args
        self._lib = lib

    def checkpoint(self):
        """Return portable rigid-system bytes, excluding transient contact reports."""
        if not self._has_checkpoint:
            raise RuntimeError("Checkpoint support unavailable")
        lib = self._lib
        transfer = lib.chrono_rs_checkpoint_save(self._id)
        if not transfer:
            raise RuntimeError("Cannot save world checkpoint")
        try:
            size = lib.chrono_rs_checkpoint_size(transfer)
            data = bytearray()
            for i in range(0, size, 8):
                word = lib.chrono_rs_checkpoint_word(transfer, i)
                data.extend(word.to_bytes(8, "little"))
            del data[size:]
            return bytes(data)
        finally:
            lib.chrono_rs_checkpoint_drop(transfer)

    @classmethod
    def from_checkpoint(cls, library, data):
        """Open an independent world from native or Wasm bytes (up to 64 MiB)."""
        if not isinstance(data, (bytes, bytearray, memoryview)):
            raise TypeError("Expected checkpoint bytes")
        if not 16 <= memoryview(data).nbytes <= 64 * 1024 * 1024:
            raise ValueError("Invalid checkpoint size")
        data = bytes(data)
        world = cls.__new__(cls)
        world._bind(library)
        if not world._has_checkpoint:
            raise RuntimeError("Checkpoint support unavailable")
        lib = world._lib
        transfer = lib.chrono_rs_checkpoint_begin(len(data))
        if not transfer:
            raise RuntimeError("Cannot allocate checkpoint transfer")
        try:
            for i in range(0, len(data), 8):
                word = int.from_bytes(data[i:i+8], "little")
                if not lib.chrono_rs_checkpoint_push(transfer, i, word):
                    raise RuntimeError("Cannot upload checkpoint")
            world._id = lib.chrono_rs_checkpoint_restore(transfer)
            if not world._id:
                raise ValueError("Invalid world checkpoint")
            return world
        finally:
            lib.chrono_rs_checkpoint_drop(transfer)

    def close(self):
        if self._id:
            self._lib.chrono_rs_destroy(self._id)
            self._id = 0
            self._callbacks, self._director = (), None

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

    def attach_mesh(self, body, vertices, triangles, sweep_radius=0):
        """Attach a body-local mesh with zero-based triangles before stepping."""
        body = _index(body)
        draft = self._lib.chrono_rs_mesh_begin()
        if not draft:
            raise RuntimeError("Mesh allocation failed")
        try:
            for vertex in vertices:
                if not self._lib.chrono_rs_vertex(draft, *_vector(vertex)):
                    raise ValueError("Invalid mesh vertex or too many vertices")
            for triangle in triangles:
                face = tuple(triangle)
                if len(face) != 3 or any(type(k) is not int or not 0 <= k < 65536 for k in face):
                    raise ValueError("Expected three zero-based vertex indices")
                if not self._lib.chrono_rs_triangle(draft, *face):
                    raise ValueError("Invalid mesh triangle or too many triangles")
            if not self._lib.chrono_rs_mesh_attach(self._id, body, draft, sweep_radius):
                raise ValueError("Mesh attachment failed")
        finally:
            # Attachment consumes the draft. Drop also covers interrupted iterators.
            self._lib.chrono_rs_mesh_drop(draft)

    def set_mesh_hertz(self):
        """Select scalar mesh contacts with the default Hertz material."""
        if not self._lib.chrono_rs_mesh_contact(self._id, 1, 0., 0.):
            raise ValueError("Mesh contact configuration failed")

    def set_mesh_nsc(self, friction=.5, max_recovery_speed=.6):
        """Select scalar hard contact with the Barzilai–Borwein solver."""
        if not self._lib.chrono_rs_mesh_contact(self._id, 0, friction, max_recovery_speed):
            raise ValueError("Mesh contact configuration failed")

    def set_velocity(self, body, linear, angular=(0, 0, 0)):
        """Set linear and angular velocity in world axes (m/s and rad/s)."""
        if not self._lib.chrono_rs_velocity(self._id, _index(body), *_vector(linear), *_vector(angular)):
            raise ValueError("Velocity update failed")

    def apply_force(self, body, force):
        """Accumulate a world force at the mass center for the next step."""
        if not self._lib.chrono_rs_force(self._id, _index(body), *_vector(force)):
            raise ValueError("Force application failed")

    def set_contact_resistance(self, body, rolling=0., spinning=0.):
        """Set per-body NSC resistance lengths in metres. Each pair uses the smaller values."""
        if not hasattr(self._lib, "chrono_rs_contact_resistance"):
            raise RuntimeError("Native library lacks contact resistance")
        if not self._lib.chrono_rs_contact_resistance(self._id, _index(body), rolling, spinning):
            raise ValueError("Invalid body or contact resistance")

    def set_collision_envelope(self, body, envelope):
        """Set the distance in metres at which NSC contacts of a body start. The default is 0.03."""
        if not hasattr(self._lib, "chrono_rs_collision_envelope"):
            raise RuntimeError("Native library lacks the collision envelope")
        if not self._lib.chrono_rs_collision_envelope(self._id, _index(body), envelope):
            raise ValueError("Invalid body or collision envelope")

    def rotation(self, body):
        """Return orientation and world angular velocity at the given timestamp."""
        if not hasattr(self._lib, "chrono_rs_rotation"):
            raise RuntimeError("Native library lacks rotation queries")
        state = self._lib.chrono_rs_rotation(self._id, _index(body))
        if not isfinite(state.time):
            raise IndexError("Unknown body or closed world")
        return state

    def contact_load(self, body):
        """Return the most recent contact wrench at the current mass center."""
        load = self._lib.chrono_rs_contact_load(self._id, _index(body))
        if not isfinite(load.time):
            raise IndexError("Unknown body or closed world")
        return load

    def contact_reports(self):
        """Copy all witnesses from the last successful step in solver order."""
        if not self._has_reports:
            raise RuntimeError("Native library lacks per-contact reports")
        header = self._lib.chrono_rs_contact_count(self._id)
        if header.count < 0 or not isfinite(header.time):
            raise RuntimeError("Cannot read contacts from a closed world")
        reports = []
        for i in range(header.count):
            hit = self._lib.chrono_rs_contact_report(self._id, header.time, i)
            if hit.time != header.time:
                raise RuntimeError("World changed while reading contacts")
            reports.append(hit)
        return reports

    def add_revolute(self, a, b, pivot, rotation):
        joint = self._lib.chrono_rs_revolute(self._id, _index(a), _index(b),
                                              *_vector(pivot), *_vector(rotation, 4))
        if joint < 0:
            raise ValueError("Revolute joint creation failed")
        return joint

    def _stepper(self, name, *args):
        if not self._has_steppers:
            raise RuntimeError("Native library lacks timestepper selection")
        return getattr(self._lib, "chrono_rs_" + name)(self._id, *args)

    def add_rod(self, a, b, point_a, point_b):
        """Keep the current distance between local points of two bodies (ChLinkDistance)."""
        joint = self._stepper("rod", _index(a), _index(b), *_vector(point_a), *_vector(point_b))
        if joint < 0:
            raise ValueError("Rod creation failed")
        return joint

    def set_solver(self, solver):
        """ChSystem::SetSolver by a name of SOLVERS. The sparse solvers need an implicit timestepper."""
        if solver not in SOLVERS or not self._stepper("solver", SOLVERS.index(solver)):
            raise ValueError("Solver not available")

    def set_timestepper(self, name, *, alpha=-.2, gamma=.6, beta=.3, max_iterations=None,
                        relative_tolerance=1e-4, state_tolerance=1e-10, multiplier_tolerance=1e-10):
        """ChSystem::SetTimestepper with a new object of a type of TIMESTEPPERS.

        The settings are those of the implicit types except EULER_IMPLICIT_LINEARIZED: alpha for HHT, gamma and beta
        for NEWMARK. The defaults are the C++ ones, None for the iteration limit of SetTimestepperType.
        """
        if name not in TIMESTEPPERS:
            raise ValueError("Unknown timestepper")
        kind = TIMESTEPPERS.index(name)
        if kind < 6 or name == "EULER_IMPLICIT_LINEARIZED":
            done = self._stepper("timestepper", kind)
        else:
            count = -1 if max_iterations is None else max_iterations
            if type(count) is not int or not -1 <= count <= 1000 or count == max_iterations == -1:
                raise ValueError("Invalid iteration count")
            first, second = {"HHT": (alpha, 0.), "NEWMARK": (gamma, beta)}.get(name, (0., 0.))
            done = self._stepper("implicit_timestepper", kind, first, second, count, relative_tolerance,
                                 state_tolerance, multiplier_tolerance)
        if not done:
            raise ValueError("Timestepper or settings not available")

    @property
    def timestepper(self):
        return TIMESTEPPERS[self._stepper("timestepper_type")]

    def register_custom_collision_callback(self, callback):
        """Call a CustomCollisionCallback before each step. The world keeps the object alive."""
        if not isinstance(callback, CustomCollisionCallback):
            raise TypeError("Expected a CustomCollisionCallback")
        if not self._callbacks:
            # A weak reference: the function of the library must not keep the world alive.
            owner = ref(self)

            def run(_, contacts):
                world = owner()
                try:
                    for item in world._callbacks:
                        for a, b, distance, normal, point_a, point_b in item.on_custom_collision(world):
                            values = (*_vector(normal), *_vector(point_a), *_vector(point_b))
                            if not world._lib.chrono_rs_custom_contact(contacts, _index(a), _index(b), distance, *values):
                                raise ValueError("Too many contacts")
                    return 1
                except BaseException as error:
                    world._error = error
                    return 0

            director = _Callback(run)
            if not self._stepper("collision_callback", director):
                raise RuntimeError("Closed world")
            self._director = director
        self._callbacks = (*self._callbacks, callback)

    def unregister_custom_collision_callback(self, callback):
        rest = tuple(c for c in self._callbacks if c is not callback)
        if len(rest) == len(self._callbacks):
            raise ValueError("Unknown callback")
        self._callbacks = rest
        if not rest:
            self._stepper("collision_callback", _Callback())

    def step(self, dt):
        """Advance one step. An exception of a collision callback fails the step and continues here."""
        self._error = None
        if not self._lib.chrono_rs_step(self._id, dt):
            error, self._error = self._error, None
            if error is not None:
                raise error
            raise ValueError("Invalid time step or simulation failure")

    def motion(self, body):
        state = self._lib.chrono_rs_motion(self._id, _index(body))
        if not isfinite(state.time):
            raise IndexError("Unknown body or closed world")
        return state
