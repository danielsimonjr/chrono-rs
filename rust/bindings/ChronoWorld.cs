// P/Invoke adapter to the chrono_rs rigid-body C ABI. Use a using block
// to release each system deterministically.
using System;
using System.Collections.Generic;
using System.Runtime.InteropServices;

namespace ChronoRs {
    [StructLayout(LayoutKind.Sequential)]
    public struct Motion {
        public double Time, X, Y, Z, Vx, Vy, Vz;
    }

    // Local-to-world unit quaternion and world angular velocity in rad/s.
    [StructLayout(LayoutKind.Sequential)]
    public struct Rotation {
        public double Time, W, X, Y, Z, Wx, Wy, Wz;
    }

    // Net contact force and moment in world axes about the current center of mass.
    [StructLayout(LayoutKind.Sequential)]
    public struct Wrench {
        public double Time, Fx, Fy, Fz, Tx, Ty, Tz;
    }

    // Pre-step geometry in world axes, normal A to B, force and direct couple on B.
    // Torque excludes the moment of the force. Time identifies the completed step.
    [StructLayout(LayoutKind.Sequential)]
    public struct ContactReport {
        public double Time;
        public uint A, B;
        public double Depth, Nx, Ny, Nz, Ax, Ay, Az, Bx, By, Bz, Radius;
        public double Fx, Fy, Fz, Tx, Ty, Tz;
    }

    // The solvers of the SetSolver overloads. The sparse ones need an implicit timestepper.
    public enum Solver { Psor, PJacobi, Bb, Apgd, SparseLu, SparseQr, Gmres, BiCGSTAB, Minres }

    // ChTimestepper::Type.
    public enum Timestepper {
        EulerExplicitI, EulerExplicitII, EulerSemiImplicit, RungeKutta, Heun, Leapfrog, EulerImplicit,
        EulerImplicitLinearized, EulerImplicitProjected, Trapezoidal, TrapezoidalLinearized, Newmark, Hht
    }

    // A contact that a callback adds, in world axes: unit normal from A to B, negative distance for penetration.
    public struct CustomContact {
        public int A, B;
        public double Distance;
        public double[] Normal, PointA, PointB;
    }

    // Subclass this as ChSystem::CustomCollisionCallback. It runs before each step.
    public abstract class CustomCollisionCallback {
        public abstract CustomContact[] OnCustomCollision(World world);
    }

    public sealed class World : IDisposable {
        const string Lib = "chrono_rs";
        const CallingConvention C = CallingConvention.Cdecl;
        uint handle;

        [DllImport(Lib, CallingConvention = C)]
        static extern uint chrono_rs_create(double x, double y, double z, uint iterations, double tolerance);
        [DllImport(Lib, CallingConvention = C)]
        static extern int chrono_rs_destroy(uint world);
        [DllImport(Lib, CallingConvention = C)]
        static extern int chrono_rs_body(uint world, double mass, int fixedBody, double x, double y, double z,
            double w, double qx, double qy, double qz, double ix, double iy, double iz);
        [DllImport(Lib, CallingConvention = C)]
        static extern int chrono_rs_revolute(uint world, uint a, uint b, double x, double y, double z,
            double w, double qx, double qy, double qz);
        [DllImport(Lib, CallingConvention = C)]
        static extern int chrono_rs_step(uint world, double dt);
        [DllImport(Lib, CallingConvention = C)]
        static extern Motion chrono_rs_motion(uint world, uint body);
        [DllImport(Lib, CallingConvention = C)]
        static extern Rotation chrono_rs_rotation(uint world, uint body);
        [DllImport(Lib, CallingConvention = C)]
        static extern int chrono_rs_contact_resistance(uint world, uint body, double rolling, double spinning);
        [DllImport(Lib, CallingConvention = C)]
        static extern int chrono_rs_collision_envelope(uint world, uint body, double envelope);

        [DllImport(Lib, CallingConvention = C)]
        static extern uint chrono_rs_mesh_begin();
        [DllImport(Lib, CallingConvention = C)]
        static extern void chrono_rs_mesh_drop(uint draft);
        [DllImport(Lib, CallingConvention = C)]
        static extern int chrono_rs_vertex(uint draft, double x, double y, double z);
        [DllImport(Lib, CallingConvention = C)]
        static extern int chrono_rs_triangle(uint draft, uint a, uint b, uint c);
        [DllImport(Lib, CallingConvention = C)]
        static extern int chrono_rs_mesh_attach(uint world, uint body, uint draft, double sweep);
        [DllImport(Lib, CallingConvention = C)]
        static extern int chrono_rs_mesh_contact(uint world, int hertz, double friction, double recoverySpeed);
        [DllImport(Lib, CallingConvention = C)]
        static extern int chrono_rs_velocity(uint world, uint body, double x, double y, double z,
            double wx, double wy, double wz);
        [DllImport(Lib, CallingConvention = C)]
        static extern int chrono_rs_force(uint world, uint body, double x, double y, double z);
        [DllImport(Lib, CallingConvention = C)]
        static extern Wrench chrono_rs_contact_load(uint world, uint body);

        [UnmanagedFunctionPointer(CallingConvention.Cdecl)]
        delegate int Callback(uint world, uint contacts);
        [DllImport(Lib, CallingConvention = C)]
        static extern int chrono_rs_rod(uint world, uint a, uint b, double ax, double ay, double az,
            double bx, double by, double bz);
        [DllImport(Lib, CallingConvention = C)]
        static extern int chrono_rs_solver(uint world, uint solver);
        [DllImport(Lib, CallingConvention = C)]
        static extern int chrono_rs_timestepper(uint world, uint type);
        [DllImport(Lib, CallingConvention = C)]
        static extern int chrono_rs_timestepper_type(uint world);
        [DllImport(Lib, CallingConvention = C)]
        static extern int chrono_rs_implicit_timestepper(uint world, uint type, double first, double second, int maxIterations,
            double relative, double state, double multiplier);
        [DllImport(Lib, CallingConvention = C)]
        static extern int chrono_rs_collision_callback(uint world, Callback callback);
        [DllImport(Lib, CallingConvention = C)]
        static extern int chrono_rs_custom_contact(uint contacts, uint a, uint b, double distance, double nx, double ny,
            double nz, double ax, double ay, double az, double bx, double by, double bz);

        // The delegate and the callbacks stay here, so that the collector keeps them while the library holds them.
        Callback director;
        readonly List<CustomCollisionCallback> callbacks = new List<CustomCollisionCallback>();
        Exception callbackError;

        [StructLayout(LayoutKind.Sequential)]
        struct ContactCount {
            public double Time;
            public int Count, Reserved;
        }

        [DllImport(Lib, CallingConvention = C)]
        static extern ContactCount chrono_rs_contact_count(uint world);
        [DllImport(Lib, CallingConvention = C)]
        static extern ContactReport chrono_rs_contact_report(uint world, double expectedTime, uint index);

        [DllImport(Lib, CallingConvention = C)]
        static extern uint chrono_rs_checkpoint_save(uint world);
        [DllImport(Lib, CallingConvention = C)]
        static extern uint chrono_rs_checkpoint_begin(uint size);
        [DllImport(Lib, CallingConvention = C)]
        static extern uint chrono_rs_checkpoint_size(uint transfer);
        [DllImport(Lib, CallingConvention = C)]
        static extern ulong chrono_rs_checkpoint_word(uint transfer, uint offset);
        [DllImport(Lib, CallingConvention = C)]
        static extern int chrono_rs_checkpoint_push(uint transfer, uint offset, ulong word);
        [DllImport(Lib, CallingConvention = C)]
        static extern uint chrono_rs_checkpoint_restore(uint transfer);
        [DllImport(Lib, CallingConvention = C)]
        static extern void chrono_rs_checkpoint_drop(uint transfer);

        /// Portable rigid-system snapshot excluding transient contact reports.
        public byte[] Checkpoint() {
            uint transfer = chrono_rs_checkpoint_save(handle);
            GC.KeepAlive(this);
            if (transfer == 0) throw new InvalidOperationException("Cannot save world checkpoint");
            try {
                var data = new byte[chrono_rs_checkpoint_size(transfer)];
                for (int i = 0; i < data.Length; i += 8) {
                    ulong word = chrono_rs_checkpoint_word(transfer, (uint)i);
                    for (int j = 0; j < 8 && i+j < data.Length; ++j)
                        data[i+j] = (byte)((word >> (8*j)) & 255);
                }
                return data;
            } finally {
                chrono_rs_checkpoint_drop(transfer);
            }
        }

        /// Open an independent world from native or Wasm bytes (up to 64 MiB).
        public static World FromCheckpoint(byte[] data) {
            return new World(data);
        }

        private World(byte[] data) {
            if (data == null || data.Length < 16 || data.Length > 64 * 1024 * 1024)
                throw new ArgumentException("Invalid checkpoint size");
            uint transfer = chrono_rs_checkpoint_begin((uint)data.Length);
            if (transfer == 0) throw new InvalidOperationException("Cannot allocate checkpoint transfer");
            try {
                for (int i = 0; i < data.Length; i += 8) {
                    ulong word = 0;
                    for (int j = 0; j < 8 && i+j < data.Length; ++j)
                        word |= ((ulong)data[i+j]) << (8*j);
                    if (chrono_rs_checkpoint_push(transfer, (uint)i, word) != 1)
                        throw new InvalidOperationException("Cannot upload checkpoint");
                }
                handle = chrono_rs_checkpoint_restore(transfer);
                if (handle == 0) throw new ArgumentException("Invalid world checkpoint");
            } finally {
                chrono_rs_checkpoint_drop(transfer);
            }
        }

        public World(double gx = 0, double gy = 0, double gz = -9.81, uint iterations = 50, double tolerance = 0) {
            handle = chrono_rs_create(gx, gy, gz, iterations, tolerance);
            if (handle == 0) throw new ArgumentException("Invalid system configuration");
        }

        static void Check(double[] a, int count) {
            if (a == null || a.Length != count) throw new ArgumentException("Invalid vector length");
        }

        public int AddBody(double mass = 1, bool fixedBody = false, double[] position = null,
                           double[] rotation = null, double[] inertia = null) {
            var p = position ?? new double[3];
            var q = rotation ?? new double[] {1, 0, 0, 0};
            var j = inertia ?? new double[] {1, 1, 1};
            Check(p, 3);
            Check(q, 4);
            Check(j, 3);
            int id = chrono_rs_body(handle, mass, fixedBody ? 1 : 0, p[0], p[1], p[2],
                q[0], q[1], q[2], q[3], j[0], j[1], j[2]);
            GC.KeepAlive(this);
            if (id < 0) throw new ArgumentException("Body creation failed");
            return id;
        }

        public int AddRevolute(int a, int b, double[] pivot, double[] rotation) {
            Check(pivot, 3);
            Check(rotation, 4);
            if (a < 0 || b < 0) throw new ArgumentOutOfRangeException();
            int id = chrono_rs_revolute(handle, (uint)a, (uint)b, pivot[0], pivot[1], pivot[2],
                rotation[0], rotation[1], rotation[2], rotation[3]);
            GC.KeepAlive(this);
            if (id < 0) throw new ArgumentException("Joint creation failed");
            return id;
        }

        // Attach one indexed local-space mesh before stepping. Triangle indices start at zero.
        public void AttachMesh(int id, double[][] vertices, int[][] triangles, double sweepRadius = 0) {
            if (id < 0) throw new ArgumentOutOfRangeException("id");
            if (vertices == null || triangles == null || vertices.Length < 3 || vertices.Length > 65536 ||
                triangles.Length < 1 || triangles.Length > 65536) throw new ArgumentException("Invalid mesh size");
            uint draft = chrono_rs_mesh_begin();
            if (draft == 0) throw new InvalidOperationException("Mesh creation failed");
            try {
                foreach (var v in vertices) {
                    Check(v, 3);
                    if (chrono_rs_vertex(draft, v[0], v[1], v[2]) == 0)
                        throw new ArgumentException("Invalid vertex");
                }
                foreach (var t in triangles) {
                    if (t == null || t.Length != 3 || t[0] < 0 || t[1] < 0 || t[2] < 0 ||
                        chrono_rs_triangle(draft, (uint)t[0], (uint)t[1], (uint)t[2]) == 0)
                        throw new ArgumentException("Invalid triangle");
                }
                int ok = chrono_rs_mesh_attach(handle, (uint)id, draft, sweepRadius);
                draft = 0; // Native attach consumes the draft on both success and failure.
                if (ok == 0) throw new ArgumentException("Mesh attachment failed");
            } finally {
                if (draft != 0) chrono_rs_mesh_drop(draft);
                GC.KeepAlive(this);
            }
        }

        // Select scalar mesh collision and the default Hertz material before stepping.
        public void SetHertz() {
            int ok = chrono_rs_mesh_contact(handle, 1, 0, 0);
            GC.KeepAlive(this);
            if (ok == 0) throw new InvalidOperationException("Cannot select Hertz contact");
        }

        // Select scalar mesh collision and BB hard contact before stepping.
        public void SetNsc(double friction, double recoverySpeed) {
            int ok = chrono_rs_mesh_contact(handle, 0, friction, recoverySpeed);
            GC.KeepAlive(this);
            if (ok == 0) throw new ArgumentException("Cannot configure NSC contact");
        }

        // Both velocities are in world axes. Omitting angular velocity sets it to zero.
        public void SetVelocity(int id, double[] linear, double[] angular = null) {
            if (id < 0) throw new ArgumentOutOfRangeException("id");
            var w = angular ?? new double[3];
            Check(linear, 3);
            Check(w, 3);
            int ok = chrono_rs_velocity(handle, (uint)id, linear[0], linear[1], linear[2], w[0], w[1], w[2]);
            GC.KeepAlive(this);
            if (ok == 0) throw new ArgumentException("Invalid body or velocity");
        }

        // Accumulate a world force through the center of mass for the next successful step.
        public void ApplyForce(int id, double[] force) {
            if (id < 0) throw new ArgumentOutOfRangeException("id");
            Check(force, 3);
            int ok = chrono_rs_force(handle, (uint)id, force[0], force[1], force[2]);
            GC.KeepAlive(this);
            if (ok == 0) throw new ArgumentException("Invalid body or force");
        }

        public Wrench GetContactLoad(int id) {
            if (id < 0) throw new ArgumentOutOfRangeException("id");
            Wrench load = chrono_rs_contact_load(handle, (uint)id);
            GC.KeepAlive(this);
            if (Double.IsNaN(load.Time)) throw new ArgumentException("Unknown body or closed world");
            return load;
        }

        // Copy all witnesses from the last successful step in solver order.
        public ContactReport[] GetContactReports() {
            ContactCount header = chrono_rs_contact_count(handle);
            if (header.Count < 0 || Double.IsNaN(header.Time) || Double.IsInfinity(header.Time))
                throw new InvalidOperationException("Cannot read contacts from a closed world");
            var reports = new ContactReport[header.Count];
            for (int i = 0; i < reports.Length; i++) {
                reports[i] = chrono_rs_contact_report(handle, header.Time, (uint)i);
                if (reports[i].Time != header.Time)
                    throw new InvalidOperationException("World changed while reading contacts");
            }
            GC.KeepAlive(this);
            return reports;
        }

        public void Step(double dt) {
            callbackError = null;
            int ok = chrono_rs_step(handle, dt);
            GC.KeepAlive(this);
            // The exception of a collision callback is the inner one.
            if (ok == 0) throw new InvalidOperationException("Simulation step failed", callbackError);
        }

        // Keep the current distance between local points of two bodies (ChLinkDistance).
        public int AddRod(int a, int b, double[] pointA, double[] pointB) {
            Check(pointA, 3);
            Check(pointB, 3);
            if (a < 0 || b < 0) throw new ArgumentOutOfRangeException();
            int id = chrono_rs_rod(handle, (uint)a, (uint)b, pointA[0], pointA[1], pointA[2],
                pointB[0], pointB[1], pointB[2]);
            GC.KeepAlive(this);
            if (id < 0) throw new ArgumentException("Rod creation failed");
            return id;
        }

        // ChSystem::SetSolver.
        public void SetSolver(Solver solver) {
            int ok = chrono_rs_solver(handle, (uint)solver);
            GC.KeepAlive(this);
            if (ok == 0) throw new ArgumentException("Solver not available");
        }

        // ChSystem::SetTimestepper with a new object of the type and its C++ defaults.
        public void SetTimestepper(Timestepper type) {
            int ok = chrono_rs_timestepper(handle, (uint)type);
            GC.KeepAlive(this);
            if (ok == 0) throw new ArgumentException("Timestepper not available");
        }

        public Timestepper GetTimestepper() {
            int type = chrono_rs_timestepper_type(handle);
            GC.KeepAlive(this);
            if (type < 0) throw new ObjectDisposedException("World");
            return (Timestepper)type;
        }

        // SetTimestepper for an implicit type with its settings: first is alpha of HHT or gamma of Newmark, second beta
        // of Newmark, zero for the others. A negative iteration count keeps the default of the type.
        public void SetTimestepper(Timestepper type, double first, double second = 0, int maxIterations = -1,
                                   double relativeTolerance = 1e-4, double stateTolerance = 1e-10,
                                   double multiplierTolerance = 1e-10) {
            int ok = chrono_rs_implicit_timestepper(handle, (uint)type, first, second, maxIterations, relativeTolerance,
                stateTolerance, multiplierTolerance);
            GC.KeepAlive(this);
            if (ok == 0) throw new ArgumentException("Timestepper or settings not available");
        }

        // Call the callback before each step. The world keeps the object alive.
        public void RegisterCustomCollisionCallback(CustomCollisionCallback callback) {
            if (callback == null) throw new ArgumentNullException("callback");
            if (director == null) {
                Callback run = Run;
                if (chrono_rs_collision_callback(handle, run) == 0) throw new ObjectDisposedException("World");
                director = run;
            }
            callbacks.Add(callback);
            GC.KeepAlive(this);
        }

        public void UnregisterCustomCollisionCallback(CustomCollisionCallback callback) {
            if (!callbacks.Remove(callback)) throw new ArgumentException("Unknown callback");
        }

        int Run(uint world, uint contacts) {
            try {
                foreach (var callback in callbacks.ToArray())
                    foreach (var c in callback.OnCustomCollision(this)) {
                        Check(c.Normal, 3);
                        Check(c.PointA, 3);
                        Check(c.PointB, 3);
                        if (c.A < 0 || c.B < 0 || chrono_rs_custom_contact(contacts, (uint)c.A, (uint)c.B, c.Distance,
                                c.Normal[0], c.Normal[1], c.Normal[2], c.PointA[0], c.PointA[1], c.PointA[2],
                                c.PointB[0], c.PointB[1], c.PointB[2]) == 0)
                            throw new ArgumentException("Invalid contact");
                    }
                return 1;
            } catch (Exception error) {
                callbackError = error;
                return 0;
            }
        }

        // NSC rolling and spinning lengths in metres. Each pair uses the smaller values.
        public void SetContactResistance(int id, double rolling = 0, double spinning = 0) {
            if (id < 0) throw new ArgumentOutOfRangeException("id");
            int ok = chrono_rs_contact_resistance(handle, (uint)id, rolling, spinning);
            GC.KeepAlive(this);
            if (ok == 0) throw new ArgumentException("Invalid body or contact resistance");
        }

        // Distance in metres at which NSC contacts of a body start. The default is 0.03.
        public void SetCollisionEnvelope(int id, double envelope) {
            if (id < 0) throw new ArgumentOutOfRangeException("id");
            int ok = chrono_rs_collision_envelope(handle, (uint)id, envelope);
            GC.KeepAlive(this);
            if (ok == 0) throw new ArgumentException("Invalid body or collision envelope");
        }

        public Rotation GetRotation(int id) {
            if (id < 0) throw new ArgumentOutOfRangeException("id");
            Rotation state = chrono_rs_rotation(handle, (uint)id);
            GC.KeepAlive(this);
            if (Double.IsNaN(state.Time)) throw new ArgumentException("Unknown body or closed world");
            return state;
        }

        public Motion GetMotion(int id) {
            if (id < 0) throw new ArgumentOutOfRangeException("id");
            Motion state = chrono_rs_motion(handle, (uint)id);
            GC.KeepAlive(this);
            if (Double.IsNaN(state.Time)) throw new ArgumentException("Unknown body or closed world");
            return state;
        }

        void Release() {
            if (handle != 0) chrono_rs_destroy(handle);
            handle = 0;
        }
        ~World() { Release(); }
        public void Dispose() {
            Release();
            GC.SuppressFinalize(this);
        }
    }
}
