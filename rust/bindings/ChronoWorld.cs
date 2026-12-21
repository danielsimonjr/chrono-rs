// P/Invoke adapter to the chrono_rs rigid-body C ABI. Use a using block
// to release each system deterministically.
using System;
using System.Runtime.InteropServices;

namespace ChronoRs {
    [StructLayout(LayoutKind.Sequential)]
    public struct Motion {
        public double Time, X, Y, Z, Vx, Vy, Vz;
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

        public void Step(double dt) {
            int ok = chrono_rs_step(handle, dt);
            GC.KeepAlive(this);
            if (ok == 0) throw new InvalidOperationException("Simulation step failed");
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
