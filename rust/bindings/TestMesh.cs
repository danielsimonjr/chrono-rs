// Replay the C++ trajectories from src/tests/rust/mesh-vertex-spin.sh.
using System;
using System.Globalization;
using System.IO;
using System.Linq;
using ChronoRs;

class TestMesh {
    const double Dt = 1.0 / 1024;
    const double Sweep = 1.0 / 32;

    static int Add(World world, bool plate, bool flat) {
        double h = flat ? 0 : 0.5;
        double[][] vertices = plate ?
            new[] {new double[] {0,0,0}, new double[] {-2,-2,h}, new double[] {2,-2,h}, new double[] {0,2,h}} :
            new[] {new double[] {0.0625,0,0}, new double[] {-0.2,0.2,0.25},
                   new double[] {0.2,0.2,0.25}, new double[] {0,0.375,0.375}};
        var faces = plate ? new[] {new[] {0,1,2}, new[] {0,2,3}, new[] {0,3,1}} :
                            new[] {new[] {0,1,2}, new[] {1,3,2}};
        int id = world.AddBody(mass: plate ? 5 : 3,
            position: plate ? new double[3] : new double[] {-1.0/16, 0, 2*Sweep-Dt});
        world.AttachMesh(id, vertices, faces, Sweep);
        // mesh-vertex-spin.sh calls SetEnvelope(0).
        world.SetCollisionEnvelope(id, 0);
        world.SetVelocity(id, plate ? new double[] {-0.25, 0.125, 0} : new double[] {1.25, -0.25, -0.125},
            plate ? new double[] {-0.125, 0.25, -0.5} : new double[] {0.5, 1, 2});
        return id;
    }

    static void Compare(string[] row, int column, double actual, double tolerance = 1e-12) {
        double expected = Double.Parse(row[column], CultureInfo.InvariantCulture);
        if (!(Math.Abs(actual - expected) < tolerance))
            throw new Exception(String.Format("NSC {0} reverse {1} step {2} column {3}: {4:R} vs {5:R}",
                row[0], row[1], row[2], column, actual, expected));
    }

    static void CompareBody(World world, int id, string[] row, int offset) {
        Motion m = world.GetMotion(id);
        Rotation r = world.GetRotation(id);
        Compare(row, 3, r.Time);
        var q = new[] {r.W, r.X, r.Y, r.Z};
        var omega = new[] {r.Wx, r.Wy, r.Wz};
        for (int i = 0; i < 4; i++) Compare(row, offset+3+i, q[i]);
        Wrench w = world.GetContactLoad(id);
        Compare(row, 3, m.Time);
        Compare(row, 3, w.Time);
        var p = new[] {m.X, m.Y, m.Z};
        var v = new[] {m.Vx, m.Vy, m.Vz};
        var load = new[] {w.Fx, w.Fy, w.Fz, w.Tx, w.Ty, w.Tz};
        for (int i = 0; i < 3; i++) {
            Compare(row, offset+i, p[i]);
            Compare(row, offset+7+i, v[i]);
            Compare(row, offset+10+i, omega[i]);
        }
        for (int i = 0; i < 6; i++) Compare(row, offset+13+i, load[i], 1e-10);
    }

    static void CompareReports(ContactReport[] reports, string[] row, int plate, int tip) {
        // C++ records plate-to-tip geometry and forces on the tip in both orders.
        Compare(row, 4, reports.Length);
        for (int i = 0; i < reports.Length; i++) {
            var hit = reports[i];
            Compare(row, 3, hit.Time);
            bool forward = hit.A == plate && hit.B == tip;
            if (!forward && !(hit.A == tip && hit.B == plate))
                throw new Exception("Incorrect contact body IDs");
            double s = forward ? 1 : -1;
            var values = new[] {
                hit.Depth, s*hit.Nx, s*hit.Ny, s*hit.Nz,
                forward ? hit.Ax : hit.Bx, forward ? hit.Ay : hit.By, forward ? hit.Az : hit.Bz,
                forward ? hit.Bx : hit.Ax, forward ? hit.By : hit.Ay, forward ? hit.Bz : hit.Az,
                hit.Radius, s*hit.Fx, s*hit.Fy, s*hit.Fz, s*hit.Tx, s*hit.Ty, s*hit.Tz
            };
            for (int k = 0; k < values.Length; k++)
                Compare(row, 43 + 17*i + k, values[k], k < 11 ? 1e-12 : 1e-10);
        }
    }

    static void Replay(string path, bool flat, bool resistance = false) {
        var rows = File.ReadAllLines(path);
        if (rows.Length != (resistance ? 64 : 128)) throw new Exception("Invalid trajectory count");
        int index = 0;
        for (int nsc = resistance ? 1 : 0; nsc <= 1; nsc++) for (int reverse = 0; reverse <= 1; reverse++) {
            var world = new World(0, 0, 0, 300, 1e-11);
            try {
                if (nsc == 1) world.SetNsc(1.0/16, 0.01);
                else world.SetHertz();
                int first = Add(world, reverse == 0, flat);
                int second = Add(world, reverse != 0, flat);
                int plate = reverse == 0 ? first : second;
                int tip = reverse == 0 ? second : first;
                if (resistance) {
                    world.SetContactResistance(plate, 1.0/32, 1.0/64);
                    world.SetContactResistance(tip, 1.0/32, 1.0/64);
                }
                if (world.GetContactReports().Length != 0) throw new Exception("Unexpected initial contacts");
                for (int step = 1; step <= 32; step++) {
                    double push = step <= 12 ? 64 : -512;
                    world.ApplyForce(plate, new double[] {0, 0, push});
                    world.ApplyForce(tip, new double[] {0, 0, -push});
                    if (step == 4) {
                        string directory = Environment.GetEnvironmentVariable("CHRONO_RIGID_RESUME");
                        string name = Path.GetFileName(path) + "-" + nsc + "-" + reverse + ".wasm";
                        byte[] data = String.IsNullOrEmpty(directory)
                            ? world.Checkpoint() : File.ReadAllBytes(Path.Combine(directory, name));
                        Reject(() => World.FromCheckpoint(data.Take(data.Length-1).ToArray()));
                        Reject(() => World.FromCheckpoint(null));
                        var previous = world;
                        world = World.FromCheckpoint(data);
                        previous.Dispose();
                        if (!data.SequenceEqual(world.Checkpoint()) || world.GetContactReports().Length != 0)
                            throw new Exception("Invalid restored mesh state");
                    }
                    world.Step(Dt);
                    var row = rows[index++].Split(',');
                    if (row.Length != 43 + 17 * Int32.Parse(row[4], CultureInfo.InvariantCulture))
                        throw new Exception("Invalid mesh reference");
                    Compare(row, 0, nsc);
                    Compare(row, 1, reverse);
                    Compare(row, 2, step);
                    CompareBody(world, tip, row, 5);
                    CompareBody(world, plate, row, 24);
                    var reports = world.GetContactReports();
                    CompareReports(reports, row, plate, tip);
                    if (step == 1) {
                        if (reports.Length != 3) throw new Exception("Missing vertex contacts");
                        RejectOperation(() => world.Step(-Dt));
                        reports[0].Depth = Double.NaN;
                        CompareReports(world.GetContactReports(), row, plate, tip);
                    }
                }
            } finally {
                world.Dispose();
            }
        }
    }

    static void Reject(Action action) {
        try { action(); }
        catch (ArgumentException) { return; }
        throw new Exception("Expected invalid mesh operation to fail");
    }

    static void RejectOperation(Action action) {
        try { action(); }
        catch (InvalidOperationException) { return; }
        throw new Exception("Expected invalid world operation to fail");
    }

    static void InvalidInputs() {
        var vertices = new[] {new double[] {0,0,0}, new double[] {1,0,0}, new double[] {0,1,0}};
        var faces = new[] {new[] {0,1,2}};
        var world = new World(0, 0, 0);
        using (world) {
            int id = world.AddBody();
            Reject(() => world.AttachMesh(id, vertices, new[] {new[] {0,1,3}}));
            Reject(() => world.AttachMesh(id, vertices, faces, -1));
            Reject(() => world.AttachMesh(id, new[] {vertices[0], vertices[1], null}, faces));
            world.AttachMesh(id, vertices, faces, Sweep);
            Reject(() => world.AttachMesh(id, vertices, faces));
            Reject(() => world.SetNsc(-1, 0.1));
            world.SetHertz();
            world.SetVelocity(id, new double[] {1, 0, 0});
            Reject(() => world.SetVelocity(id, new double[3], new double[] {0, Double.NaN, 0}));
            Reject(() => world.ApplyForce(id, new double[] {0, 0, Double.PositiveInfinity}));
            Reject(() => world.GetContactLoad(id + 1));
            Reject(() => world.GetRotation(id + 1));
            Reject(() => world.SetContactResistance(id, -1, 0));
            Reject(() => world.SetContactResistance(id, 0, Double.NaN));
            Reject(() => world.SetCollisionEnvelope(id, -1));
            Reject(() => world.SetCollisionEnvelope(id, Double.NaN));
            Reject(() => world.SetCollisionEnvelope(id + 1, 0));
            world.Step(Dt);
            Motion m = world.GetMotion(id);
            if (m.X != Dt || m.Vx != 1 || m.Vz != 0) throw new Exception("Unexpected body state");
            Reject(() => world.SetNsc(0.1, 0.1));
        }
        Reject(() => world.GetContactLoad(0));
        RejectOperation(() => world.GetContactReports());
        RejectOperation(() => world.Checkpoint());
    }

    static void Main(string[] args) {
        InvalidInputs();
        Replay(Path.Combine(args[0], "mesh-vertex-spin.csv"), false);
        Replay(Path.Combine(args[0], "mesh-vertex-flat.csv"), true);
        Replay(Path.Combine(args[0], "mesh-vertex-resistance.csv"), false, true);
        Replay(Path.Combine(args[0], "mesh-vertex-flat-resistance.csv"), true, true);
    }
}
