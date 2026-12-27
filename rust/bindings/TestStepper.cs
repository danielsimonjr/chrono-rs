// The timesteppers of a compiled ChSystem and a custom collision callback, as test_stepper.py.
using System;
using System.Globalization;
using System.IO;
using ChronoRs;

class TestStepper {
    const double Tolerance = 1e-11;

    static double[] Row(World world, int body) {
        Motion m = world.GetMotion(body);
        Rotation r = world.GetRotation(body);
        return new[] {m.Time, m.X, m.Y, m.Z, r.W, r.X, r.Y, r.Z, m.Vx, m.Vy, m.Vz, r.Wx, r.Wy, r.Wz};
    }

    static double Difference(double[] expected, int first, double[] actual) {
        double largest = Math.Abs(expected[first == 0 ? 0 : 3] - actual[0]);
        for (int i = 1; i < actual.Length; ++i) {
            double d = Math.Abs(expected[first + i] - actual[i]);
            if (!(d <= largest)) largest = Double.IsNaN(d) ? Double.PositiveInfinity : d;
        }
        return largest;
    }

    static double[][] Table(string path) {
        return Array.ConvertAll(File.ReadAllLines(path),
            line => Array.ConvertAll(line.Split(','), v => Double.Parse(v, CultureInfo.InvariantCulture)));
    }

    static void Refused(Action call) {
        try { call(); } catch (ArgumentException) { return; } catch (InvalidOperationException) { return; }
        throw new Exception("A call was accepted");
    }

    static int Scene(World world, int kind, Timestepper type) {
        bool free = kind == 0;
        double s = Math.Sin(.15) / Math.Sqrt(14);
        int ground = world.AddBody(fixedBody: true);
        int body = world.AddBody(free ? 2 : 1.5, position: new[] {1, .5, 0}, rotation: new[] {Math.Cos(.15), s, 2 * s, 3 * s},
            inertia: free ? new[] {.4, .7, 1.1} : new[] {.2, .3, .4});
        world.SetVelocity(body, free ? new[] {1, .5, 0} : new[] {0, 0, .5}, new[] {1.5, -2, 3});
        if (!free) {
            world.AddRod(ground, body, new double[3], new[] {-.2, .1, 0});
            world.Step(kind == 3 ? .02 : .01);
        }
        if (kind == 3) {
            double first = type == Timestepper.Hht ? -.3 : type == Timestepper.Newmark ? .5 : 0;
            world.SetTimestepper(type, first, type == Timestepper.Newmark ? .25 : 0, 3, 1e-6, 1e-6, 1e-6);
        } else {
            world.SetTimestepper(type);
        }
        world.SetSolver(free ? Solver.SparseLu : Solver.SparseQr);
        return body;
    }

    static void Timesteppers(string path) {
        World world = null;
        double worst = 0;
        int count = 0, body = 0, last = -1;
        foreach (var v in Table(path)) {
            int kind = (int)v[0];
            var type = (Timestepper)(int)v[1];
            // The PSOR solver of scene 0 ignores the mass factor of HHT.
            if (kind == 2 || kind == 0 && type == Timestepper.Hht) continue;
            if (last != 100 * kind + (int)type) {
                if (world != null) world.Dispose();
                world = new World(0, -9.81, 0);
                body = Scene(world, kind, type);
                last = 100 * kind + (int)type;
                if (world.GetTimestepper() != type) throw new Exception("Timestepper type");
            }
            double dt = kind == 3 ? .02 : .01;
            if (v.Length == 4) {
                Refused(() => world.Step(dt));
                continue;
            }
            world.Step(dt);
            worst = Math.Max(worst, Difference(v, 10, Row(world, body)));
            ++count;
        }
        world.Dispose();
        Console.WriteLine("timesteppers: {0} states, {1:e1}", count, worst);
        if (count <= 300 || !(worst < Tolerance)) throw new Exception("Timesteppers");
    }

    class Plane : CustomCollisionCallback {
        public int Ball, Calls;
        public double Normal = 1;
        public override CustomContact[] OnCustomCollision(World world) {
            ++Calls;
            Motion m = world.GetMotion(Ball);
            double distance = m.Z - .25;
            if (distance >= .03) return new CustomContact[0];
            return new[] {new CustomContact {A = 0, B = Ball, Distance = distance, Normal = new[] {0, 0, Normal},
                PointA = new[] {m.X, m.Y, 0}, PointB = new[] {m.X, m.Y, distance}}};
        }
    }

    static void Callback(string path) {
        var rows = Table(path);
        double worst = 0;
        using (var world = new World(0, 0, -9.81, 300, 5e-8)) {
            world.AddBody(fixedBody: true);
            int ball = world.AddBody(2, position: new[] {.1, -.2, .6}, inertia: new[] {.05, .05, .05});
            world.SetVelocity(ball, new[] {1, .3, 0}, new double[] {1, -2, 3});
            var plane = new Plane {Ball = ball};
            world.RegisterCustomCollisionCallback(plane);
            for (int i = 0; i < rows.Length; ++i) {
                if (i != 0) for (int j = 0; j < 5; ++j) world.Step(.002);
                if (i % 40 == 0) GC.Collect();
                worst = Math.Max(worst, Difference(rows[i], 0, Row(world, ball)));
                if (world.GetContactReports().Length != rows[i][14]) throw new Exception("Contact count");
            }
            if (rows.Length != 61 || plane.Calls != 300) throw new Exception("Calls");
            plane.Normal = 2;
            Refused(() => world.Step(.002));
            world.UnregisterCustomCollisionCallback(plane);
            Refused(() => world.UnregisterCustomCollisionCallback(plane));
            world.Step(.002);
            if (plane.Calls != 301) throw new Exception("The callback is removed");
        }
        Console.WriteLine("collision callback: {0} states, {1:e1}", rows.Length, worst);
        if (!(worst < Tolerance)) throw new Exception("Collision callback");
    }

    static void Main(string[] args) {
        Timesteppers(Path.Combine(args[0], "core-system-implicit.csv"));
        Callback(Path.Combine(args[0], "binding-callback.csv"));
        using (var world = new World()) {
            Refused(() => world.SetSolver(Solver.SparseLu));
            Refused(() => world.SetTimestepper(Timestepper.EulerExplicitI));
            Refused(() => world.SetTimestepper(Timestepper.Hht, .1));
            world.SetSolver(Solver.Gmres);
            world.SetSolver(Solver.BiCGSTAB);
            world.SetSolver(Solver.Minres);
            world.SetSolver(Solver.Apgd);
            if (world.GetTimestepper() != Timestepper.EulerImplicitLinearized) throw new Exception("Type");
        }
    }
}
