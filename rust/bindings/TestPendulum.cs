using System;
using System.Globalization;
using System.IO;
using ChronoRs;

class TestPendulum {
    static void Main(string[] args) {
        var rows = File.ReadAllLines(args[0]);
        if (rows.Length != 1002) throw new Exception("Expected two trajectories");
        for (int scene = 0; scene < 2; ++scene) {
            using (var world = new World(0, 0, -9.80665, 300, 5e-8)) {
                double[] p = scene == 0 ? new double[3] : new double[] {1, 2, 3};
                double h = -Math.PI / (scene == 0 ? 4 : 8);
                double[] q = {Math.Cos(h), Math.Sin(h), 0, 0};
                int ground = world.AddBody(fixedBody: true);
                int bob = world.AddBody(position: new double[] {p[0] + 2, p[1], p[2]},
                    rotation: q, inertia: new double[] {.04, .1, .1});
                world.AddRevolute(bob, ground, p, q);
                for (int i = 0; i <= 500; ++i) {
                    if (i != 0) for (int j = 0; j < 20; ++j) world.Step(0.0005);
                    Motion m = world.GetMotion(bob);
                    double[] actual = {scene, m.Time, m.X, m.Y, m.Z, m.Vx, m.Vy, m.Vz};
                    var expected = rows[scene * 501 + i].Split(',');
                    if (expected.Length != actual.Length) throw new Exception("Invalid data");
                    for (int j = 0; j < actual.Length; ++j) {
                        double delta = actual[j] - Double.Parse(expected[j], CultureInfo.InvariantCulture);
                        if (!(Math.Abs(delta) < 1e-9)) throw new Exception("Mismatch at sample " + i);
                    }
                }
            }
        }
    }
}
