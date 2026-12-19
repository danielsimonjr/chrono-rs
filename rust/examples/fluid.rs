//! Compare fluid.mjs with native midpoint RK2, with and without delta-SPH
//! density diffusion and XSPH particle transport. Both clusters are isolated.
use chrono_rs::{
    fluid::Fluid,
    math::Vec3,
    sph::{Eos, Kernel},
};
use std::{env, fs};

const H: f64 = 0.05;
const MASS: f64 = 0.125;
const DT: f64 = 0.00005;

fn cluster(delta_sph: f64, xsph: f64) -> Fluid {
    let mut fluid = Fluid::new(H, MASS, 1000., 20., 1., Vec3::ZERO).unwrap();
    fluid.configure(Kernel::CubicSpline, Eos::Tait, 0.).unwrap();
    assert!(fluid.set_stabilization(delta_sph, xsph));
    for z in -1..=2 {
        for y in -1..=2 {
            for x in -1..=2 {
                let sign = if (x + y + z) % 2 == 0 { 1. } else { -1. };
                let position = Vec3::new(x as f64, y as f64, z as f64) * H;
                let velocity = Vec3::X * (sign * 0.08);
                fluid
                    .add_particle(position, velocity, 1000. + sign * 5.)
                    .unwrap();
            }
        }
    }
    fluid
}

fn sample(fluid: &Fluid) -> [f64; 4] {
    let mut momentum = Vec3::ZERO;
    let mut low = f64::INFINITY;
    let mut high = 0_f64;
    for p in fluid.particles() {
        assert!(p.position.is_finite() && p.velocity.is_finite() && p.density.is_finite());
        momentum += p.velocity * MASS;
        low = low.min(p.density);
        high = high.max(p.density);
    }
    assert!(momentum.norm() < 1e-12);
    // The interior particle at the origin has index 1 + 4 + 16.
    let probe = fluid.particle(21).unwrap();
    [
        high - low,
        probe.density,
        probe.position.x,
        probe.velocity.x,
    ]
}

fn main() {
    let path = env::args_os().nth(1).expect("expected fluid.csv");
    let csv = fs::read_to_string(path).unwrap();
    let mut rows = csv.lines().skip(1);
    let mut baseline = cluster(0., 0.);
    let mut stabilized = cluster(0.1, 0.5);
    let mut worst = 0_f64;
    for i in 0..=200 {
        if i > 0 {
            baseline.step(DT).unwrap();
            stabilized.step(DT).unwrap();
        }
        if i % 5 != 0 {
            continue;
        }
        let native = [baseline.time()]
            .into_iter()
            .chain(sample(&baseline))
            .chain(sample(&stabilized));
        let mut fields = rows.next().expect("missing fluid sample").split(',');
        for (j, value) in native.enumerate() {
            let measured: f64 = fields.next().unwrap().parse().unwrap();
            let error = (value - measured).abs();
            assert!(error < 1e-8, "step {i}, column {j}, {value} vs {measured}");
            worst = worst.max(error);
        }
        assert!(fields.next().is_none());
    }
    assert!(rows.next().is_none());
    println!("41 paired fluid samples, maximum absolute difference {worst:e}");
}
