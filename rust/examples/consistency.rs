//! Replay consistency.mjs. Keep the laminar material, h/spacing = 1 and
//! midpoint stepping of Chrono's Poiseuille test. A fully periodic shear
//! wave isolates viscous decay from forcing and wall discretization.
use chrono_rs::{fluid::Fluid, math::Vec3};
use std::{env, f64::consts::TAU, fs};

const SIDE: usize = 6;
const SPACING: f64 = 1. / 128.;
const LENGTH: f64 = SIDE as f64 * SPACING;
const K: f64 = TAU / LENGTH;
const RHO: f64 = 1000.;
const MASS: f64 = RHO * SPACING * SPACING * SPACING;
const VISCOSITY: f64 = 1.;
const NU: f64 = VISCOSITY / RHO;
const SPEED: f64 = 0.001;

fn wave() -> Fluid {
    let mut fluid = Fluid::new(SPACING, MASS, RHO, 1., VISCOSITY, Vec3::ZERO).unwrap();
    assert!(fluid.set_periodic_domain(Vec3::ZERO, Vec3::new(LENGTH, LENGTH, LENGTH), [true; 3]));
    for z in 0..SIDE {
        for y in 0..SIDE {
            for x in 0..SIDE {
                let p = SPACING * Vec3::new(x as f64 + 0.5, y as f64 + 0.5, z as f64 + 0.5);
                let u = SPEED * (K * p.y).sin();
                fluid.add_particle(p, u * Vec3::X, RHO).unwrap();
            }
        }
    }
    fluid
}

// Project onto the sine mode. Report its amplitude relative to t = 0.
fn sample(fluid: &Fluid, reference: f64) -> [f64; 2] {
    let mut momentum = Vec3::ZERO;
    let mut mode = 0.;
    let mut transverse = 0_f64;
    for p in fluid.particles() {
        momentum += MASS * p.velocity;
        mode += p.velocity.x * (K * p.position.y).sin();
        transverse = transverse.max(p.velocity.y.hypot(p.velocity.z));
    }
    let scale = fluid.particles().len() as f64 * SPEED;
    let amplitude = 2. * mode / scale;
    assert!(momentum.norm() < 1e-6 * MASS * scale);
    assert!(transverse < 0.01 * SPEED);
    assert!((amplitude - reference).abs() < 0.05);
    [amplitude, transverse]
}

fn main() {
    let path = env::args_os().nth(1).expect("expected consistency.csv");
    let csv = fs::read_to_string(path).unwrap();
    let mut rows = csv.lines().skip(1);
    let mut control = wave();
    let mut corrected = control.clone();
    assert!(corrected.set_consistency(Some(SPACING)));

    // With only the two adjacent Y layers in support, the corrected
    // Laplacian initially reduces to a centered second difference.
    let crest = corrected.diagnostics(SPACING, 2.4).unwrap()[SIDE];
    let discrete_k = 2. * (0.5 * K * SPACING).sin() / SPACING;
    let expected = -NU * discrete_k.powi(2) * SPEED;
    assert!(!crest.free_surface && crest.fluid_neighbors == 26);
    assert!((crest.acceleration - expected * Vec3::X).norm() < 1e-8);
    assert!(crest.density_rate.abs() < 1e-9);

    let mut worst = 0_f64;
    for step in 0..=40 {
        if step > 0 {
            control.step(1. / 1024.).unwrap();
            corrected.step(1. / 1024.).unwrap();
        }
        let time = control.time();
        let reference = (-NU * K * K * time).exp();
        let [a, ayz] = sample(&control, reference);
        let [b, byz] = sample(&corrected, reference);
        if step == 40 {
            assert!((a - b).abs() > 0.001);
        }
        let mut fields = rows.next().expect("missing shear sample").split(',');
        for (j, value) in [time, reference, a, b, ayz, byz].into_iter().enumerate() {
            let measured: f64 = fields.next().unwrap().parse().unwrap();
            let error = (value - measured).abs();
            assert!(
                error < 1e-8,
                "step {step}, column {j}, {value} vs {measured}"
            );
            worst = worst.max(error);
        }
        assert!(fields.next().is_none());
    }
    assert!(rows.next().is_none());
    println!("41 shear wave samples, maximum absolute difference {worst:e}");
}
