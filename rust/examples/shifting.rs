//! Reproduce shifting.mjs with symplectic SPH. Compare the spacing of
//! moving particles under PPST, diffusion shifting and free advection.
use chrono_rs::{
    fluid::{Fluid, Integrator, Shifting},
    math::Vec3,
};
use std::{env, fs};

const SIDE: usize = 6;
const SPACING: f64 = 1. / 16.;
const LENGTH: f64 = SIDE as f64 * SPACING;
const MASS: f64 = 1000. * SPACING * SPACING * SPACING;
const GRAVITY: f64 = 9.81;
const SOUND_SPEED: f64 = 12.;
const DT: f64 = 0.3 * SPACING / SOUND_SPEED;

fn block(shifting: Option<Shifting>) -> Fluid {
    let mut fluid = Fluid::new(SPACING, MASS, 1000., SOUND_SPEED, 0., -GRAVITY * Vec3::Z).unwrap();
    assert!(fluid.set_periodic_domain(Vec3::ZERO, Vec3::new(LENGTH, LENGTH, LENGTH), [true; 3]));
    assert!(fluid.set_shifting(shifting));
    for z in 0..SIDE {
        for y in 0..SIDE {
            for x in 0..SIDE {
                let offset = if x.is_multiple_of(2) { 0.075 } else { -0.075 };
                let p = Vec3::new(x as f64 + 0.5 + offset, y as f64 + 0.5, z as f64 + 0.5);
                fluid.add_particle(SPACING * p, Vec3::Y, 1000.).unwrap();
            }
        }
    }
    fluid
}

fn gap_rms_percent(fluid: &Fluid) -> f64 {
    let mut momentum = Vec3::ZERO;
    let mut squared = 0.;
    for row in fluid.particles().as_chunks::<SIDE>().0 {
        for (i, particle) in row.iter().enumerate() {
            let next = row[(i + 1) % SIDE].position.x;
            let gap = (next - particle.position.x + LENGTH) % LENGTH;
            squared += (gap / SPACING - 1.).powi(2);
            momentum += MASS * particle.velocity;
        }
    }
    // Only gravity changes physical momentum. Shifting alters transport.
    let count = fluid.particles().len() as f64;
    let velocity = Vec3::Y - (GRAVITY * fluid.time()) * Vec3::Z;
    assert!((momentum - count * MASS * velocity).norm() < 1e-9);
    100. * (squared / count).sqrt()
}

fn main() {
    let path = env::args_os().nth(1).expect("expected shifting.csv");
    let csv = fs::read_to_string(path).unwrap();
    let mut rows = csv.lines().skip(1);
    let mut control = block(None);
    let mut ppst = block(Some(Shifting::Ppst {
        spacing: SPACING,
        push: 3.,
        pull: 1.,
    }));
    let mut diffusion = block(Some(Shifting::Diffusion {
        spacing: SPACING,
        coefficient: 1.,
        lower: 2.,
        upper: 2.9,
    }));
    let mut worst = 0_f64;
    for i in 0..=40 {
        if i > 0 {
            control.step_with(DT, Integrator::Symplectic).unwrap();
            for fluid in [&mut ppst, &mut diffusion] {
                let used = fluid
                    .step_adaptive_with(2. * DT, Integrator::Symplectic)
                    .unwrap();
                assert!((used - DT).abs() < 1e-14);
            }
        }
        let initial_x = control.particle(0).unwrap().position.x;
        let probe = diffusion.particle(0).unwrap().position;
        let native = [
            control.time(),
            gap_rms_percent(&control),
            gap_rms_percent(&ppst),
            gap_rms_percent(&diffusion),
            ppst.particle(0).unwrap().position.x - initial_x,
            probe.x - initial_x,
            probe.z,
        ];
        let mut fields = rows.next().expect("missing shifting sample").split(',');
        for (j, value) in native.into_iter().enumerate() {
            let measured: f64 = fields.next().unwrap().parse().unwrap();
            let error = (value - measured).abs();
            assert!(
                error < 1e-8,
                "sample {i}, column {j}, {value} vs {measured}"
            );
            worst = worst.max(error);
        }
        assert!(fields.next().is_none());
    }
    assert!(rows.next().is_none());
    println!("41 SPH shifting samples, maximum absolute difference {worst:e}");
}
