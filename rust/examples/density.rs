//! Reproduce density.mjs on a periodic lattice. Compare scheduled Shepard
//! filtering with explicit kernel summation and an uncorrected control.
use chrono_rs::{
    fluid::{DensityMethod, Fluid},
    math::Vec3,
};
use std::{env, fs};

const SIDE: usize = 6;
const SPACING: f64 = 1. / 16.;
const MASS: f64 = 1000. * SPACING * SPACING * SPACING;
const INTERVAL: u32 = 5;

fn block() -> Fluid {
    let mut fluid = Fluid::new(0.06, MASS, 1000., 10., 0., Vec3::ZERO).unwrap();
    let length = SIDE as f64 * SPACING;
    assert!(fluid.set_periodic_domain(Vec3::ZERO, Vec3::new(length, length, length), [true; 3]));
    for z in 0..SIDE {
        for y in 0..SIDE {
            for x in 0..SIDE {
                let p = Vec3::new(x as f64 + 0.5, y as f64 + 0.5, z as f64 + 0.5);
                let rho = if x.is_multiple_of(2) { 1005. } else { 995. };
                fluid.add_particle(SPACING * p, Vec3::Y, rho).unwrap();
            }
        }
    }
    fluid
}

fn layer_gap(fluid: &Fluid) -> f64 {
    let mut momentum = Vec3::ZERO;
    for p in fluid.particles() {
        momentum += MASS * p.velocity;
        assert!((p.pressure - 100. * (p.density - 1000.)).abs() < 1e-9);
    }
    assert!((momentum - MASS * fluid.particles().len() as f64 * Vec3::Y).norm() < 1e-9);
    (fluid.particle(0).unwrap().density - fluid.particle(1).unwrap().density).abs()
}

fn main() {
    let path = env::args_os().nth(1).expect("expected density.csv");
    let csv = fs::read_to_string(path).unwrap();
    let mut rows = csv.lines().skip(1);
    let mut control = block();
    let mut summed = control.clone();
    let mut filtered = control.clone();
    assert!(filtered.set_density_reinitialization(Some((DensityMethod::Shepard, INTERVAL))));
    let mut worst = 0_f64;
    for step in 0_u32..=40 {
        let due = step > 0 && step.is_multiple_of(INTERVAL);
        if step > 0 {
            for fluid in [&mut control, &mut filtered, &mut summed] {
                fluid.step(1. / 1024.).unwrap();
            }
        }
        if due {
            let count = summed
                .reinitialize_density(DensityMethod::Summation)
                .unwrap();
            assert_eq!(count, SIDE.pow(3));
        }
        let diagnostics = filtered.diagnostics(SPACING, 2.4).unwrap();
        let d = &diagnostics[0];
        assert_eq!(d.fluid_neighbors, 26);
        assert!(!d.free_surface && d.boundary_neighbors == 0);
        let probe = filtered.particle(0).unwrap();
        let native = [
            control.time(),
            f64::from(due),
            layer_gap(&control),
            layer_gap(&filtered),
            layer_gap(&summed),
            probe.density,
            summed.particle(0).unwrap().density,
            probe.pressure,
            d.shepard_density,
            d.summed_density,
            d.position_divergence,
        ];
        let mut fields = rows.next().expect("missing density sample").split(',');
        for (j, value) in native.into_iter().enumerate() {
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
    println!("41 density samples, maximum absolute difference {worst:e}");
}
