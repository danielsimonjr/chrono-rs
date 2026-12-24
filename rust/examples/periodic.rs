//! Compare periodic.mjs with native adaptive midpoint SPH. Use a moving
//! particle line to follow a pressure pulse across the periodic X boundary.
use chrono_rs::{
    fluid::Fluid,
    math::Vec3,
    sph::{Eos, Kernel},
};
use std::{env, fs};

const COUNT: usize = 20;
const SPACING: f64 = 0.06;
const LENGTH: f64 = COUNT as f64 * SPACING;
const MASS: f64 = 0.25;

fn train(alpha: f64) -> Fluid {
    let mut fluid = Fluid::new(0.05, MASS, 1000., 20., 0., Vec3::ZERO).unwrap();
    fluid.configure(Kernel::CubicSpline, Eos::Tait, 0.).unwrap();
    assert!(fluid.set_artificial_viscosity(Some(alpha)));
    assert!(fluid.set_periodic_domain(
        Vec3::new(0., -0.5, -0.5),
        Vec3::new(LENGTH, 0.5, 0.5),
        [true, false, false],
    ));
    for i in 0..COUNT {
        // Match the density and velocity increments of a weak acoustic pulse.
        let dv = match COUNT - i {
            2 => 0.2,
            1 | 3 => 0.1,
            _ => 0.,
        };
        let x = (i as f64 + 0.5) * SPACING;
        fluid
            .add_particle(x * Vec3::X, (1. + dv) * Vec3::X, 1000. * (1. + dv / 20.))
            .unwrap();
    }
    fluid
}

fn advance(fluid: &mut Fluid, target: f64) -> f64 {
    let mut last = 0.;
    while target - fluid.time() > 1e-15 {
        let remaining = target - fluid.time();
        let limit = fluid.time_step_limits().unwrap().recommended;
        last = fluid.step_adaptive(remaining, true).unwrap();
        assert_eq!(last, limit.min(remaining));
    }
    last
}

fn density_range(fluid: &Fluid) -> f64 {
    let mut momentum = Vec3::ZERO;
    let mut low = f64::INFINITY;
    let mut high = 0_f64;
    for p in fluid.particles() {
        assert!((0.0..LENGTH).contains(&p.position.x));
        momentum += MASS * p.velocity;
        low = low.min(p.density);
        high = high.max(p.density);
    }
    assert!((momentum - MASS * (COUNT as f64 + 0.4) * Vec3::X).norm() < 1e-10);
    high - low
}

fn main() {
    let path = env::args_os().nth(1).expect("expected periodic.csv");
    let csv = fs::read_to_string(path).unwrap();
    let mut rows = csv.lines().skip(1);
    let mut fluid = train(0.1);
    let mut control = train(0.);
    let mut worst = 0_f64;
    for i in 0..=40 {
        let target = i as f64 * 0.002;
        let dt = advance(&mut fluid, target);
        advance(&mut control, target);
        let limits = fluid.time_step_limits().unwrap();
        let probe = fluid.particle(COUNT - 1).unwrap();
        let dx = probe.position.x - (COUNT as f64 - 0.5) * SPACING;
        let travel = dx - LENGTH * (dx / LENGTH).round();
        let native = [
            fluid.time(),
            dt,
            limits.courant,
            limits.acceleration,
            limits.recommended,
            travel,
            probe.velocity.x,
            probe.density,
            fluid.particle(0).unwrap().density,
            density_range(&fluid),
            density_range(&control),
        ];
        let mut fields = rows.next().expect("missing periodic sample").split(',');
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
    println!("41 periodic SPH samples, maximum absolute difference {worst:e}");
}
