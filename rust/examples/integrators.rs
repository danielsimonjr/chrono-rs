//! Compare four DEM integrators against integrators.mjs and continue the
//! WebAssembly Chung checkpoint from a loaded, sliding contact at 10 ms.
use chrono_rs::{
    dem::{Dem, Friction, Integrator},
    math::Vec3,
};
use std::{env, fs};

const DT: f64 = 0.00005;
const RADIUS: f64 = 0.05;

fn scene(mode: Integrator) -> Dem {
    let bounds = Vec3::new(0.5, 0.5, 0.5);
    let mut sim = Dem::new(RADIUS, 0.1, 50000., 600., -9.81 * Vec3::Z, -bounds, bounds).unwrap();
    sim.set_integrator(mode);
    assert!(sim.set_multi_step_friction(Friction {
        coefficient: 0.3,
        stiffness: 15000.,
        damping: 300.,
    }));
    let support = sim.add_particle(Vec3::ZERO, Vec3::ZERO).unwrap();
    assert!(sim.set_fixed(support, true));
    assert!(sim.set_angular_velocity(support, 6. * Vec3::Y));
    sim.add_particle(0.105 * Vec3::Z, -Vec3::Z).unwrap();
    sim
}

fn sample(sim: &Dem) -> [f64; 6] {
    assert_eq!(sim.is_fixed(0), Some(true));
    assert_eq!(sim.is_fixed(1), Some(false));
    assert_eq!(sim.particle(0).unwrap().position, Vec3::ZERO);
    assert_eq!(sim.angular_velocity(0), Some(6. * Vec3::Y));
    let p = sim.particle(1).unwrap();
    let overlap = (2. * RADIUS - p.position.norm()).max(0.);
    [
        p.position.x,
        p.position.z,
        p.velocity.x,
        p.velocity.z,
        sim.angular_velocity(1).unwrap().y,
        overlap,
    ]
}

fn main() {
    let mut args = env::args_os().skip(1);
    let bytes = fs::read(args.next().expect("expected integrators.bin")).unwrap();
    let csv = fs::read_to_string(args.next().expect("expected integrators.csv")).unwrap();
    let mut rows = csv.lines().skip(1);
    let mut runs = [
        Integrator::CenteredDifference,
        Integrator::ForwardEuler,
        Integrator::ExtendedTaylor,
        Integrator::Chung,
    ]
    .map(scene);
    let mut replay = Dem::from_checkpoint(&bytes).unwrap();
    assert_eq!(replay.integrator(), Integrator::Chung);
    assert_eq!(replay.checkpoint().unwrap(), bytes);
    let mut worst = 0_f64;
    for i in 0..=800 {
        if i > 0 {
            for sim in &mut runs {
                sim.step(DT).unwrap();
            }
        }
        if i > 200 {
            replay.step(DT).unwrap();
        }
        if i % 20 != 0 {
            continue;
        }
        let mut fields = rows.next().expect("missing DEM sample").split(',');
        let mut compare = |value: f64, expected: f64| {
            let error = (value - expected).abs();
            assert!(error < 1e-9, "step {i}, {value} vs {expected}");
            worst = worst.max(error);
        };
        let time: f64 = fields.next().unwrap().parse().unwrap();
        compare(runs[0].time(), time);
        if i >= 200 {
            compare(replay.time(), time);
        }
        for sim in &runs {
            let resumed =
                (i >= 200 && sim.integrator() == Integrator::Chung).then(|| sample(&replay));
            for (j, value) in sample(sim).into_iter().enumerate() {
                let measured = fields.next().unwrap().parse().unwrap();
                compare(value, measured);
                if let Some(state) = resumed {
                    compare(state[j], measured);
                }
            }
        }
        assert!(fields.next().is_none());
    }
    assert!(rows.next().is_none());
    println!("41 samples for four DEM integrators, maximum absolute difference {worst:e}");
}
