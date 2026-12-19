//! Compare the oblique impact with impactor.mjs and resume its checkpoint
//! at 10 ms while the boundary sphere carries a pending force and torque.
use chrono_rs::{
    dem::{Dem, Friction, Sphere},
    math::Vec3,
};
use std::{env, fs};

const DT: f64 = 0.00005;
const RADIUS: f64 = 0.025;
const MASS: f64 = 0.1;
const IMPACTOR_MASS: f64 = 0.08;
const HEIGHT: f64 = 0.075;
const INITIAL: Vec3 = Vec3::new(0.3, 0., -1.);

fn scene() -> Dem {
    let bounds = Vec3::new(0.2, 0.2, 0.2);
    let mut sim = Dem::new(RADIUS, MASS, 50000., 300., Vec3::ZERO, -bounds, bounds).unwrap();
    assert!(sim.set_multi_step_friction(Friction {
        coefficient: 0.3,
        stiffness: 15000.,
        damping: 300.,
    }));
    sim.add_sphere(Sphere {
        center: HEIGHT * Vec3::Z,
        radius: 0.05,
        mass: IMPACTOR_MASS,
        velocity: INITIAL,
        angular_velocity: Vec3::ZERO,
        outward: false,
        fixed: false,
    })
    .unwrap();
    for y in [-0.03, 0.03] {
        sim.add_particle(y * Vec3::Y, Vec3::ZERO).unwrap();
    }
    sim
}

fn sample(sim: &Dem) -> [f64; 15] {
    let s = &sim.spheres()[0];
    let force = sim.sphere_forces()[0];
    let torque = sim.sphere_torques()[0];
    let mut p = s.mass * s.velocity;
    let mut angular = s.center.cross(p) + (0.4 * s.mass * s.radius.powi(2)) * s.angular_velocity;
    for (id, grain) in sim.particles().iter().enumerate() {
        p += MASS * grain.velocity;
        angular += grain.position.cross(MASS * grain.velocity)
            + (0.4 * MASS * RADIUS.powi(2)) * sim.angular_velocity(id).unwrap();
    }
    // Include the sphere impulse that the next step will apply.
    let raw_pz = p.z;
    p += DT * force;
    angular += DT * (s.center.cross(force) + torque);
    let initial_p = IMPACTOR_MASS * INITIAL;
    assert!((p - initial_p).norm() < 1e-12);
    assert!((angular - (HEIGHT * Vec3::Z).cross(initial_p)).norm() < 1e-12);
    let grain = sim.particle(1).unwrap();
    [
        sim.time(),
        s.center.x,
        s.center.z,
        s.velocity.x,
        s.velocity.z,
        s.angular_velocity.y,
        force.x,
        force.z,
        torque.y,
        grain.velocity.y,
        grain.velocity.z,
        sim.angular_velocity(1).unwrap().y,
        raw_pz,
        p.z,
        angular.y,
    ]
}

fn main() {
    let mut args = env::args_os().skip(1);
    let bytes = fs::read(args.next().expect("expected impactor.bin")).unwrap();
    let csv = fs::read_to_string(args.next().expect("expected impactor.csv")).unwrap();
    let mut rows = csv.lines().skip(1);
    let mut native = scene();
    let mut replay = Dem::from_checkpoint(&bytes).unwrap();
    assert_eq!(replay.checkpoint().unwrap(), bytes);
    let mut worst = 0_f64;
    for i in 0..=400 {
        if i > 0 {
            native.step(DT).unwrap();
        }
        if i > 200 {
            replay.step(DT).unwrap();
        }
        if i % 10 != 0 {
            continue;
        }
        let mut fields = rows.next().expect("missing impact sample").split(',');
        let resumed = (i >= 200).then(|| sample(&replay));
        for (j, value) in sample(&native).into_iter().enumerate() {
            let measured: f64 = fields.next().unwrap().parse().unwrap();
            for actual in [Some(value), resumed.map(|s| s[j])].into_iter().flatten() {
                let error = (actual - measured).abs();
                assert!(error < 1e-8, "step {i}, column {j}, {actual} vs {measured}");
                worst = worst.max(error);
            }
        }
        assert!(fields.next().is_none());
    }
    assert!(rows.next().is_none());
    println!("41 DEM impact samples, maximum absolute difference {worst:e}");
}
