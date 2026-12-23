//! The tilted bin of demo_MCORE_ballsNSC.cpp and a translating bin, each a
//! compiled ChSystemMulticoreNSC run (src/tests/rust/multicore-bin.sh),
//! replayed by `SystemNsc` from shapes to motion: the multicore collision
//! system finds the contacts, the step solves and integrates them.
use chrono_rs::collision::system::{ModelShape, ShapeInstance};
use chrono_rs::math::{Quat, Vec3};
use chrono_rs::multicore_contact::settings::SolverSettings;
use chrono_rs::multicore_contact::system::{RigidBody, SystemNsc};
use chrono_rs::multicore_contact::Mode;
use chrono_rs::physics::contact_material::ContactMaterialNsc;

/// Largest absolute difference of the contact force on the bin (N), its
/// torque (N·m), and the position (m), linear velocity (m/s) and angular
/// velocity (rad/s) of the probed balls, declared before any comparison.
/// The step follows the compiled operation order; the bound leaves room
/// for the rounding of `GetAngVelParent`, which the test forms as R ω of
/// the body-frame angular velocity.
const TOL: f64 = 1e-12;
const DT: f64 = 0.001;
const BELT: Vec3 = Vec3::new(0.5, 0.125, 0.0625);

fn material() -> ContactMaterialNsc {
    let mut m = ContactMaterialNsc::default();
    m.friction.set_friction(0.4);
    m
}

fn about_y(angle: f64) -> Quat {
    Quat::new((angle / 2.).cos(), 0., (angle / 2.).sin(), 0.)
}

// AddContainer: utils::AddBoxContainer of a 4 × 4 × 1 bin with 0.2 walls
// at (0, 0, 0.5) in the body frame, faces Z-, X-, X+, Y-, Y+ in that order.
fn bin(position: Vec3, rotation: Quat, velocity: Vec3) -> RigidBody {
    let mut b = RigidBody::new(1., Vec3::new(1., 1., 1.), Vec3::ZERO, position, rotation).unwrap();
    b.set_fixed(true);
    assert!(b.set_velocity(velocity));
    b
}

fn walls() -> Vec<(ShapeInstance, ContactMaterialNsc)> {
    let wall = |center: Vec3, size: Vec3| {
        let shape = ShapeInstance {
            shape: ModelShape::Box { half: size * 0.5 },
            position: center,
            rotation: Quat::IDENTITY,
        };
        (shape, material())
    };
    // The frame (0, 0, 0.5) plus the wall offsets ±(size / 2 + thickness
    // / 2), in the operation order of AddBoxContainer: the floor center is
    // 0.5 + (-0.6) = -0.09999999999999998, not -0.1.
    let (hsize, ht) = (Vec3::new(4., 4., 1.) / 2., 0.2 / 2.);
    let frame = Vec3::new(0., 0., 0.5);
    let at = |x: f64, y: f64, z: f64| frame + Vec3::new(x, y, z);
    vec![
        wall(at(0., 0., -hsize.z - ht), Vec3::new(4., 4., 0.2)),
        wall(at(-hsize.x - ht, 0., 0.), Vec3::new(0.2, 4., 1.)),
        wall(at(hsize.x + ht, 0., 0.), Vec3::new(0.2, 4., 1.)),
        wall(at(0., -hsize.y - ht, 0.), Vec3::new(4., 0.2, 1.)),
        wall(at(0., hsize.y + ht, 0.), Vec3::new(4., 0.2, 1.)),
    ]
}

fn ball(sys: &mut SystemNsc, mass: f64, position: Vec3, velocity: Vec3, omega: Vec3) {
    let inertia = 2.0 / 5.0 * mass * 0.15 * 0.15;
    let mut b = RigidBody::new(
        mass,
        Vec3::new(inertia, inertia, inertia),
        Vec3::ZERO,
        position,
        Quat::IDENTITY,
    )
    .unwrap();
    assert!(b.set_velocity(velocity));
    assert!(b.set_angular_velocity_parent(omega));
    let sphere = ShapeInstance {
        shape: ModelShape::Sphere { radius: 0.15 },
        position: Vec3::ZERO,
        rotation: Quat::IDENTITY,
    };
    sys.add_body(b, &[(sphere, material())]).unwrap();
}

fn scene(moving: bool) -> SystemNsc {
    let mut sys = SystemNsc::new();
    sys.collision_mut().set_envelope(0.01).unwrap();
    sys.collision_mut()
        .set_grid_resolution([10, 10, 10])
        .unwrap();
    let s = SolverSettings {
        solver_mode: Mode::Sliding,
        max_iteration_normal: 100,
        max_iteration_sliding: 100,
        max_iteration_spinning: 0,
        tolerance: 0.001,
        alpha: 0.,
        contact_recovery_speed: 10000.,
        ..SolverSettings::default()
    };
    sys.set_solver_settings(s);
    let tilt = if moving {
        0.
    } else {
        std::f64::consts::PI / 20.
    };
    sys.add_body(bin(Vec3::ZERO, about_y(tilt), Vec3::ZERO), &walls())
        .unwrap();
    if moving {
        ball(
            &mut sys,
            1.,
            Vec3::new(0., 0., 0.15),
            Vec3::ZERO,
            Vec3::new(0., 0.5, 0.),
        );
        ball(
            &mut sys,
            1.5,
            Vec3::new(0., 0., 0.45),
            Vec3::ZERO,
            Vec3::ZERO,
        );
        let v = Vec3::new(0.75, 0., 0.);
        ball(&mut sys, 1., Vec3::new(1.85, 0., 0.15), v, Vec3::ZERO);
    } else {
        for ix in -2..=2 {
            for iy in -2..=2 {
                let p = Vec3::new(0.4 * f64::from(ix), 0.4 * f64::from(iy), 1.);
                ball(&mut sys, 1., p, Vec3::ZERO, Vec3::ZERO);
            }
        }
    }
    sys
}

#[test]
fn tilted_bin_and_translating_bin_follow_the_compiled_system() {
    let mut csv = include_str!("multicore-bin.csv").lines();
    let mut worst: f64 = 0.;
    let mut rows = 0;
    for moving in [false, true] {
        let mut sys = scene(moving);
        for step in 1..=if moving { 128 } else { 512 } {
            if moving {
                // bin->SetPos((step - 1) dt belt) and SetPosDt(belt).
                let p = BELT * ((step - 1) as f64 * DT);
                let bin = sys.body_mut(0).unwrap();
                assert!(bin.set_pose(p, Quat::IDENTITY) && bin.set_velocity(BELT));
            }
            let report = sys.step(DT).unwrap();
            if !moving && step < 376 && step != 1 && step % 64 != 0 {
                continue;
            }
            let values: Vec<f64> = csv
                .next()
                .unwrap()
                .split(',')
                .map(|x| x.parse().unwrap())
                .collect();
            assert_eq!(values.len(), 36);
            let what = format!("moving {moving} step {step}");
            assert_eq!(
                values[..3],
                [
                    f64::from(u8::from(moving)),
                    step as f64,
                    report.contacts as f64
                ],
                "{what}"
            );
            let forces = sys.contact_forces().unwrap();
            let q = sys.bodies()[0].rotation();
            let torque = q.rotate(Vec3::new(forces[3], forces[4], forces[5]));
            let mut got = vec![
                forces[0], forces[1], forces[2], torque.x, torque.y, torque.z,
            ];
            let n = sys.bodies().len();
            for i in [1, n / 2, n - 1] {
                let b = &sys.bodies()[i];
                let w = b.rotation().rotate(b.angular_velocity_local());
                for v in [b.position(), b.velocity(), w] {
                    got.extend([v.x, v.y, v.z]);
                }
            }
            for (j, (a, e)) in got.iter().zip(&values[3..]).enumerate() {
                let err = (a - e).abs();
                worst = worst.max(err);
                assert!(err < TOL, "{what} value {j}: {a} vs {e}");
            }
            rows += 1;
        }
    }
    assert_eq!(csv.next(), None);
    assert_eq!(rows, 143 + 128);
    eprintln!("multicore bin: {rows} rows, largest error {worst:e}");
}
