//! Controlled brake releases from src/tests/rust/brake-release.sh.
//! C++ orders each hub rotor, base and reads marker 1 relative to marker 2.
//! The Rust drive reads spin(B) - spin(A), so B is the rotor in these tests.
//! Both use the same +Z axis and sample the imposed spin before the first
//! unlocked step. The input below is a physical state, never a torque sign.
use chrono_rs::{
    brake::{brake_state, set_brake_tie, set_braking, SimpleBrakeSpec},
    joints::{Joint, Solver},
    math::{Frame, Vec3},
    physics::{BbContactSettings, Body, System},
};

const SPINS: [[f64; 4]; 2] = [[2., -3., 6., -5.], [0., 0., 1e-9, -1e-9]];
const DT: f64 = 1e-3;
// The two C++ runs agree on all fields except the sweep limit. The largest
// C++ residual of omega_next = omega + torque * dt / inertia is 2.23e-15 rad/s,
// and the largest Linux Rust and Wasm speed errors are both 5.33e-15 rad/s.
// Allow roundoff across targets, three orders below the smallest imposed spin.
const SPEED_TOL: f64 = 1e-12;

fn scene(sweeps: usize) -> (System, [usize; 4]) {
    let mut world = System::new(Vec3::ZERO);
    world.joint_solver = Solver::ChronoBb;
    assert!(world.set_bb_contact_settings(BbContactSettings {
        max_iterations: sweeps,
        ..Default::default()
    }));
    let mut base = Body::new(1., Vec3::ZERO).unwrap();
    base.fixed = true;
    world.add_body(base);
    let spec = SimpleBrakeSpec {
        max_torque: 16.,
        tracked: false,
    };
    let brakes = std::array::from_fn(|i| {
        let mut rotor = Body::new(3., Vec3::ZERO).unwrap();
        rotor.inertia = Vec3::new(3., 3., 2.);
        world.add_body(rotor);
        let hub = world.joints.len();
        let joint = Joint::lock_revolute(0, i + 1, Frame::IDENTITY, world.bodies()).unwrap();
        world.joints.push(joint);
        spec.install(&mut world, hub, true).unwrap()
    });
    (world, brakes)
}

#[test]
fn controlled_release_matches_both_cpp_sweep_counts_without_a_tie() {
    let mut rows = include_str!("brake-release.csv").lines();
    let mut worst = 0_f64;
    for sweeps in [3000, 4096] {
        for (case, spin) in SPINS.into_iter().enumerate() {
            let (mut world, brakes) = scene(sweeps);
            let steps = if case == 0 { 5 } else { 3 };
            for step in 0..steps {
                let mut expected = [[0.; 2]; 4];
                for (i, id) in brakes.into_iter().enumerate() {
                    let r = rows
                        .next()
                        .unwrap()
                        .split(',')
                        .map(|v| v.parse::<f64>().unwrap())
                        .collect::<Vec<_>>();
                    assert_eq!(r.len(), 8);
                    assert_eq!(
                        r[..4],
                        [sweeps as f64, case as f64, f64::from(step), i as f64]
                    );
                    let locked = step == 0;
                    assert_eq!(r[4], f64::from(locked));
                    assert!(set_braking(&mut world, id, if locked { 1. } else { 0.5 }));
                    let state = brake_state(&world, id).unwrap();
                    assert_eq!(state.locked, locked);
                    assert_eq!(state.capacity, r[6].abs());
                    let rotor = world.body_mut(i + 1).unwrap();
                    if step == 1 {
                        rotor.angular_velocity = spin[i] * Vec3::Z;
                    }
                    let before = rotor.angular_velocity.z;
                    assert!((before - r[5]).abs() < SPEED_TOL);
                    if !locked {
                        assert_eq!(r[6], if before > 0. { -8. } else { 8. });
                    }
                    expected[i] = [r[6], r[7]];
                }
                world.step(DT).unwrap();
                for (i, id) in brakes.into_iter().enumerate() {
                    let [torque, after] = expected[i];
                    if step > 0 {
                        assert!((world.drive_reaction(id).unwrap() - torque).abs() < 1e-12);
                    }
                    let speed = world.body(i + 1).unwrap().angular_velocity.z;
                    worst = worst.max((speed - after).abs());
                    assert!(
                        (speed - after).abs() < SPEED_TOL,
                        "{sweeps} {case} {step} {i}: {speed} vs {after}"
                    );
                }
            }
        }
    }
    assert!(rows.next().is_none());
    eprintln!("controlled release, largest rotor speed error {worst:e} rad/s");
}

#[test]
fn a_control_sign_override_expires_after_one_step() {
    let (mut world, brakes) = scene(3000);
    let id = brakes[0];
    world.body_mut(1).unwrap().angular_velocity = 2. * Vec3::Z;
    assert!(set_braking(&mut world, id, 0.5));
    assert!(set_brake_tie(&mut world, id, Some(-1.)));
    for torque in [8., -8.] {
        world.step(DT).unwrap();
        assert!((world.drive_reaction(id).unwrap() - torque).abs() < 1e-12);
    }
}
