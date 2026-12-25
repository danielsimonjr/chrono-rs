//! Replay the real Little_Hexy: seven bodies, six motor frames and 240 steps of
//! the control, thrust, back torque, drag and air laws. The tolerance, declared before
//! the comparison, is 1e-11 relative to the larger of one and the expected value:
//! the laws are closed-form, and one ulp of the pressure (1e5 Pa) is 1.5e-11.
use chrono_rs::{
    math::{Frame, Quat, Vec3},
    mbd_matrix::Matrix33,
    physics::{Body, Material},
    robot::{
        copter::{Copter, CopterError, CopterSpec},
        shapes::ShapeForm,
    },
};

const CSV: &str = include_str!("robot-copter.csv");
const TOLERANCE: f64 = 1e-11;

fn hexy() -> Copter {
    let mut c = Copter::little_hexy(Vec3::new(0.25, -0.5, 3.), Vec3::new(0., 0., -9.81)).unwrap();
    assert!(c.set_linear_drag(0.5, 0.4));
    c.set_init_altitude(100.);
    c.set_ground_temperature(290.);
    c.set_temperature(290.);
    c
}

fn same_sign(q: Quat, reference: &[f64]) -> [f64; 4] {
    let q = [q.w, q.x, q.y, q.z];
    let dot: f64 = q.iter().zip(reference).map(|(a, b)| a * b).sum();
    q.map(|v| if dot < 0. { -v } else { v })
}

fn close(
    name: &str,
    row: usize,
    actual: &[f64],
    expected: &[f64],
    tolerance: f64,
    worst: &mut f64,
) {
    assert_eq!(actual.len(), expected.len(), "{name} row {row}");
    if actual
        .iter()
        .zip(expected)
        .any(|(a, b)| (a - b).abs() >= tolerance * b.abs().max(1.))
    {
        for (i, (a, b)) in actual.iter().zip(expected).enumerate() {
            eprintln!(
                "{name} row {row} field {i}: {a:e} vs {b:e} ({:e})",
                (a - b).abs()
            );
        }
    }
    for (i, (a, b)) in actual.iter().zip(expected).enumerate() {
        *worst = worst.max((a - b).abs());
        assert!(
            (a - b).abs() < tolerance * b.abs().max(1.),
            "{name} row {row} field {i}: {a} vs {b}"
        );
    }
}

fn commands(copter: &mut Copter, step: usize) {
    let incremental = |c: &mut Copter, u: [f64; 6]| c.control_incremental(&u).unwrap();
    match step {
        1 => incremental(copter, [0.5; 6]),
        40 => incremental(copter, [0.125; 6]),
        60 => incremental(copter, [0., 0.0625, 0., 0.0625, 0., 0.0625]),
        100 => incremental(copter, [0.125, 0., 0., 0., 0., 0.125]),
        140 => incremental(copter, [0., 0., 0., 0.25, 0.25, 0.25]),
        180 => copter
            .control_absolute(&[1.5, -1.5, 0.5, -0.25, 0., 0.75])
            .unwrap(),
        200 => incremental(copter, [0.75; 6]),
        _ => {}
    }
}

// The laws of `update` run on the C++ state of the previous row: the motor
// speeds after the last step, and the chassis velocity and position.
#[test]
fn replays_assembly_and_laws() {
    let mut copter = hexy();
    let mut worst = 0f64;
    let mut counts = [0usize; 3];
    let rows: Vec<Vec<f64>> = CSV
        .lines()
        .map(|l| l.split(',').map(|x| x.parse().unwrap()).collect())
        .collect();
    for (row, v) in rows.iter().enumerate().filter(|(_, v)| v[0] < 3.) {
        match v[0] as usize {
            0 => {
                let b = &copter.bodies()[v[1] as usize];
                let (p, i) = (b.position, b.inertia);
                let actual = [b.mass(), p.x, p.y, p.z, i.x, i.y, i.z];
                let expected = [&v[2..6], &v[10..13]].concat();
                close("body", row, &actual, &expected, TOLERANCE, &mut worst);
                let q = same_sign(b.orientation, &v[6..10]);
                close("rotation", row, &q, &v[6..10], TOLERANCE, &mut worst);
                counts[0] += 1;
            }
            1 => {
                let f = copter.motor_frame(v[1] as usize).unwrap();
                let p = f.position;
                close(
                    "motor",
                    row,
                    &[p.x, p.y, p.z],
                    &v[2..5],
                    TOLERANCE,
                    &mut worst,
                );
                let q = same_sign(f.rotation, &v[5..9]);
                close("motor rotation", row, &q, &v[5..9], TOLERANCE, &mut worst);
                counts[1] += 1;
            }
            _ => {
                let step = v[1] as usize;
                commands(&mut copter, step);
                // State after the previous step: rates, chassis position and velocity.
                let (rates, position, velocity) = if step == 1 {
                    ([0.; 6].to_vec(), Vec3::new(0.25, -0.5, 3.), Vec3::ZERO)
                } else {
                    let p = &rows[row - 1];
                    (
                        p[21..27].to_vec(),
                        Vec3::new(p[32], p[33], p[34]),
                        Vec3::new(p[39], p[40], p[41]),
                    )
                };
                copter.update_with(&rates, velocity, position);
                let (thrust, torque, drag) = copter.loads();
                let mut actual = copter.fractions().to_vec();
                actual.extend(thrust);
                actual.extend(torque);
                actual.extend(copter.air());
                actual.push(drag);
                let expected = [&v[3..21], &v[27..32]].concat();
                close("laws", row, &actual, &expected, TOLERANCE, &mut worst);
                counts[2] += 1;
            }
        }
    }
    assert_eq!(counts, [7, 6, 240]);
    println!(
        "robot-copter: {} samples, largest error {worst:e}",
        counts.iter().sum::<usize>()
    );
}

// The stepped motion of the C++: commands, `Update` and one step of 1/256 s, then the motor speeds and the chassis
// position, rotation, velocity and angular velocity of each kind-2 row. The C++ drag never acts (`Copter.h:258-261`),
// so the copter runs with its compiled quirks. The tolerance is the one of the laws: the C++ table does not change
// beyond 4e-12 rad/s when its PSOR solver runs 20000 sweeps instead of 2000, so the solver has converged.
#[test]
fn replays_the_stepped_motion() {
    let mut copter = hexy();
    copter.set_compiled_quirks(true);
    let mut worst = 0f64;
    let mut steps = 0;
    for (row, v) in CSV
        .lines()
        .map(|l| {
            l.split(',')
                .map(|x| x.parse::<f64>().unwrap())
                .collect::<Vec<_>>()
        })
        .enumerate()
        .filter(|(_, v)| v[0] == 2.)
    {
        commands(&mut copter, v[1] as usize);
        copter.update();
        copter.step(1. / 256.).unwrap();
        let rates: Vec<f64> = (0..6).map(|i| copter.motor_speed(i).unwrap()).collect();
        let b = &copter.bodies()[0];
        let (p, u, w) = (b.position, b.velocity, b.angular_velocity);
        close(
            "time",
            row,
            &[copter.time()],
            &v[2..3],
            TOLERANCE,
            &mut worst,
        );
        close("rates", row, &rates, &v[21..27], TOLERANCE, &mut worst);
        let motion = [p.x, p.y, p.z, u.x, u.y, u.z, w.x, w.y, w.z];
        let expected = [&v[32..35], &v[39..45]].concat();
        close("chassis", row, &motion, &expected, TOLERANCE, &mut worst);
        let q = same_sign(b.orientation, &v[35..39]);
        close(
            "chassis rotation",
            row,
            &q,
            &v[35..39],
            TOLERANCE,
            &mut worst,
        );
        steps += 1;
    }
    assert_eq!(steps, 240);
    println!("robot-copter stepped: {steps} steps, largest error {worst:e}");
}

// The drag acts by default, against the velocity, as `SetLinearDragCoeff` documents: the falling copter then falls
// more slowly than with the compiled quirk.
#[test]
fn drag_acts_unless_compiled_quirks() {
    let fall = |quirks: bool| {
        let mut copter = hexy();
        copter.set_compiled_quirks(quirks);
        for _ in 0..64 {
            copter.update();
            copter.step(1. / 256.).unwrap();
        }
        copter.bodies()[0].velocity.z
    };
    let (applied, compiled) = (fall(false), fall(true));
    assert!(compiled < applied && applied < 0., "{applied} {compiled}");
    // Free fall for 64 steps of 1/256 s with the compiled quirk: the propellers stay at rest and nothing else acts.
    assert!((compiled + 9.81 * 0.25).abs() < 1e-12, "{compiled}");
}

// The default drag in numbers: the momentum of the whole copter changes by gravity and by the drag on the chassis
// only (the motors are internal). The drag of a step is `0.5 Cd S rho v^2` against the chassis velocity that `update`
// saw before the previous step, as `step` documents. The tolerance is that of the rounding of the momentum sums.
#[test]
fn default_drag_changes_the_momentum_by_its_value() {
    const TOLERANCE: f64 = 1e-11;
    let mut copter = hexy();
    let dt = 1. / 256.;
    let momentum = |c: &Copter| {
        c.bodies()
            .iter()
            .fold(Vec3::ZERO, |sum, b| sum + b.velocity * b.mass())
    };
    let mass: f64 = copter.bodies().iter().map(|b| b.mass()).sum();
    let (mut pending, mut worst, mut largest) = (Vec3::ZERO, 0f64, 0f64);
    for _ in 0..64 {
        copter.update();
        let v = copter.bodies()[0].velocity;
        let drag = 0.5 * 0.5 * 0.4 * 1.225 * v.dot(v);
        assert!((copter.loads().2 - drag).abs() <= 1e-15 * drag.max(1.));
        let next = if v.norm() > 0. {
            -v / v.norm() * drag
        } else {
            Vec3::ZERO
        };
        let expected = momentum(&copter) + (Vec3::new(0., 0., -9.81) * mass + pending) * dt;
        copter.step(dt).unwrap();
        worst = worst.max((momentum(&copter) - expected).norm());
        largest = largest.max(pending.norm());
        pending = next;
    }
    assert!(largest > 0.5, "{largest}");
    assert!(worst < TOLERANCE, "{worst:e}");
}

fn rows(kind: f64) -> impl Iterator<Item = (usize, Vec<f64>)> {
    CSV.lines()
        .map(|l| l.split(',').map(|x| x.parse().unwrap()).collect())
        .enumerate()
        .filter(move |(_, v): &(usize, Vec<f64>)| v[0] == kind)
}

fn turn(q: Quat) -> Matrix33 {
    Matrix33::from_quaternion(q).unwrap()
}

/// The rotations of the generator: about z, about x and about (1, 2, -2) / 3.
fn turns() -> [Quat; 3] {
    [
        Quat::from_axis_angle(Vec3::Z, 0.7),
        Quat::from_axis_angle(Vec3::X, -1.1),
        Quat::from_axis_angle(Vec3::new(1., 2., -2.) / 3., 2.5),
    ]
}

// The getters before and after the setters. The C++ keeps the ground density (Copter.h:95), the port stores it.
#[test]
fn replays_the_getters() {
    for quirks in [false, true] {
        getters(quirks);
    }
}

fn getters(quirks: bool) {
    let mut copter = Copter::little_hexy(Vec3::new(0.25, -0.5, 3.), Vec3::ZERO).unwrap();
    copter.set_compiled_quirks(quirks);
    let mut worst = 0f64;
    let mut count = 0;
    for (row, v) in rows(3.) {
        let mut density = 1.225;
        if v[1] == 1. {
            assert!(copter.set_linear_drag(0.75, 0.375));
            copter.set_ground_pressure(99000.);
            copter.set_ground_air_density(1.1);
            copter.set_init_altitude(250.);
            copter.set_ground_temperature(281.);
            density = if quirks { v[5] } else { 1.1 };
        }
        assert_eq!(v[5], 1.225, "the C++ ignores the argument");
        assert_eq!(copter.ground_air_density(), density);
        let actual = [
            copter.linear_drag_coeff(),
            copter.linear_drag_surface(),
            copter.ground_air_pressure(),
            copter.init_altitude(),
            copter.ground_temperature(),
        ];
        let expected = [v[2], v[3], v[4], v[6], v[7]];
        close("getters", row, &actual, &expected, TOLERANCE, &mut worst);
        count += 1;
    }
    assert_eq!(count, 2);
}

// `RotateCopter` as compiled, three calls in turn.
#[test]
fn replays_the_compiled_rotation() {
    let mut copter = Copter::little_hexy(Vec3::new(0.25, -0.5, 3.), Vec3::ZERO).unwrap();
    copter.set_compiled_quirks(true);
    let mut worst = 0f64;
    let mut count = 0;
    for (row, v) in rows(4.) {
        if v[2] == 0. {
            assert!(copter.rotate(turn(turns()[v[1] as usize])));
        }
        let b = &copter.bodies()[v[2] as usize];
        let (p, q) = (b.position, same_sign(b.orientation, &v[6..10]));
        close(
            "rotated position",
            row,
            &[p.x, p.y, p.z],
            &v[3..6],
            TOLERANCE,
            &mut worst,
        );
        close("rotated", row, &q, &v[6..10], TOLERANCE, &mut worst);
        count += 1;
    }
    assert_eq!(count, 21);
    println!("robot-copter rotate: {count} samples, largest error {worst:e}");
}

// The default rotation is rigid: every body frame relative to the chassis keeps its value, the chassis stays at its
// position and turns by the matrix in world axes, and a step leaves the joints closed.
#[test]
fn rotation_is_rigid_about_the_chassis() {
    let start = Vec3::new(0.25, -0.5, 3.);
    let mut copter = Copter::little_hexy(start, Vec3::ZERO).unwrap();
    let relative = |c: &Copter| -> Vec<Frame> {
        let frame = |b: &Body| Frame::new(b.position, b.orientation);
        let chassis = frame(&c.bodies()[0]);
        c.bodies()
            .iter()
            .map(|b| chassis.inverse() * frame(b))
            .collect()
    };
    let before = relative(&copter);
    let mut orientation = Quat::IDENTITY;
    for q in turns() {
        assert!(copter.rotate(turn(q)));
        orientation = q * orientation;
        let chassis = &copter.bodies()[0];
        assert_eq!(chassis.position, start);
        let e = orientation.rotate(Vec3::new(1., 2., 3.))
            - chassis.orientation.rotate(Vec3::new(1., 2., 3.));
        assert!(e.norm() < 1e-14, "{e:?}");
        for (a, b) in relative(&copter).iter().zip(&before) {
            assert!((a.position - b.position).norm() < 1e-14);
            assert!((a.rotation.rotate(Vec3::X) - b.rotation.rotate(Vec3::X)).norm() < 1e-14);
            assert!((a.rotation.rotate(Vec3::Y) - b.rotation.rotate(Vec3::Y)).norm() < 1e-14);
        }
    }
    copter.step(1. / 256.).unwrap();
    assert!((copter.bodies()[0].position - start).norm() < 1e-13);
    // A matrix that is not a rotation changes nothing.
    let kept = copter.bodies()[0].orientation;
    for bad in [
        [[1., 0., 0.], [0., 1., 0.], [0., 0., -1.]],
        [[2., 0., 0.], [0., 1., 0.], [0., 0., 1.]],
        [[f64::NAN, 0., 0.], [0., 1., 0.], [0., 0., 1.]],
    ] {
        assert!(!copter.rotate(chrono_rs::mbd_matrix::Matrix(bad)));
    }
    assert_eq!(copter.bodies()[0].orientation, kept);
}

// The copter rests on a floor on its legs box: chassis center 0.46 m above the floor, and the normal impulses carry
// the weight. The tolerance is the contact envelope and the 0.1 mm of a settled step.
#[test]
fn lands_on_its_collision_box() {
    let weight = Vec3::new(0., 0., -9.81);
    let material = Material {
        friction: Some(0.6),
        ..Default::default()
    };
    let mut copter = Copter::little_hexy(Vec3::new(1., 2., 0.47), weight).unwrap();
    assert!(copter.add_floor(0., material));
    assert!(!copter.add_floor(0., material), "one floor only");
    assert_eq!(copter.bodies().len(), 7);
    let mut falling = copter.clone();
    assert!(copter.add_collision_shapes(material));
    for c in [&mut copter, &mut falling] {
        for _ in 0..128 {
            c.step(1. / 256.).unwrap();
        }
    }
    let rest = copter.bodies()[0].position.z;
    assert!((rest - 0.46).abs() < 1e-3, "{rest}");
    assert!(copter.bodies()[0].velocity.norm() < 1e-3);
    // Without collision shapes the copter falls through the floor: g t^2 / 2 is 1.23 m.
    assert!(falling.bodies()[0].position.z < -0.7);
}

#[test]
fn shapes_reject_invalid_input() {
    let bad = Frame::new(Vec3::new(f64::NAN, 0., 0.), Quat::IDENTITY);
    let mut copter = hexy();
    assert!(!copter.add_visualization_assets(bad, Frame::IDENTITY));
    assert!(!copter.add_visualization_assets(Frame::IDENTITY, bad));
    assert!(copter.visual_shapes().is_empty());
    let sticky = Material {
        friction: Some(-1.),
        ..Default::default()
    };
    assert!(!copter.add_collision_shapes(sticky) && copter.collision_shapes().is_empty());
    assert!(!copter.add_floor(f64::INFINITY, Material::default()));
    assert!(!copter.add_floor(0., sticky));
    assert!(copter.add_collision_shapes(Material::default()));
    assert!(
        !copter.add_collision_shapes(Material::default()),
        "a second call"
    );
    assert_eq!(copter.collision_shapes().len(), 2);
    // `Copter<nop>` without mesh files or collision shapes, as the C++ base class.
    let plain = CopterSpec {
        chassis_mesh: String::new(),
        propeller_mesh: String::new(),
        collision: Vec::new(),
        ..CopterSpec::little_hexy()
    };
    let mut plain = Copter::new(plain, Vec3::ZERO, Vec3::ZERO).unwrap();
    assert_eq!(
        (
            plain.chassis_mesh_filename(),
            plain.propeller_mesh_filename()
        ),
        ("", "")
    );
    assert!(!plain.add_visualization_assets(Frame::IDENTITY, Frame::IDENTITY));
    assert!(!plain.add_collision_shapes(Material::default()));
    let mut wrong = CopterSpec::little_hexy();
    wrong.collision[0].form = ShapeForm::Sphere(-1.);
    assert!(Copter::new(wrong, Vec3::ZERO, Vec3::ZERO).is_err());
}

#[test]
fn climb_follows_the_net_force() {
    let mut copter = Copter::little_hexy(Vec3::ZERO, Vec3::new(0., 0., -9.81)).unwrap();
    copter.control_absolute(&[0.9; 6]).unwrap();
    for _ in 0..80 {
        copter.update();
        copter.step(1. / 256.).unwrap();
    }
    let before = copter.bodies()[0].velocity.z;
    for _ in 0..16 {
        copter.update();
        copter.step(1. / 256.).unwrap();
    }
    let (thrust, _, _) = copter.loads();
    let mass: f64 = copter.bodies().iter().map(|b| b.mass()).sum();
    let expected = (thrust.iter().sum::<f64>() / mass - 9.81) * 16. / 256.;
    let gained = copter.bodies()[0].velocity.z - before;
    assert!(
        (gained - expected).abs() < 1e-3 * expected.abs().max(0.1),
        "{gained} vs {expected}"
    );
}

#[test]
fn thrust_and_torque_follow_the_propeller_laws() {
    // Analytic values of Little_Hexy: Ct 0.0587, Cp 0.018734, Dp 0.6718 m, rho 1.225.
    let mut copter = Copter::little_hexy(Vec3::ZERO, Vec3::ZERO).unwrap();
    copter.control_absolute(&[1.; 6]).unwrap();
    copter.update();
    copter.step(1. / 256.).unwrap();
    copter.update();
    let rps = 4468. / 60.;
    let (thrust, torque, drag) = copter.loads();
    let expected_thrust = 0.0587 * 1.225 * rps * rps * 0.6718f64.powi(4);
    let expected_torque = 0.018734 * 1.225 * rps * rps * 0.6718f64.powi(5) / std::f64::consts::TAU;
    for i in 0..6 {
        assert!((copter.motor_speed(i).unwrap() / std::f64::consts::TAU - rps).abs() < 1e-6);
        assert!((thrust[i] - expected_thrust).abs() / expected_thrust < 1e-9);
        assert!((torque[i] - expected_torque).abs() / expected_torque < 1e-9);
    }
    assert_eq!(drag, 0.);
}

#[test]
fn rejects_invalid_input_without_a_state_change() {
    let mut copter = hexy();
    assert_eq!(copter.control_absolute(&[0.; 5]), Err(CopterError::Spec));
    assert_eq!(
        copter.control_incremental(&[f64::NAN; 6]),
        Err(CopterError::Spec)
    );
    assert!(copter.control_absolute(&[2., -2., 0., 0., 0., 0.]).is_ok());
    assert_eq!(&copter.fractions()[..2], [1., -1.]);
    assert_eq!(copter.step(0.), Err(CopterError::Step));
    assert!(!copter.set_linear_drag(f64::NAN, 1.));
    assert_eq!(copter.time(), 0.);
    copter.set_ground_air_density(1.0);
    assert_eq!(copter.ground_air_density(), 1.0);
    assert_eq!(copter.air()[3], 1.225);
    let mut spec = chrono_rs::robot::copter::CopterSpec::little_hexy();
    spec.clockwise.pop();
    assert!(Copter::new(spec, Vec3::ZERO, Vec3::ZERO).is_err());
}
