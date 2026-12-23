//! Replay ChChassis, ChChassisRear and the ChVehicle attitude queries against
//! the C++ table, in the ISO and the Y-up world frame.
use chrono_rs::{
    kinematics::MovingFrame,
    math::{Frame, Quat, Vec3},
    vehicle_core::{ChassisKinematics, WorldFrame},
};

/// Closed-form rigid-body kinematics with lengths up to 5 m and rates up to
/// 8 m/s²: 2e-13 absolute. The C++ frames go through rotation matrices and
/// quaternion products in another order, which differs in the last bits; the
/// largest measured error is 1.5e-14.
const TOLERANCE: f64 = 2e-13;
const POINTS: [Vec3; 2] = [Vec3::new(0.7, -0.4, 0.3), Vec3::new(-2., 1., -0.5)];

fn rows() -> Vec<Vec<f64>> {
    include_str!("vehicle-chassis.csv")
        .lines()
        .map(|l| l.split(',').map(|x| x.parse().unwrap()).collect())
        .collect()
}

fn v(r: &[f64]) -> Vec3 {
    Vec3::new(r[0], r[1], r[2])
}

fn q(r: &[f64]) -> Quat {
    Quat::new(r[0], r[1], r[2], r[3])
}

fn world(index: f64) -> WorldFrame {
    if index == 0. {
        WorldFrame::iso()
    } else {
        WorldFrame::y_up()
    }
}

fn close(actual: &[f64], expected: &[f64], what: &str) -> f64 {
    assert_eq!(actual.len(), expected.len(), "{what}");
    let mut worst = 0f64;
    for (i, (a, e)) in actual.iter().zip(expected).enumerate() {
        let err = (a - e).abs();
        assert!(err <= TOLERANCE, "{what} field {i}: {a} vs {e}");
        worst = worst.max(err);
    }
    worst
}

fn push(out: &mut Vec<f64>, v: Vec3) {
    out.extend([v.x, v.y, v.z]);
}

fn pushq(out: &mut Vec<f64>, q: Quat) {
    // A quaternion and its negative are the same rotation; compare with w >= 0
    // unless w is zero.
    let q = if q.w < 0. {
        Quat::new(-q.w, -q.x, -q.y, -q.z)
    } else {
        q
    };
    out.extend([q.w, q.x, q.y, q.z]);
}

fn sign_fixed(r: &[f64]) -> Vec<f64> {
    let mut out = Vec::new();
    pushq(&mut out, q(r));
    out
}

#[test]
fn chassis_queries_match_cpp() {
    let rows = rows();
    assert_eq!(rows.len(), 42);
    let mut worst = 0f64;
    let mut states: Vec<(f64, f64, ChassisKinematics)> = Vec::new();
    let mut counts = [0; 3];
    for r in &rows {
        let w = world(r[1]);
        match r[0] as u8 {
            0 => {
                let com = Frame::new(v(&r[3..]), q(&r[6..]));
                let k = ChassisKinematics::initialize(&w, v(&r[10..]), q(&r[13..]), r[17], com)
                    .unwrap();
                let driver = v(&r[18..]);
                let reference = k.reference().frame;
                let mut out = Vec::new();
                push(&mut out, reference.position);
                pushq(&mut out, reference.rotation);
                push(&mut out, k.com.frame.position);
                pushq(&mut out, k.com.frame.rotation);
                push(&mut out, k.com.velocity);
                push(&mut out, k.position());
                pushq(&mut out, k.rotation(&w));
                push(&mut out, k.point_location(driver));
                out.extend([k.speed(), k.com_speed()]);
                let mut expected = r[21..].to_vec();
                for at in [3, 10, 20] {
                    expected.splice(at..at + 4, sign_fixed(&r[21 + at..]));
                }
                worst = worst.max(close(&out, &expected, &format!("init {r:?}")));
                states.push((r[1], r[2], k));
            }
            1 => {
                let (_, _, base) = states
                    .iter()
                    .find(|(wi, c, _)| *wi == r[1] && *c == r[2])
                    .unwrap();
                let mut k = *base;
                k.com = MovingFrame {
                    frame: k.com.frame,
                    velocity: v(&r[4..]),
                    angular_velocity: v(&r[7..]),
                    acceleration: v(&r[10..]),
                    angular_acceleration: v(&r[13..]),
                };
                let normal = v(&r[16..]);
                let mut out = Vec::new();
                push(&mut out, k.linear_velocity());
                push(&mut out, k.angular_velocity());
                let rates = k.rates();
                out.extend([
                    k.speed(),
                    k.com_speed(),
                    rates.x,
                    rates.y,
                    rates.z,
                    k.turn_rate(&w),
                ]);
                for p in POINTS {
                    push(&mut out, k.point_location(p));
                    push(&mut out, k.point_velocity(p));
                    push(&mut out, k.point_acceleration(p));
                }
                push(&mut out, k.drag_force(0.5, 2.5, 1.2).unwrap());
                // The drag acts at the COM with no torque.
                out.extend([0.; 6]);
                let (roll, pitch, _) = k.roll_pitch_yaw(&w, true).unwrap();
                let (troll, tpitch) = k.roll_pitch_on(normal).unwrap();
                out.extend([roll, pitch, k.slip_angle(), troll, tpitch]);
                worst = worst.max(close(&out, &r[19..], &format!("motion {:?}", &r[..4])));
                // The terrain roll and pitch keep the sign of a C++ zero: -0
                // when the cross product vanishes (ChVehicle.cpp:318).
                let n = out.len();
                for i in [n - 2, n - 1] {
                    let e = r[19 + i];
                    if e == 0. {
                        assert_eq!(
                            out[i].to_bits(),
                            e.to_bits(),
                            "motion {:?} field {i}",
                            &r[..4]
                        );
                    }
                }
            }
            _ => {
                let (_, _, front) = states
                    .iter()
                    .find(|(wi, c, _)| *wi == r[1] && *c == 1.)
                    .unwrap();
                let com = Frame::new(v(&r[2..]), q(&r[5..]));
                let k = ChassisKinematics::initialize_rear(front, v(&r[9..]), v(&r[12..]), com)
                    .unwrap();
                let reference = k.reference().frame;
                let mut out = Vec::new();
                push(&mut out, reference.position);
                pushq(&mut out, reference.rotation);
                push(&mut out, k.com.frame.position);
                push(&mut out, k.com.velocity);
                let mut expected = r[15..].to_vec();
                expected.splice(3..7, sign_fixed(&r[18..]));
                worst = worst.max(close(&out, &expected, "rear"));
            }
        }
        counts[r[0] as usize] += 1;
    }
    assert_eq!(counts, [8, 32, 2]);
    eprintln!("largest error {worst:e}");
}

#[test]
fn rejections() {
    let w = WorldFrame::iso();
    let com = Frame::IDENTITY;
    let nan = Vec3::new(f64::NAN, 0., 0.);
    assert!(ChassisKinematics::initialize(&w, nan, Quat::IDENTITY, 0., com).is_none());
    assert!(
        ChassisKinematics::initialize(&w, Vec3::ZERO, Quat::new(0., 0., 0., 0.), 0., com).is_none()
    );
    assert!(
        ChassisKinematics::initialize(&w, Vec3::ZERO, Quat::IDENTITY, f64::INFINITY, com).is_none()
    );
    let k = ChassisKinematics::initialize(&w, Vec3::ZERO, Quat::IDENTITY, 1., com).unwrap();
    assert!(ChassisKinematics::initialize_rear(&k, nan, Vec3::ZERO, com).is_none());
    assert!(k.drag_force(1., f64::NAN, 1.).is_none());
    assert!(k.roll_pitch_on(nan).is_none());
    // Zero speed: no drag, slip angle 0, and below 1e-4 m/s as well.
    let mut slow = k;
    slow.com.velocity = Vec3::new(1e-4, 1., 0.);
    assert_eq!(slow.slip_angle(), 0.);
    slow.com.velocity = Vec3::new(-2e-4, 2e-4, 0.);
    assert!((slow.slip_angle() - std::f64::consts::FRAC_PI_4).abs() < 1e-15);
    slow.com.velocity = Vec3::ZERO;
    assert_eq!(slow.drag_force(0.5, 2., 1.2).unwrap().x, 0.);
}

#[test]
fn rigid_chassis_feeds_the_same_queries() {
    use chrono_rs::{chassis::ChassisSpec, composite::MassProperties, physics::System};
    // A chassis whose inertia has products: the Rust body turns to principal
    // axes, the queries keep the reference axes as RigidChassis does.
    let spec = ChassisSpec {
        properties: MassProperties {
            mass: 1500.,
            com: Vec3::new(0.3, -0.1, 0.4),
            inertia: [[500., -12., 30.], [-12., 1800., 5.], [30., 5., 2100.]],
        },
        driver: Some(Frame::IDENTITY),
        front: None,
        rear: Vec3::ZERO,
        has_contact: false,
        contact: None,
    };
    let mut system = System::new(Vec3::ZERO);
    let pose = Frame::new(Vec3::new(1., 2., 0.5), Quat::from_axis_angle(Vec3::Z, 0.4));
    let chassis = spec.install(&mut system, pose, 5., false).unwrap();
    let k = chassis.kinematics(&system).unwrap();
    let direct = ChassisKinematics::initialize(
        &WorldFrame::iso(),
        pose.position,
        pose.rotation,
        5.,
        Frame::new(spec.properties.com, Quat::IDENTITY),
    )
    .unwrap();
    assert!((k.position() - direct.position()).norm() < 1e-12);
    assert!((k.speed() - 5.).abs() < 1e-12);
    assert!((k.com_speed() - direct.com_speed()).abs() < 1e-12);
    assert!((k.point_location(Vec3::X) - direct.point_location(Vec3::X)).norm() < 1e-12);
    assert!(k.slip_angle().abs() < 1e-12);
    assert!(chassis.kinematics(&System::new(Vec3::ZERO)).is_none());
}

/// The same tilted, turning chassis in the ISO world and in a Y-up world
/// (positions, axes and motion re-expressed with `FromISO`) has the same
/// attitude, slope, rates and accelerations. `ChVehicle::GetRoll` and
/// `GetPitch` read the Cardan angles of the raw REF rotation, which in a
/// Y-up world holds the world rotation as well: `compiled_quirks` gives
/// that result, which the C++ table holds for world 1.
#[test]
fn y_up_world_gives_the_iso_attitude_and_motion() {
    let iso = WorldFrame::iso();
    let y_up = WorldFrame::y_up();
    let to_y = |v: Vec3| y_up.from_iso(v);
    // Yaw 0.7, pitch -0.2 (nose up), roll 0.15 (left side up): ZYX order.
    let attitude = Quat::from_axis_angle(Vec3::Z, 0.7)
        * Quat::from_axis_angle(Vec3::Y, -0.2)
        * Quat::from_axis_angle(Vec3::X, 0.15);
    let com = Frame::new(Vec3::new(0.4, 0.1, 0.3), Quat::IDENTITY);
    let p = Vec3::new(3., -2., 1.5);
    let a = ChassisKinematics::initialize(&iso, p, attitude, 6., com).unwrap();
    // C++ takes the initial rotation in the world frame: R^T A R.
    let wq = y_up.quaternion();
    let b = ChassisKinematics::initialize(&y_up, to_y(p), wq.conjugate() * attitude * wq, 6., com)
        .unwrap();
    let mut a = a;
    a.com.angular_velocity = Vec3::new(0.1, -0.05, 0.6);
    a.com.acceleration = Vec3::new(1.5, 4., -0.3);
    a.com.angular_acceleration = Vec3::new(0.2, 0.1, -0.4);
    let mut b = b;
    b.com.velocity = to_y(a.com.velocity);
    b.com.angular_velocity = to_y(a.com.angular_velocity);
    b.com.acceleration = to_y(a.com.acceleration);
    b.com.angular_acceleration = to_y(a.com.angular_acceleration);
    let near = |x: f64, y: f64, what: &str| assert!((x - y).abs() < 1e-14, "{what}: {x} vs {y}");
    let nearv =
        |x: Vec3, y: Vec3, what: &str| assert!((x - y).norm() < 1e-14, "{what}: {x:?} vs {y:?}");
    let (ra, pa, ya) = a.roll_pitch_yaw(&iso, false).unwrap();
    let (rb, pb, yb) = b.roll_pitch_yaw(&y_up, false).unwrap();
    near(ra, 0.15, "roll");
    near(pa, -0.2, "pitch");
    near(ya, 0.7, "yaw");
    near(rb, ra, "y-up roll");
    near(pb, pa, "y-up pitch");
    near(yb, ya, "y-up yaw");
    // The compiled angles agree in ISO and differ in Y-up.
    assert_eq!(a.roll_pitch_yaw(&iso, true), a.roll_pitch_yaw(&iso, false));
    let (rq, _, _) = b.roll_pitch_yaw(&y_up, true).unwrap();
    assert!((rq - rb).abs() > 1.);
    // Slope: a terrain tilted 0.1 rad about the ISO X axis.
    let normal = Quat::from_axis_angle(Vec3::X, 0.1).rotate(Vec3::Z);
    let (sa, ta) = a.roll_pitch_on(normal).unwrap();
    let (sb, tb) = b.roll_pitch_on(to_y(normal)).unwrap();
    near(sa, sb, "terrain roll");
    near(ta, tb, "terrain pitch");
    // Lateral acceleration and the other REF-frame quantities.
    for local in [Vec3::ZERO, Vec3::new(-2., 1., -0.5)] {
        nearv(
            a.point_acceleration(local),
            b.point_acceleration(local),
            "acceleration",
        );
        nearv(
            to_y(a.point_location(local)),
            b.point_location(local),
            "location",
        );
        nearv(
            to_y(a.point_velocity(local)),
            b.point_velocity(local),
            "velocity",
        );
    }
    nearv(a.rates(), b.rates(), "rates");
    near(a.turn_rate(&iso), b.turn_rate(&y_up), "turn rate");
    near(a.slip_angle(), b.slip_angle(), "slip angle");
    near(a.speed(), b.speed(), "speed");
    let (ga, gb) = (a.rotation(&iso), b.rotation(&y_up));
    nearv(to_y(ga.rotate(Vec3::X)), gb.rotate(Vec3::X), "GetRot axes");
}
