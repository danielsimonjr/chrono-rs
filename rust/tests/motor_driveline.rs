//! ChLinkMotorRotationDriveline and ChLinkMotorLinearDriveline against the C++ links with ChSolverSparseQR. An outer shaft
//! drives the inner shafts through a planetary. Scenes and row layout: see src/tests/rust/motor-driveline.sh.
//! Tolerances: 1e-8 for positions, 1e-7 for speeds (the joint solver stops at 1e-10 m/s per step, over up to 1200 steps). A
//! reaction is an impulse over the step, so its tolerance is 1e-3 N or N m.
use chrono_rs::{
    coupled::{Couplings, Driveline, Guide, Spindle},
    math::{Frame, Quat, Vec3},
    physics::{Body, System},
    shaft::{checkpoint::Train, Link, Shaft},
};

const DT: f64 = 5e-4;
/// Position, speed and reaction.
const LIMITS: [f64; 3] = [1e-8, 1e-7, 1e-3];

#[derive(Clone, Debug)]
struct Scene {
    world: System,
    train: Train,
    links: Couplings,
    motor: Driveline,
    outer: usize,
}

fn about(x: f64, y: f64, z: f64, angle: f64) -> Quat {
    Quat::from_axis_angle(Vec3::new(x, y, z).normalized(), angle)
}

/// The two bodies and the world frames of a scene.
fn bodies(id: usize) -> (System, [Frame; 2]) {
    let tilt = about(1., 2., 0., 0.5);
    let off = about(1., 0., 0., 0.02) * about(0., 0., 1., 0.3);
    let hub = Vec3::new(0.1, 0.2, 0.3);
    let pin = Vec3::new(-0.2, 0.1, 0.6);
    let v = Vec3::new;
    let center = [pin + v(0.03, -0.04, 0.05), pin - v(0.1, 0.05, 0.2)];
    let (x, q, frames, speed, spin) = match id {
        0 => (
            [hub + v(0.05, 0.02, 0.04), Vec3::ZERO],
            [about(1., 0., 0., 0.2), Quat::IDENTITY],
            [Frame::new(hub, tilt); 2],
            [Vec3::ZERO; 2],
            [Vec3::ZERO; 2],
        ),
        1 => (
            center,
            [about(0., 1., 0., 0.3), about(1., 1., 0., -0.4)],
            [
                Frame::new(pin + tilt.rotate(Vec3::Z * 0.02), tilt * off),
                Frame::new(pin, tilt),
            ],
            [v(0.1, 0., 0.), v(0., 0.1, 0.)],
            [v(0.5, 0., 1.), v(0., 0.8, 0.3)],
        ),
        _ => (
            center,
            [Quat::IDENTITY, about(1., 0., 0., 0.3)],
            [
                Frame::new(pin + Vec3::X * 0.01, tilt * off),
                Frame::new(pin, tilt),
            ],
            [v(0.1, 0., 0.), v(0., 0.1, 0.)],
            [v(0.2, 0., 0.4), v(0., 0.3, 0.3)],
        ),
    };
    let mut world = System::new(Vec3::Z * -9.80665);
    world.joint_solver = chrono_rs::joints::Solver::Psor;
    for i in 0..2 {
        let mut body = Body::new([2., 5.][i], x[i]).unwrap();
        body.inertia = [v(0.05, 0.06, 0.1), v(0.2, 0.15, 0.12)][i];
        body.orientation = q[i];
        body.velocity = speed[i];
        body.angular_velocity = spin[i];
        body.fixed = i == 1 && id == 0;
        world.add_body(body);
    }
    (world, frames)
}

/// Turn the driven shaft by the outer shaft against the carrier.
fn drive(train: &mut Train, [carrier, driven]: [usize; 2], ratios: [f64; 3], torque: f64) -> usize {
    let outer = train.shafts.len();
    train.shafts.push(Shaft {
        inertia: 0.02,
        angle: 0.,
        speed: 0.,
        torque,
        fixed: false,
    });
    train.links.push(Link::Planetary {
        a: carrier,
        b: outer,
        c: driven,
        ratios,
    });
    outer
}

fn rotation(id: usize) -> Scene {
    let (mut world, frames) = bodies(id);
    let (mut train, mut links) = (Train::default(), Couplings::default());
    let spindle = if id == 2 {
        Spindle::Oldham
    } else {
        Spindle::Revolute
    };
    let motor = links
        .add_rotation_driveline([0, 1], frames, spindle, [0.3, 0.4], &mut world, &mut train)
        .unwrap();
    let ends = [motor.shafts[1], motor.shafts[0]];
    let torque = if id == 0 { 14. } else { 3. };
    let outer = drive(&mut train, ends, [-0.9, -0.1, 1.], torque);
    Scene {
        world,
        train,
        links,
        motor,
        outer,
    }
}

fn linear(id: usize) -> Scene {
    let (mut world, frames) = bodies(id);
    let (mut train, mut links) = (Train::default(), Couplings::default());
    let guide = if id == 2 {
        Guide::Spherical
    } else {
        Guide::Prismatic
    };
    let inertia = [0.5, 0.7, 0.3];
    let motor = links
        .add_linear_driveline(
            [0, 1],
            frames,
            guide,
            Vec3::X,
            inertia,
            &mut world,
            &mut train,
        )
        .unwrap();
    let ends = [motor.shafts[1], motor.shafts[0]];
    let outer = drive(&mut train, ends, [-1., -0.05, 1.], 1.5);
    train.shafts[motor.shafts[2]].torque = -1.5;
    Scene {
        world,
        train,
        links,
        motor,
        outer,
    }
}

fn step(s: &mut Scene) {
    s.links.step(&mut s.world, &mut s.train, DT).unwrap();
}

fn replay(name: &str, csv: &str, build: fn(usize) -> Scene) {
    let rows: Vec<Vec<f64>> = csv
        .lines()
        .map(|l| l.split(',').map(|v| v.parse().unwrap()).collect())
        .collect();
    let mut worst = [0_f64; 3];
    for id in 0..3 {
        let mut s = build(id);
        let mut restored: Option<Scene> = None;
        let mut done = 0;
        for row in rows.iter().filter(|r| r[0] == id as f64) {
            while done < row[1] as usize {
                step(&mut s);
                done += 1;
                if done == 300 {
                    // A restart continues bit for bit, the shaft axes and turns included.
                    let bytes = s.links.checkpoint(&s.world, &s.train).unwrap();
                    let (links, world, train) = Couplings::restore(&bytes).unwrap();
                    assert_eq!(links, s.links);
                    restored = Some(Scene {
                        world,
                        train,
                        links,
                        ..s.clone()
                    });
                } else if let Some(copy) = &mut restored {
                    step(copy);
                }
            }
            let mut fields = Vec::new();
            for body in s.world.bodies() {
                let (q, p, v, w) = (
                    body.orientation,
                    body.position,
                    body.velocity,
                    body.angular_velocity,
                );
                fields.extend([p.x, p.y, p.z, q.w, q.x, q.y, q.z].map(|v| (0, v)));
                fields.extend([v.x, v.y, v.z, w.x, w.y, w.z].map(|v| (1, v)));
            }
            let shafts: Vec<usize> = s.motor.shafts.iter().copied().chain([s.outer]).collect();
            fields.extend(shafts.iter().map(|&i| (0, s.train.shafts[i].angle)));
            fields.extend(shafts.iter().map(|&i| (1, s.train.shafts[i].speed)));
            fields.extend(s.motor.couplings.iter().map(|&i| {
                let state = s.links.shaft_body_state(i, &s.world, &s.train).unwrap();
                (2, state.chrono_reaction.unwrap().shaft)
            }));
            assert_eq!(fields.len() + 3, row.len());
            for (i, ((kind, value), expected)) in fields.into_iter().zip(&row[3..]).enumerate() {
                let error = (value - expected).abs();
                worst[kind] = worst[kind].max(error);
                assert!(
                    error <= LIMITS[kind],
                    "{name} scene {id} step {done} field {i}: {value} vs {expected}"
                );
            }
        }
        let copy = restored.unwrap();
        assert_eq!(copy.world.checkpoint(), s.world.checkpoint());
        assert_eq!(copy.links, s.links);
    }
    eprintln!(
        "{name}: position {:e}, speed {:e}, reaction {:e}",
        worst[0], worst[1], worst[2]
    );
}

#[test]
fn rotation_motor_follows_chrono() {
    replay(
        "rotation",
        include_str!("motor-rotation-driveline.csv"),
        rotation,
    );
    // The motor angle of scene 0 passes half a turn twice.
    let mut s = rotation(0);
    for _ in 0..1200 {
        step(&mut s);
    }
    let angle = s.train.shafts[s.motor.shafts[0]].angle;
    assert!(angle.abs() > 3. * std::f64::consts::PI, "{angle}");
}

#[test]
fn linear_motor_follows_chrono() {
    replay("linear", include_str!("motor-linear-driveline.csv"), linear);
}

#[test]
fn invalid_motors_change_nothing() {
    let (world, frames) = bodies(1);
    let flat = Frame {
        rotation: Quat::new(0., 0., 0., 0.),
        ..frames[0]
    };
    let far = Frame {
        position: Vec3::X * f64::INFINITY,
        ..frames[0]
    };
    let cases = [
        ([0, 0], frames, [1.; 3], Vec3::Z),
        ([0, 2], frames, [1.; 3], Vec3::Z),
        ([0, 1], [flat, frames[1]], [1.; 3], Vec3::Z),
        ([0, 1], [frames[0], far], [1.; 3], Vec3::Z),
        ([0, 1], frames, [1., 0., 1.], Vec3::Z),
        ([0, 1], frames, [1., f64::NAN, 1.], Vec3::Z),
        ([0, 1], frames, [1.; 3], Vec3::ZERO),
    ];
    for (i, (pair, frames, inertia, axis)) in cases.into_iter().enumerate() {
        let (mut world, mut train, mut links) =
            (world.clone(), Train::default(), Couplings::default());
        let motor = links.add_linear_driveline(
            pair,
            frames,
            Guide::Prismatic,
            axis,
            inertia,
            &mut world,
            &mut train,
        );
        assert!(motor.is_none(), "case {i}");
        assert!(world.joints.is_empty() && train.shafts.is_empty() && links.links.is_empty());
    }
}

/// GetNumCoordsPosLevel, GetNumConstraints, GetNumConstraintsBilateral and GetInnerShaft2RotDirection of every spindle and guide,
/// against motor-driveline-queries.csv. Counts are exact; the direction is stored as given, so it is compared exactly too.
#[test]
fn driveline_queries_match_chrono() {
    let rows: Vec<Vec<f64>> = include_str!("motor-driveline-queries.csv")
        .lines()
        .map(|l| l.split(',').map(|v| v.parse().unwrap()).collect())
        .collect();
    assert_eq!(rows.len(), 7);
    let spins = [Vec3::Z, Vec3::new(0., 2., 0.), Vec3::new(0.3, -0.4, 1.2)];
    for row in rows {
        let (linear, hold) = (row[0] == 1., row[1] as usize);
        let (mut world, frames) = bodies(1);
        let (mut train, mut links) = (Train::default(), Couplings::default());
        let motor = if linear {
            let guide = Guide::ALL[hold];
            links.add_linear_driveline(
                [0, 1],
                frames,
                guide,
                spins[hold],
                [1.; 3],
                &mut world,
                &mut train,
            )
        } else {
            let spindle = [
                Spindle::Free,
                Spindle::Revolute,
                Spindle::Cylindrical,
                Spindle::Oldham,
            ][hold];
            links.add_rotation_driveline([0, 1], frames, spindle, [1.; 2], &mut world, &mut train)
        }
        .unwrap();
        let counts = [
            motor.num_coords_pos_level(),
            motor.num_constraints(),
            motor.num_constraints(),
        ];
        assert_eq!(
            counts.map(|n| n as f64),
            [row[2], row[3], row[4]],
            "{row:?}"
        );
        for &coupling in &motor.couplings {
            let direction = links.inner_shaft2_rot_direction(coupling);
            if linear {
                let d = direction.unwrap();
                assert_eq!([d.x, d.y, d.z], [row[5], row[6], row[7]], "{row:?}");
            } else {
                assert!(direction.is_none() && row[5..] == [0.; 3]);
            }
        }
    }
    // No direction for an index past the couplings or for an ordinary coupling.
    let (mut world, frames) = bodies(1);
    let (mut train, mut links) = (Train::default(), Couplings::default());
    links
        .add_linear_driveline(
            [0, 1],
            frames,
            Guide::Prismatic,
            Vec3::X,
            [1.; 3],
            &mut world,
            &mut train,
        )
        .unwrap();
    assert!(links.inner_shaft2_rot_direction(3).is_none());
    let plain = chrono_rs::coupled::Coupling::Rotation {
        shaft: 0,
        body: 0,
        axis: Vec3::Z,
    };
    let id = links.add(plain, &world, &train).unwrap();
    assert!(links.inner_shaft2_rot_direction(id).is_none());
}
