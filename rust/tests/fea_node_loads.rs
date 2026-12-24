//! Replay ChLoadsNodeXYZRot.h: one ComputeQ per row of fea-node-loads.csv (src/tests/rust/fea-node-loads.sh).
use chrono_rs::{
    beam::euler::State,
    fea::node_load::{node_load, node_state, NodeBushing, NodeBushingLaw, NodeForce, Partner},
    loads::{Matrix6, Modulation},
    math::{Frame, Quat, Vec3},
    physics::Body,
};

/// Closed-form evaluations of one call: a few roundings of quaternion products and the atan2 of the rotation vector.
const TOLERANCE: f64 = 1e-11;

fn v3(v: &[f64]) -> Vec3 {
    Vec3::new(v[0], v[1], v[2])
}

fn node(v: &[f64]) -> State {
    node_state(
        v3(v),
        Quat::new(v[3], v[4], v[5], v[6]),
        v3(&v[7..]),
        v3(&v[10..]),
    )
}

fn body(v: &[f64]) -> Body {
    let mut b = Body::new(1., v3(v)).unwrap();
    b.orientation = Quat::new(v[3], v[4], v[5], v[6]);
    b.velocity = v3(&v[7..]);
    b.angular_velocity = b.orientation.rotate(v3(&v[10..]));
    b
}

fn axis(angle: f64, a: Vec3) -> Quat {
    Quat::from_axis_angle(a.normalized(), angle)
}

fn generic() -> (Matrix6, Matrix6) {
    let k = std::array::from_fn(|i| {
        std::array::from_fn(|j| {
            if i == j {
                100. * (i + 1) as f64
            } else {
                3. * (i + 1) as f64 - 2. * (j + 1) as f64
            }
        })
    });
    let d = std::array::from_fn(|i| {
        std::array::from_fn(|j| {
            if i == j {
                i as f64 + 1.
            } else {
                0.1 * (i as f64 - j as f64)
            }
        })
    });
    (k, d)
}

/// The laws of cases 3 to 10 of the generator.
fn law(case: usize) -> NodeBushingLaw {
    let (k, d) = (Vec3::new(1000., 2000., 3000.), Vec3::new(10., 20., 30.));
    match (case - 3) % 4 {
        0 => NodeBushingLaw::Spherical {
            stiffness: k,
            damping: d,
        },
        1 => NodeBushingLaw::Plastic {
            stiffness: Vec3::new(100., 80., 60.),
            damping: Vec3::new(1., 2., 3.),
            yield_force: Vec3::new(3., 4., 5.),
        },
        2 => NodeBushingLaw::Mate {
            stiffness: k,
            damping: d,
            rotational_stiffness: Vec3::new(50., 60., 70.),
            rotational_damping: Vec3::new(1., 2., 3.),
        },
        _ => {
            let (stiffness, damping) = generic();
            NodeBushingLaw::Generic { stiffness, damping }
        }
    }
}

fn bushing(case: usize) -> NodeBushing {
    let application = Frame::new(Vec3::new(0.1, 0.2, -0.3), axis(0.4, Vec3::new(1., 2., 3.)));
    let a = node_state(
        Vec3::new(0.5, 0., 0.),
        axis(0.3, Vec3::Z),
        Vec3::ZERO,
        Vec3::ZERO,
    );
    let b = node_state(
        Vec3::new(-0.2, 0.1, 0.4),
        axis(-0.2, Vec3::X),
        Vec3::ZERO,
        Vec3::ZERO,
    );
    let b_body = body(&[
        -0.2,
        0.1,
        0.4,
        b.rotation.w,
        b.rotation.x,
        b.rotation.y,
        b.rotation.z,
        0.,
        0.,
        0.,
        0.,
        0.,
        0.,
    ]);
    let partner = if case < 7 {
        Partner::Node(&b)
    } else {
        Partner::Body(&b_body)
    };
    let mut bushing = NodeBushing::new(law(case), application, &a, partner).unwrap();
    if (case - 3) % 4 == 3 {
        let neutral = Frame::new(
            Vec3::new(0.01, -0.02, 0.03),
            axis(0.1, Vec3::new(0., 1., 1.)),
        );
        assert!(bushing.set_neutral(Vec3::new(1., -2., 3.), Vec3::new(-0.5, 0.25, 0.75), neutral));
    }
    bushing
}

/// A quaternion and its negative are one rotation; compare in the sign of the reference.
fn rotation(q: Quat, reference: &[f64]) -> [f64; 4] {
    let s =
        if q.w * reference[0] + q.x * reference[1] + q.y * reference[2] + q.z * reference[3] < 0. {
            -1.
        } else {
            1.
        };
    [s * q.w, s * q.x, s * q.y, s * q.z]
}

fn compare(case: usize, step: usize, actual: &[f64], expected: &[f64], worst: &mut f64) {
    assert_eq!(actual.len(), expected.len());
    for (i, (a, e)) in actual.iter().zip(expected).enumerate() {
        let error = (a - e).abs();
        *worst = worst.max(error);
        assert!(
            error <= TOLERANCE,
            "case {case} step {step} column {}: {a} vs {e}",
            i + 29
        );
    }
}

#[test]
fn replays_compiled_node_loads() {
    let lines: Vec<&str> = include_str!("fea-node-loads.csv").lines().collect();
    assert_eq!(lines.len(), 265);
    // ComputeQ(nullptr, nullptr) of ChLoadNodeXYZRotNodeXYZRot dereferences the null result of a cast to ChBody.
    assert_eq!(*lines.last().unwrap(), "-1,11");
    let mut worst = 0f64;
    let mut current: Option<(usize, NodeBushing)> = None;
    let mut force = NodeForce::new(Vec3::new(1., -2., 0.5));
    for line in &lines[..264] {
        let row: Vec<f64> = line.split(',').map(|x| x.parse().unwrap()).collect();
        assert_eq!(row.len(), 64);
        let (case, step, time) = (row[0] as usize, row[1] as usize, row[2]);
        let a = node(&row[3..]);
        let expected = &row[29..];
        let mut actual = vec![0.; 35];
        // The single-node cases print default (identity) absolute frames.
        actual[24] = 1.;
        actual[31] = 1.;
        match case {
            0 | 1 => {
                if case == 0 {
                    force.modulation = Modulation::Ramp {
                        intercept: 0.5,
                        slope: 2.,
                    };
                } else {
                    force = NodeForce::new(Vec3::new(-3., 0.25, 2.));
                    force.modulation = Modulation::Sine {
                        amplitude: 1.5,
                        frequency_hz: 0.8,
                        phase: 0.3,
                        shift: 0.25,
                    };
                }
                actual[..6].copy_from_slice(&force.generalized(&a, time).unwrap());
                let f = force.force(time).unwrap();
                actual[12..15].copy_from_slice(&[f.x, f.y, f.z]);
            }
            2 => {
                let (q, f, t) = node_load(&a, |n| {
                    (
                        n.position * -40. - n.velocity * 3.,
                        n.rotation.rotate(n.spin) * -2.5,
                    )
                })
                .unwrap();
                actual[..6].copy_from_slice(&q);
                actual[12..18].copy_from_slice(&[f.x, f.y, f.z, t.x, t.y, t.z]);
            }
            _ => {
                if current.as_ref().is_none_or(|(c, _)| *c != case) {
                    current = Some((case, bushing(case)));
                }
                let b = &mut current.as_mut().unwrap().1;
                let (b_node, b_body) = (node(&row[16..]), body(&row[16..]));
                let partner = if case < 7 {
                    Partner::Node(&b_node)
                } else {
                    Partner::Body(&b_body)
                };
                let e = b.evaluate(&a, partner).unwrap();
                let p = b.plastic_deformation();
                actual[..12].copy_from_slice(&e.q);
                for (k, x) in [e.force, e.torque, p, e.frame_a.position]
                    .into_iter()
                    .enumerate()
                {
                    actual[12 + 3 * k..15 + 3 * k].copy_from_slice(&[x.x, x.y, x.z]);
                }
                actual[24..28].copy_from_slice(&rotation(e.frame_a.rotation, &expected[24..28]));
                let x = e.frame_b.position;
                actual[28..31].copy_from_slice(&[x.x, x.y, x.z]);
                actual[31..35].copy_from_slice(&rotation(e.frame_b.rotation, &expected[31..35]));
            }
        }
        compare(case, step, &actual, expected, &mut worst);
    }
    eprintln!("largest error {worst:e}");
}

#[test]
fn plastic_history_moves_only_on_evaluate() {
    let mut b = bushing(4);
    let a = node_state(
        Vec3::new(0.9, 0., 0.),
        axis(0.3, Vec3::Z),
        Vec3::ZERO,
        Vec3::ZERO,
    );
    let n = node_state(
        Vec3::new(-0.2, 0.1, 0.4),
        axis(-0.2, Vec3::X),
        Vec3::ZERO,
        Vec3::ZERO,
    );
    let before = b.response(&a, Partner::Node(&n)).unwrap();
    assert_eq!(b.plastic_deformation(), Vec3::ZERO);
    let after = b.evaluate(&a, Partner::Node(&n)).unwrap();
    assert_eq!(before, after);
    assert_ne!(b.plastic_deformation(), Vec3::ZERO);
}

/// The accessors of the bushing classes: GetStiffness .. GetDampingMatrix through `NodeBushingLaw::matrices`,
/// the setters through `set_law`, the application frames, the neutral wrench and displacement of the generic law,
/// SupportsCheckpoint and Clone.
#[test]
fn bushing_accessors_read_back_and_act() {
    let still = |p: Vec3| node_state(p, Quat::IDENTITY, Vec3::ZERO, Vec3::ZERO);
    let (a0, b) = (still(Vec3::ZERO), still(Vec3::ZERO));
    let law = NodeBushingLaw::Spherical {
        stiffness: Vec3::new(1., 2., 3.),
        damping: Vec3::ZERO,
    };
    let mut bushing = NodeBushing::new(law, Frame::IDENTITY, &a0, Partner::Node(&b)).unwrap();
    assert!(bushing.supports_checkpoint() && NodeForce::new(Vec3::X).supports_checkpoint());
    let (k, d, y) = bushing.law().matrices();
    assert_eq!(
        (k[0][0], k[1][1], k[2][2], k[3][3], d[0][0], y),
        (1., 2., 3., 0., 0., None)
    );
    let a = still(Vec3::new(0.5, -0.25, 0.125));
    let before = bushing.response(&a, Partner::Node(&b)).unwrap().force;
    let doubled = NodeBushingLaw::Spherical {
        stiffness: Vec3::new(2., 4., 6.),
        damping: Vec3::ZERO,
    };
    assert!(bushing.set_law(doubled));
    assert_eq!(bushing.law(), doubled);
    assert_eq!(
        bushing.response(&a, Partner::Node(&b)).unwrap().force,
        before * 2.
    );
    let copy = bushing.clone();
    assert_eq!(copy, bushing);

    assert_eq!(
        bushing.application_frames(),
        (Frame::IDENTITY, Frame::IDENTITY)
    );
    let shifted = Frame {
        position: Vec3::new(0., 0.1, 0.),
        rotation: Quat::IDENTITY,
    };
    assert!(bushing.set_application_frames(shifted, Frame::IDENTITY));
    assert_eq!(bushing.application_frames(), (shifted, Frame::IDENTITY));
    let e = bushing.response(&a, Partner::Node(&b)).unwrap();
    assert_eq!(e.frame_a.position, a.position + shifted.position);

    // The neutral wrench belongs to the generic law only.
    assert!(!bushing.set_neutral(Vec3::X, Vec3::ZERO, Frame::IDENTITY));
    let generic = NodeBushingLaw::Generic {
        stiffness: [[0.; 6]; 6],
        damping: [[0.; 6]; 6],
    };
    let mut g = NodeBushing::new(generic, Frame::IDENTITY, &a0, Partner::Node(&b)).unwrap();
    assert!(g.set_neutral(Vec3::new(1., 2., 3.), Vec3::new(-1., 0., 0.5), shifted));
    assert_eq!(
        g.neutral(),
        (Vec3::new(1., 2., 3.), Vec3::new(-1., 0., 0.5), shifted)
    );
    // With zero matrices the wrench is minus the neutral wrench.
    let r = g.response(&a, Partner::Node(&b)).unwrap();
    assert_eq!(r.force, -Vec3::new(1., 2., 3.));
    assert_eq!(g.plastic_deformation(), Vec3::ZERO);
}
