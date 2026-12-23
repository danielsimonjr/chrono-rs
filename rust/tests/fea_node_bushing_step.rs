//! Replay a cantilever of three Euler beams with a stiff node-node bushing of ChLoadsNodeXYZRot.h in a ChLoadContainer,
//! 50 steps of ChTimestepperEulerImplicitLinearized, from fea-node-bushing-step.csv
//! (src/tests/rust/fea-node-bushing-step.sh).
use chrono_rs::{
    beam::euler::{Load, Motion, Section, Shape},
    fea::node_load::NodeBushingLaw,
    math::{Frame, Quat, Vec3},
};

/// Largest errors per field: position (m), rotation (quaternion), velocity (m/s), angular velocity (rad/s), bushing
/// force (N) and torque (N m). The same beam without the bushing replays at 1e-13, 1e-13, 2e-12 and 1e-11
/// (euler_beam.rs). The bushing adds the forward-difference Jacobian of ChLoadCustomMultiple, whose columns carry the
/// rounding of Q divided by the step of 1e-8, against a rotational inertia of about 4e-5 kg m² per node. That noise
/// makes the results sensitive to the last bit of any input: a change of the tip force by one unit in the last place
/// changes the port's own results by up to the values below. The limits are about five times the measured errors
/// against the C++ table, which carries its own noise of the same size.
/// Without damping (cases 2 and 3) the velocity columns are exactly zero. Sensitivity 4.4e-12, 4.1e-11, 9.0e-10,
/// 4.4e-8, 6.0e-8, 8.0e-9; errors 3.4e-11, 1.7e-10, 3.8e-9, 1.4e-7, 1.7e-7, 1.4e-8; peaks 0.75 m, 1.7 m/s,
/// 16 rad/s, 2.9 N, 0.4 N m.
const UNDAMPED: [f64; 6] = [2e-10, 1e-9, 2e-8, 1e-6, 1e-6, 1e-7];
/// With damping (cases 0 and 1) the velocity columns carry the noise times dt instead of dt². Sensitivity 2.3e-10,
/// 2.9e-9, 7.5e-9, 1.9e-6, 5.3e-6, 1.2e-7; errors 8.5e-10, 4.7e-9, 2.7e-8, 4.7e-6, 5.5e-5, 2.7e-6.
const DAMPED: [f64; 6] = [5e-9, 3e-8, 2e-7, 3e-5, 3e-4, 2e-5];

/// The laws of the generator: spherical and mate, with damping (cases 0 and 1) and without (cases 2 and 3).
fn law(case: usize) -> NodeBushingLaw {
    let scale = if case < 2 { 1. } else { 0. };
    let (stiffness, damping) = (
        Vec3::new(1000., 2000., 3000.),
        Vec3::new(10., 20., 30.) * scale,
    );
    if case.is_multiple_of(2) {
        NodeBushingLaw::Spherical { stiffness, damping }
    } else {
        NodeBushingLaw::Mate {
            stiffness,
            damping,
            rotational_stiffness: Vec3::new(50., 60., 70.),
            rotational_damping: Vec3::new(1., 2., 3.) * scale,
        }
    }
}

fn beam(case: usize) -> Motion {
    let section = Section {
        shape: Shape::Circular { diameter: 0.035 },
        young: 2e7,
        shear: 8e6,
        density: 1000.,
        alpha: 0.,
        beta: 0.,
    };
    let mut beam = Motion::new(
        Vec3::ZERO,
        Vec3::new(0.75, 0., 0.),
        Vec3::Y,
        3,
        section,
        &[0],
    )
    .unwrap();
    let frame = Frame::new(
        Vec3::new(0.4, 0.05, -0.02),
        Quat::from_axis_angle(Vec3::new(1., 2., 3.).normalized(), 0.4),
    );
    assert_eq!(beam.add_node_bushing(1, 3, law(case), frame), Some(0));
    beam
}

fn values(beam: &Motion) -> Vec<(usize, f64)> {
    let mut v = Vec::new();
    for n in beam.nodes() {
        let q = n.rotation;
        for (field, x) in [(0, n.position), (2, n.velocity), (3, n.spin)] {
            if field == 2 {
                v.extend([q.w, q.x, q.y, q.z].map(|c| (1, c)));
            }
            v.extend([x.x, x.y, x.z].map(|c| (field, c)));
        }
    }
    let e = beam.node_bushing_response(0).unwrap();
    v.extend([e.force.x, e.force.y, e.force.z].map(|c| (4, c)));
    v.extend([e.torque.x, e.torque.y, e.torque.z].map(|c| (5, c)));
    v
}

fn replay(cases: [usize; 2], limits: [f64; 6]) -> [f64; 6] {
    let rows: Vec<Vec<f64>> = include_str!("fea-node-bushing-step.csv")
        .lines()
        .map(|l| l.split(',').map(|x| x.parse().unwrap()).collect())
        .collect();
    assert_eq!(rows.len(), 204);
    let mut worst = [0f64; 6];
    let tip = Load {
        force: Vec3::new(1., 2., -1.),
        torque: Vec3::new(0.2, -0.05, 0.125),
    };
    let mut loads = vec![Load::default(); 4];
    loads[3] = tip;
    for case in cases {
        let mut beam = beam(case);
        for step in 0..=50 {
            if step > 0 {
                beam.step(1. / 512., Vec3::new(0., 0., -9.81), &loads)
                    .unwrap();
            }
            let row = &rows[51 * case + step];
            assert_eq!(row.len(), 61);
            assert_eq!(row[..3], [case as f64, step as f64, beam.time()]);
            let actual = values(&beam);
            assert_eq!(actual.len(), 58);
            for (k, ((field, x), e)) in actual.into_iter().zip(&row[3..]).enumerate() {
                let error = (x - e).abs();
                worst[field] = worst[field].max(error);
                assert!(
                    error <= limits[field],
                    "case {case} step {step} column {}: {x} vs {e}",
                    k + 3
                );
            }
        }
    }
    worst
}

#[test]
fn replays_a_beam_with_an_undamped_stiff_node_bushing() {
    eprintln!("largest errors {:?}", replay([2, 3], UNDAMPED));
}

#[test]
fn replays_a_beam_with_a_damped_stiff_node_bushing() {
    eprintln!("largest errors {:?}", replay([0, 1], DAMPED));
}

#[test]
fn rejected_bushings_leave_the_motion_unchanged() {
    let mut beam = beam(0);
    let frame = Frame::IDENTITY;
    assert!(beam.add_node_bushing(2, 2, law(0), frame).is_none());
    assert!(beam.add_node_bushing(1, 4, law(0), frame).is_none());
    let bad = Frame {
        position: Vec3::ZERO,
        rotation: Quat::new(2., 0., 0., 0.),
    };
    assert!(beam.add_node_bushing(1, 2, law(0), bad).is_none());
    assert!(beam.node_bushing(1).is_none());
    // A rejected step keeps the states and the plastic history.
    let before = beam.nodes().to_vec();
    assert!(beam.step(f64::NAN, Vec3::ZERO, &[]).is_none());
    assert_eq!(beam.nodes().len(), before.len());
    for (n, m) in beam.nodes().iter().zip(&before) {
        assert_eq!((n.position, n.velocity), (m.position, m.velocity));
    }
}
