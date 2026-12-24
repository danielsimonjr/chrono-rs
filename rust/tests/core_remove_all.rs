//! ChSystem::RemoveAllLinks and RemoveAllBodies during a simulation, replayed against `core-remove-all.csv`
//! (src/tests/rust/core-remove-all.sh): a rod pendulum and a body on a ChLinkTSDA lose their links, then the bodies,
//! then a new body falls. Columns: step, time, GetNumBodies, GetNumLinks, position and velocity of two bodies.
use chrono_rs::{
    joints::{Joint, Mode},
    math::Vec3,
    physics::{Body, Spring, System},
};

/// Absolute tolerance, declared before the comparison: ten steps of a rod pendulum under the PSOR solver, then free
/// flight; the counts must match exactly.
const TOLERANCE: f64 = 1e-12;
const DT: f64 = 0.01;

fn body(mass: f64, position: Vec3) -> Body {
    let mut body = Body::new(mass, position).unwrap();
    body.inertia = Vec3::new(0.02, 0.02, 0.02);
    body
}

fn scene() -> System {
    let mut sys = System::new(Vec3::new(0., 0., -9.81));
    let mut ground = body(1., Vec3::ZERO);
    ground.fixed = true;
    sys.add_body(ground);
    sys.add_body(body(1., Vec3::X));
    sys.add_body(body(1., Vec3::Y));
    sys.joints.push(Joint::DistanceAt {
        a: 0,
        b: 1,
        local_a: Vec3::ZERO,
        local_b: Vec3::ZERO,
        length: 1.,
        mode: Mode::Rod,
    });
    sys.add_link(Spring {
        a: 0,
        b: 2,
        local_a: Vec3::new(0., 1., 1.),
        local_b: Vec3::ZERO,
        rest_length: 0.5,
        stiffness: 50.,
        damping: 1.,
    })
    .unwrap();
    sys
}

fn state(sys: &System, id: Option<usize>) -> [f64; 6] {
    id.and_then(|i| sys.body(i)).map_or([0.; 6], |b| {
        let (p, v) = (b.position, b.velocity);
        [p.x, p.y, p.z, v.x, v.y, v.z]
    })
}

#[test]
fn remove_all_replays_compiled_system() {
    let rows: Vec<Vec<f64>> = include_str!("core-remove-all.csv")
        .lines()
        .map(|l| l.split(',').map(|v| v.parse().unwrap()).collect())
        .collect();
    assert_eq!(rows.len(), 30);
    let mut sys = scene();
    let (mut first, mut second) = (Some(1), Some(2));
    let mut peak = 0f64;
    for row in &rows {
        let step = row[0] as usize;
        match step {
            11 => assert!(sys.remove_all_links()),
            21 => {
                assert!(sys.remove_all_bodies());
                (first, second) = (None, None);
            }
            22 => {
                let mut added = body(2., Vec3::new(0., 0., 2.));
                added.velocity = Vec3::X;
                first = Some(sys.add_body(added));
            }
            _ => {}
        }
        sys.step(DT).unwrap();
        assert_eq!(sys.body_counts().total() as f64, row[2], "step {step}");
        assert_eq!(sys.link_count() as f64, row[3], "step {step}");
        let got = [
            vec![sys.time()],
            state(&sys, first).to_vec(),
            state(&sys, second).to_vec(),
        ]
        .concat();
        let expected = [&row[1..2], &row[4..]].concat();
        for (g, e) in got.iter().zip(&expected) {
            peak = peak.max((g - e).abs());
            assert!(
                (g - e).abs() <= TOLERANCE,
                "step {step}: {got:?} vs {expected:?}"
            );
        }
    }
    println!("largest error {peak:e}");
}

#[test]
fn refused_removals_change_nothing() {
    // A link still uses bodies 1 and 2: RemoveAllBodies is refused and nothing is removed.
    let mut sys = scene();
    let before = format!("{:?}", sys.bodies());
    assert!(!sys.remove_all_bodies());
    assert_eq!(format!("{:?}", sys.bodies()), before);
    assert_eq!(sys.body_counts().total(), 3);
    // Without links the bodies go, and a second call has nothing to remove.
    assert!(sys.remove_all_links());
    assert_eq!(sys.link_count(), 0);
    assert!(sys.remove_all_links());
    assert!(sys.remove_all_bodies());
    assert_eq!(sys.body_counts().total(), 0);
    assert!((0..3).all(|i| sys.body(i).is_none() && sys.bodies()[i].is_removed()));
    assert!(sys.remove_all_bodies());
    // New bodies take new indices.
    assert_eq!(sys.add_body(Body::new(1., Vec3::ZERO).unwrap()), 3);
}

#[test]
fn clear_keeps_the_timestepper_name_and_threads() {
    use chrono_rs::timestepper::{TimestepperKind, Type};
    // ChSystem::Clear (ChSystem.cpp:166) empties the assembly only: the timestepper object with its settings, the
    // name and the thread counts stay.
    let mut sys = scene();
    sys.set_timestepper_type(Type::Hht).unwrap();
    let mut stepper = *sys.implicit_stepper().unwrap();
    stepper.controls.max_iterations = 7;
    sys.set_implicit_stepper(TimestepperKind::Hht { alpha: -0.3 }, stepper.controls)
        .unwrap();
    assert!(sys.set_name("world"));
    sys.set_num_threads(3, 2, 5);
    let kept = *sys.implicit_stepper().unwrap();
    sys.clear();
    assert_eq!(sys.timestepper_type(), Type::Hht);
    assert_eq!(sys.implicit_stepper(), Some(&kept));
    assert_eq!(sys.name(), "world");
    assert_eq!(
        [
            sys.num_threads_chrono(),
            sys.num_threads_collision(),
            sys.num_threads_eigen()
        ],
        [3, 2, 5]
    );
    // A body added after Clear falls under the kept HHT type.
    sys.add_body(body(1., Vec3::ZERO));
    sys.step(DT).unwrap();
    assert!(sys.bodies()[0].velocity.z < 0.);
}
