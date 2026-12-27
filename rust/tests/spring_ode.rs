//! Replays spring-ode.csv and spring-ode.txt (src/tests/rust/spring-ode.sh): 200 steps of two bodies between a ChLinkTSDA
//! with a force functor and an ODE of two states, twice, and the ChCheckpointASCII file of the second scene.
use chrono_rs::{
    links::{LinearOde, LinkTsda, TsdaOde, TsdaSample},
    math::{Quat, Vec3},
    physics::{Body, Error, Spring, System},
    timestepper::Type,
};
use std::sync::Arc;

/// Relative to max(1, |value|); 3.5e-13 measured.
const TOLERANCE: f64 = 3e-12;

fn rows() -> Vec<Vec<f64>> {
    let line = |l: &str| l.split(',').map(|v| v.parse().unwrap()).collect();
    include_str!("spring-ode.csv").lines().map(line).collect()
}

fn law(scene: usize) -> Arc<LinearOde> {
    let law = [
        LinearOde::new(
            vec![0.01, -0.02],
            vec![vec![-20., 5.], vec![3., -40.]],
            vec![[0.1, 0., 2., 0.5], [0., 0., -1., 4.]],
            vec![300., -150.],
            [0., 0., -400., -8.],
        ),
        LinearOde::new(
            vec![0., 0.05],
            vec![vec![-60., 0.], vec![10., -15.]],
            vec![[0., 0.3, 5., 1.], [0.2, -0.1, 0., 2.]],
            vec![-500., 200.],
            [2., 5., -900., -12.],
        ),
    ];
    Arc::new(law[scene].clone().unwrap())
}

fn link(law: Arc<LinearOde>) -> LinkTsda {
    let mut link = LinkTsda::new();
    link.register_force_functor(Some(law.clone()));
    assert!(link.register_ode(law));
    link
}

/// The bodies and the spring of a scene in the state of a row, without its ODE.
fn plain(scene: usize, row: &[f64]) -> System {
    let mut system = System::new(Vec3::new(0., 0., [-9.81, -1.5][scene]));
    for i in 0..2 {
        let v = &row[3 + 13 * i..];
        let mut body = Body::new(1.5 + i as f64, Vec3::ZERO).unwrap();
        body.inertia = Vec3::new(0.02, 0.03 + 0.01 * i as f64, 0.05);
        body.fixed = scene == 0 && i == 0;
        body.position = Vec3::new(v[0], v[1], v[2]);
        body.orientation = Quat::new(v[3], v[4], v[5], v[6]);
        body.velocity = Vec3::new(v[7], v[8], v[9]);
        let local = Vec3::new(v[10], v[11], v[12]);
        body.angular_velocity = body.orientation.rotate(local);
        system.add_body(body);
    }
    let spring = Spring {
        a: 0,
        b: 1,
        local_a: Vec3::new(0.05, 0.02, -0.04),
        local_b: Vec3::new(-0.03, 0.06, 0.1),
        rest_length: 0.9,
        stiffness: 0.,
        damping: 0.,
    };
    system.add_link(spring).unwrap();
    system
}

fn start(scene: usize) -> System {
    let mut system = plain(scene, &rows()[201 * scene]);
    system.set_spring_ode(0, link(law(scene))).unwrap();
    system
}

fn compare(system: &System, row: &[f64]) -> f64 {
    let mut own = vec![system.time()];
    for body in system.bodies() {
        let (p, q, v) = (body.position, body.orientation, body.velocity);
        let w = q.conjugate().rotate(body.angular_velocity);
        own.extend([
            p.x, p.y, p.z, q.w, q.x, q.y, q.z, v.x, v.y, v.z, w.x, w.y, w.z,
        ]);
    }
    own.extend(system.spring_states(0).unwrap());
    let s = system.spring_state(0).unwrap();
    own.extend([s.length, s.velocity, s.force]);
    assert_eq!(own.len(), row.len() - 2);
    let errors = own.iter().zip(&row[2..]);
    let worst = errors.fold(0_f64, |w, (a, b)| w.max((a - b).abs() / b.abs().max(1.)));
    assert!(
        worst <= TOLERANCE,
        "scene {} step {}: {worst:e}",
        row[0],
        row[1]
    );
    worst
}

#[test]
fn a_spring_with_an_ode_steps_like_chrono() {
    let rows = rows();
    assert_eq!(rows.len(), 402);
    let mut worst = 0_f64;
    for scene in 0..2 {
        let mut system = start(scene);
        for row in &rows[201 * scene..201 * (scene + 1)] {
            if row[1] != 0. {
                system.step(2e-3).unwrap();
            }
            worst = worst.max(compare(&system, row));
        }
    }
    println!("spring-ode: 402 states, largest error {worst:.1e}");
}

#[test]
fn the_text_checkpoint_holds_the_states() {
    let rows = rows();
    let mut system = start(1);
    system
        .load_checkpoint(include_str!("spring-ode.txt"))
        .unwrap();
    let mut worst = compare(&system, &rows[301]);
    let mut again = start(1);
    again
        .load_checkpoint(&system.save_checkpoint().unwrap())
        .unwrap();
    assert_eq!(again.spring_states(0), system.spring_states(0));
    for row in &rows[302..] {
        system.step(2e-3).unwrap();
        again.step(2e-3).unwrap();
        worst = worst.max(compare(&system, row));
        assert_eq!(again.bodies()[1].position, system.bodies()[1].position);
        assert_eq!(again.spring_states(0), system.spring_states(0));
    }
    // The accelerations of the states in the file of C++ and in that of the port.
    let numbers = |text: &str| -> Vec<f64> {
        text.split_whitespace()
            .filter_map(|w| w.parse().ok())
            .collect()
    };
    let mut own = start(1);
    for _ in 0..100 {
        own.step(2e-3).unwrap();
    }
    let (own, cpp) = (
        numbers(&own.save_checkpoint().unwrap()),
        numbers(include_str!("spring-ode.txt")),
    );
    // Time, two counts, 16 positions, 14 speeds, three counts and 14 accelerations, those of the states last.
    for i in 0..50 {
        assert!(
            (own[i] - cpp[i]).abs() <= TOLERANCE * cpp[i].abs().max(1.),
            "{i}"
        );
    }
    assert!(own.len() >= cpp.len());
    println!("spring-ode checkpoint: largest error {worst:.1e}");
    // Without the ODE the file has two states too many.
    let mut without = plain(1, &rows[201]);
    let before = without.bodies()[1].position;
    assert!(without
        .load_checkpoint(include_str!("spring-ode.txt"))
        .is_err());
    assert_eq!(without.bodies()[1].position, before);
}

#[test]
fn what_cannot_hold_the_states_refuses_them() {
    let mut system = start(1);
    assert!(system.checkpoint().is_none());
    assert_eq!(system.state_gather().unwrap_err(), Error::InvalidSpring);
    let state = plain(1, &rows()[201]).state_gather().unwrap();
    let place = system.bodies()[1].position;
    let mut moved = state.x.clone();
    moved[7] += 1.;
    let refused = system.state_scatter(&moved, &state.v, 0.);
    assert_eq!(refused.unwrap_err(), Error::InvalidSpring);
    assert_eq!(system.bodies()[1].position, place);
    for kind in [Type::Hht, Type::EulerImplicit, Type::RungeKutta, Type::Heun] {
        let mut other = system.clone();
        {
            other.set_timestepper_type(kind).unwrap();
            assert!(other.step(2e-3).is_err(), "{kind:?}");
            assert_eq!(other.spring_states(0), system.spring_states(0));
        }
    }
    // A failed step leaves the states.
    let before = system.spring_states(0).unwrap().to_vec();
    assert!(system.step(1e300).is_err());
    assert_eq!(system.spring_states(0).unwrap(), before);
    assert!(system.remove_spring(0));
    assert_eq!(system.spring_states(0), None);
    assert!(system.set_spring_ode(0, link(law(1))).is_err());
    system.step(2e-3).unwrap();
    assert!(system.checkpoint().is_some());
}

#[test]
fn bad_links_and_states_are_refused() {
    let mut system = plain(1, &rows()[201]);
    assert_eq!(system.spring_states(0), None);
    assert!(system.set_spring_states(0, &[]).is_err());
    let mut stiff = link(law(1));
    stiff.set_stiff(true);
    let mut disabled = link(law(1));
    disabled.set_disabled(true);
    let mut without = LinkTsda::new();
    assert!(without.register_states(vec![1.]));
    for bad in [stiff, disabled, without] {
        assert!(system.set_spring_ode(0, bad).is_err());
    }
    assert!(system.set_spring_ode(1, link(law(1))).is_err());
    assert_eq!(system.spring_states(0), None);
    system.set_spring_ode(0, link(law(1))).unwrap();
    for bad in [&[1.][..], &[1., f64::NAN], &[1., 2., 3.]] {
        assert!(system.set_spring_states(0, bad).is_err());
        assert_eq!(system.spring_states(0).unwrap(), [0., 0.05]);
    }
    system.set_spring_states(0, &[0.1, 0.2]).unwrap();
    assert_eq!(system.spring_states(0).unwrap(), [0.1, 0.2]);
    let one = |matrix, output| LinearOde::new(vec![0.], matrix, vec![[0.; 4]], output, [0.; 4]);
    assert!(one(vec![vec![1.]], vec![1.]).is_some());
    assert!(one(vec![vec![1., 2.]], vec![1.]).is_none());
    assert!(one(vec![vec![f64::NAN]], vec![1.]).is_none());
    assert!(one(vec![vec![1.]], vec![]).is_none());
    assert!(LinearOde::new(vec![], vec![], vec![], vec![], [0.; 4]).is_none());
    // The largest number of states, and one more.
    let size = |n: usize| {
        let matrix = vec![vec![0.; n]; n];
        LinearOde::new(vec![0.; n], matrix, vec![[0.; 4]; n], vec![0.; n], [0.; 4])
    };
    assert!(size(LinkTsda::MAX_STATES + 1).is_none());
    let largest = Arc::new(size(LinkTsda::MAX_STATES).unwrap());
    system.set_spring_ode(0, link(largest)).unwrap();
    assert_eq!(system.spring_states(0).unwrap().len(), 64);
    system.step(1e-3).unwrap();
}

#[test]
fn a_link_without_a_functor_keeps_its_linear_law() {
    // k = 50 N/m on a spring stretched to 1 m with an ODE that only decays.
    struct Decay;
    impl TsdaOde for Decay {
        fn initial_conditions(&self, _: &LinkTsda) -> Vec<f64> {
            vec![1.]
        }
        fn rhs(&self, s: &TsdaSample) -> Vec<f64> {
            vec![-2. * s.states[0]]
        }
    }
    let mut system = plain(1, &rows()[201]);
    let mut link = LinkTsda::new();
    assert!(link.set_spring_coefficient(50.) && link.register_ode(Arc::new(Decay)));
    system.set_spring_ode(0, link).unwrap();
    let s = system.spring_state(0).unwrap();
    assert!((s.force - 50. * (0.9 - s.length)).abs() < 1e-14);
    system.step(0.01).unwrap();
    assert!((system.spring_states(0).unwrap()[0] - 0.98).abs() < 1e-15);
}
