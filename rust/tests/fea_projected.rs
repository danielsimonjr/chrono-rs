//! Node-to-node links against src/tests/rust/fea-projected.sh.
use chrono_rs::{
    fea::{Error, ExplicitMethod, Mesh, Projection},
    math::Vec3,
    solver::ChronoPsor,
};

const DT: f64 = 1. / 128.;
const LOAD: Vec3 = Vec3::new(1., 2., -0.5);
const METHODS: [ExplicitMethod; 4] = [
    ExplicitMethod::SemiImplicit,
    ExplicitMethod::Euler,
    ExplicitMethod::Heun,
    ExplicitMethod::RungeKutta,
];

fn projection() -> Projection {
    Projection {
        stabilization: 0.75,
        max_recovery_speed: 1. / 256.,
        solver: ChronoPsor {
            max_iterations: 4,
            ..ChronoPsor::default()
        },
    }
}

fn bars() -> Mesh {
    let mut mesh = Mesh::new(Vec3::ZERO);
    for x in [0., 1., 1., 2.] {
        mesh.add_node(Vec3::X * x, x == 0.).unwrap();
    }
    mesh.add_bar(0, 1, 0.25, 16., 400., 1. / 64.).unwrap();
    mesh.add_bar(2, 3, 0.25, 32., 400., 1. / 64.).unwrap();
    mesh.set_load(2, LOAD).unwrap();
    mesh
}

fn same_state(a: &Mesh, b: &Mesh) {
    assert_eq!(a.time(), b.time());
    let mut id = 0;
    while let Some(left) = a.node(id) {
        let right = b.node(id).unwrap();
        assert_eq!(left.position, right.position);
        assert_eq!(left.velocity, right.velocity);
        assert_eq!(left.load, right.load);
        assert_eq!(left.mass, right.mass);
        assert_eq!(left.fixed, right.fixed);
        assert_eq!(left.reference, right.reference);
        id += 1;
    }
    assert!(b.node(id).is_none());
}

#[test]
fn projected_bar_states_and_reactions_match_chrono() {
    let mut lines = include_str!("fea-projected.csv").lines();
    let settings = projection();
    for (index, method) in METHODS.into_iter().enumerate() {
        let mut mesh = bars();
        let mut clamped = 0;
        for step in 1..=128 {
            let row: Vec<f64> = lines
                .next()
                .unwrap()
                .split(',')
                .map(|v| v.parse().unwrap())
                .collect();
            assert_eq!(row.len(), 24);
            assert_eq!(row[..3], [index as f64, step as f64, step as f64 * DT]);
            let mut trial = mesh.clone();
            trial.step_with(DT, method).unwrap();
            let forces = mesh
                .step_projected(DT, method, &[[1, 2]], settings)
                .unwrap();
            assert_eq!(forces.len(), 1);
            assert_eq!(mesh.time(), row[2]);
            let fixed = mesh.node(0).unwrap();
            assert_eq!((fixed.position, fixed.velocity), (Vec3::ZERO, Vec3::ZERO));
            assert_eq!(mesh.node(2).unwrap().load, LOAD);

            let compare = |column: usize, v: Vec3, tolerance: f64| {
                for (i, actual) in [v.x, v.y, v.z].into_iter().enumerate() {
                    let expected = row[column + i];
                    assert!(
                        (actual - expected).abs() < tolerance,
                        "{method:?}, step {step}, field {}, {actual} vs {expected}",
                        column + i
                    );
                }
            };
            compare(21, forces[0], 1e-12);
            for (id, force) in [(1, forces[0]), (2, -forces[0]), (3, Vec3::ZERO)] {
                let node = mesh.node(id).unwrap();
                compare(3 + 6 * (id - 1), node.position, 1e-12);
                compare(6 + 6 * (id - 1), node.velocity, 1e-12);
                // Projection corrects the explicit endpoint by the change in
                // velocity times dt. Its reported reaction is a force.
                let free = trial.node(id).unwrap();
                let dv = node.velocity - free.velocity;
                assert!((dv * node.mass - force * DT).norm() < 1e-13);
                assert!((node.position - free.position - dv * DT).norm() < 1e-13);
            }
            let correction = (trial.node(2).unwrap().position - trial.node(1).unwrap().position)
                * (settings.stabilization / DT);
            let limit = settings.max_recovery_speed;
            let relative = mesh.node(1).unwrap().velocity - mesh.node(2).unwrap().velocity;
            let target = [correction.x, correction.y, correction.z];
            clamped += usize::from(target.iter().any(|v| v.abs() >= limit));
            for (v, desired) in [relative.x, relative.y, relative.z].into_iter().zip(target) {
                assert!((v - desired.clamp(-limit, limit)).abs() < 1e-13);
            }
        }
        assert_eq!(clamped, [122, 120, 85, 85][index]);
    }
    assert!(lines.next().is_none());
}

#[test]
fn fixed_link_clamps_each_component_and_reports_force_on_first_node() {
    let mut mesh = Mesh::default();
    let tip = Vec3::new(1., -2., 1. / 32.);
    mesh.add_node(Vec3::ZERO, true).unwrap();
    mesh.add_node(tip, false).unwrap();
    mesh.add_node(tip - Vec3::X, true).unwrap();
    mesh.add_bar(1, 2, 1., 2., 1., 0.).unwrap();
    let settings = Projection {
        stabilization: 0.5,
        max_recovery_speed: 0.125,
        ..projection()
    };
    let mut reversed = mesh.clone();
    let method = ExplicitMethod::Euler;
    let v = Vec3::new(-0.125, 0.125, -1. / 32.);
    assert_eq!(
        mesh.step_projected(0.5, method, &[[1, 0]], settings)
            .unwrap(),
        [v * 2.]
    );
    assert_eq!(
        reversed
            .step_projected(0.5, method, &[[0, 1]], settings)
            .unwrap(),
        [-v * 2.]
    );
    same_state(&mesh, &reversed);
    assert_eq!(mesh.node(0).unwrap().position, Vec3::ZERO);
    assert_eq!(mesh.node(1).unwrap().position, tip + v * 0.5);
    assert_eq!(mesh.node(1).unwrap().velocity, v);
}

#[test]
fn repeated_links_share_velocity_in_input_order() {
    let mut mesh = Mesh::default();
    mesh.add_node(Vec3::ZERO, true).unwrap();
    for id in 1..=3 {
        mesh.add_node(Vec3::X, false).unwrap();
        mesh.add_bar(0, id, 1., 2., 1., 0.).unwrap();
    }
    mesh.set_load(1, Vec3::X * 4.).unwrap();
    let mut settings = projection();
    settings.solver.max_iterations = 1;
    // One PSOR sweep averages the unit-mass pairs successively, starting
    // with velocities (1/2, 0, 0) along X.
    let links = [[1, 2], [2, 3], [1, 2]];
    let forces = mesh
        .step_projected(0.125, ExplicitMethod::Euler, &links, settings)
        .unwrap();
    assert_eq!(forces, [-2., -1., -0.5].map(|x| Vec3::X * x));
    for (id, vx) in [(1, 0.1875), (2, 0.1875), (3, 0.125)] {
        assert_eq!(mesh.node(id).unwrap().velocity, Vec3::X * vx);
    }
}

#[test]
fn collapse_during_projection_discards_the_explicit_trial() {
    let mut mesh = Mesh::default();
    mesh.add_node(Vec3::ZERO, true).unwrap();
    mesh.add_node(Vec3::X, false).unwrap();
    mesh.add_bar(0, 1, 1., 2., 1., 0.).unwrap();
    let settings = Projection {
        stabilization: 1.,
        max_recovery_speed: 2.,
        ..projection()
    };
    let before = mesh.clone();
    for method in METHODS {
        assert_eq!(
            mesh.step_projected(1., method, &[[1, 0]], settings),
            Err(Error::DegenerateBar)
        );
        same_state(&mesh, &before);
    }
    assert_eq!(Projection::default().max_recovery_speed, 0.);
    let mut control = before;
    let forces = mesh
        .step_projected(1., ExplicitMethod::Euler, &[[1, 0]], Projection::default())
        .unwrap();
    assert_eq!(forces, [Vec3::ZERO]);
    control.step_with(1., ExplicitMethod::Euler).unwrap();
    same_state(&mesh, &control);
}

#[test]
fn empty_links_preserve_the_unconstrained_trajectory() {
    let mut projected = bars();
    let mut control = projected.clone();
    for method in METHODS {
        let forces = projected
            .step_projected(DT, method, &[], projection())
            .unwrap();
        assert!(forces.is_empty());
        control.step_with(DT, method).unwrap();
        same_state(&projected, &control);
    }
}

#[test]
fn malformed_links_and_invalid_settings_do_not_commit_a_partial_step() {
    let mut mesh = bars();
    mesh.add_node(Vec3::Y, true).unwrap();
    let before = mesh.clone();
    let method = ExplicitMethod::RungeKutta;
    let mut reject = |dt, links: &[[usize; 2]], settings, error| {
        assert_eq!(mesh.step_projected(dt, method, links, settings), Err(error));
        same_state(&mesh, &before);
    };
    let options = projection();
    let links = [[1, 2]];
    for bad in [[1, 1], [0, 4]] {
        reject(DT, &[[1, 2], bad], options, Error::InvalidProjection);
    }
    for bad in [[1, 5], [usize::MAX, 2]] {
        reject(DT, &[[1, 2], bad], options, Error::InvalidNode);
    }
    for stabilization in [-0.1, 1.01, f64::NAN] {
        reject(
            DT,
            &links,
            Projection {
                stabilization,
                ..options
            },
            Error::InvalidProjection,
        );
    }
    for max_recovery_speed in [-1., f64::INFINITY, f64::NAN] {
        reject(
            DT,
            &links,
            Projection {
                max_recovery_speed,
                ..options
            },
            Error::InvalidProjection,
        );
    }
    for solver in [
        ChronoPsor {
            warm_start: true,
            ..options.solver
        },
        ChronoPsor {
            max_iterations: 0,
            ..options.solver
        },
        ChronoPsor {
            omega: 2.,
            ..options.solver
        },
    ] {
        reject(
            DT,
            &links,
            Projection { solver, ..options },
            Error::InvalidProjection,
        );
    }
    reject(0., &links, options, Error::InvalidStep);
    reject(f64::from_bits(1), &links, options, Error::NonFinite);
    let mut control = before;
    let expected = control.step_projected(DT, method, &links, options).unwrap();
    assert_eq!(
        mesh.step_projected(DT, method, &links, options).unwrap(),
        expected
    );
    same_state(&mesh, &control);
}
