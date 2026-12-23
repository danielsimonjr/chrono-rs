//! Explicit truss integration against src/tests/rust/fea-explicit.sh.
use chrono_rs::{
    fea::{Error, ExplicitMethod, Mesh},
    math::Vec3,
};

const METHODS: [ExplicitMethod; 4] = [
    ExplicitMethod::SemiImplicit,
    ExplicitMethod::Euler,
    ExplicitMethod::Heun,
    ExplicitMethod::RungeKutta,
];
const DT: f64 = 1. / 128.;
const LOAD: Vec3 = Vec3::new(1., 2., -0.5);

fn truss() -> Mesh {
    let mut mesh = Mesh::new(Vec3::ZERO);
    for i in 0..3 {
        mesh.add_node(Vec3::X * i as f64, i == 0).unwrap();
    }
    for i in 0..2 {
        mesh.add_bar(i, i + 1, 0.25, 16., 400., 1. / 64.).unwrap();
    }
    mesh.set_load(2, LOAD).unwrap();
    mesh
}

fn same_state(actual: &Mesh, expected: &Mesh, count: usize) {
    assert_eq!(actual.time(), expected.time());
    for id in 0..count {
        let a = actual.node(id).unwrap();
        let b = expected.node(id).unwrap();
        assert_eq!(a.position, b.position);
        assert_eq!(a.velocity, b.velocity);
        assert_eq!(a.load, b.load);
        assert_eq!(a.fixed, b.fixed);
        assert_eq!(a.mass, b.mass);
        assert_eq!(a.reference, b.reference);
    }
}

#[test]
fn damped_two_bar_trajectories_match_chrono_lumped() {
    let mut lines = include_str!("fea-explicit.csv").lines();
    for (index, method) in METHODS.into_iter().enumerate() {
        let mut mesh = truss();
        assert_eq!(mesh.node(1).unwrap().mass, 4.);
        assert_eq!(mesh.node(2).unwrap().mass, 2.);
        for step in 1..=128 {
            let row: Vec<f64> = lines
                .next()
                .unwrap()
                .split(',')
                .map(|x| x.parse().unwrap())
                .collect();
            assert_eq!(row.len(), 15);
            assert_eq!(row[..3], [index as f64, step as f64, step as f64 * DT]);
            mesh.step_with(DT, method).unwrap();
            assert_eq!(mesh.time(), row[2]);
            let fixed = mesh.node(0).unwrap();
            assert_eq!((fixed.position, fixed.velocity), (Vec3::ZERO, Vec3::ZERO));
            assert_eq!(mesh.node(2).unwrap().load, LOAD);
            let mut field = 3;
            for id in [1, 2] {
                let node = mesh.node(id).unwrap();
                for v in [node.position, node.velocity] {
                    for value in [v.x, v.y, v.z] {
                        let reference = row[field];
                        assert!(
                            (value - reference).abs() < 1e-12,
                            "{method:?}, step {step}, field {field}, {value} vs {reference}"
                        );
                        field += 1;
                    }
                }
            }
        }
    }
    assert!(lines.next().is_none());
}

#[test]
fn default_step_is_semi_implicit() {
    assert_eq!(ExplicitMethod::default(), ExplicitMethod::SemiImplicit);
    let mut mesh = truss();
    let mut explicit = mesh.clone();
    for _ in 0..128 {
        mesh.step(DT).unwrap();
        explicit
            .step_with(DT, ExplicitMethod::SemiImplicit)
            .unwrap();
        same_state(&mesh, &explicit, 3);
    }
}

#[test]
fn freely_falling_bar_and_tetra_translate_without_strain() {
    let gravity = Vec3::Z * -8.;
    let mut reference = Mesh::new(gravity);
    // Uniform free fall needs weight on the bar mass too; ChMesh gives it none.
    reference.use_lumped_gravity();
    for point in [Vec3::ZERO, Vec3::X, Vec3::Y, Vec3::Z] {
        reference.add_node(point, false).unwrap();
    }
    // Each tetra node carries one kilogram. The bar adds two to each end.
    reference.add_tetra([0, 1, 2, 3], 24., 100., 0.25).unwrap();
    reference.add_bar(0, 1, 0.25, 16., 400., 1. / 64.).unwrap();
    for method in METHODS {
        let mut mesh = reference.clone();
        // Forward Euler uses the starting speed, semi-implicit the ending
        // speed. Heun and RK4 integrate constant acceleration exactly.
        let offset = match method {
            ExplicitMethod::SemiImplicit => DT,
            ExplicitMethod::Euler => -DT,
            ExplicitMethod::Heun | ExplicitMethod::RungeKutta => 0.,
        };
        for step in 1..=128 {
            mesh.step_with(DT, method).unwrap();
            let t = step as f64 * DT;
            let translation = gravity * (0.5 * t * (t + offset));
            for id in 0..4 {
                let n = mesh.node(id).unwrap();
                assert!((n.position - n.reference - translation).norm() < 1e-12);
                assert!((n.velocity - gravity * t).norm() < 1e-12);
            }
            assert!(mesh.bar_state(0).unwrap().force.abs() < 1e-12);
            assert!(mesh
                .tetra_stress(0)
                .unwrap()
                .iter()
                .all(|v| v.abs() < 1e-12));
        }
    }
}

#[test]
fn tetrahedral_restoring_force_is_recomputed_at_trial_positions() {
    let mut reference = Mesh::default();
    for point in [Vec3::ZERO, Vec3::X, Vec3::Y, Vec3::Z] {
        reference.add_node(point, point != Vec3::X).unwrap();
    }
    reference.add_tetra([0, 1, 2, 3], 24., 24., 0.).unwrap();
    reference.set_load(1, Vec3::X * (3. / 16.)).unwrap();
    // Unit tip mass, volume 1/6 and zero Poisson ratio reduce the axial
    // equation to u'' = 3/16 - 4u. Evaluate each method once with h = 1/2.
    for (method, displacement, speed) in [
        (ExplicitMethod::SemiImplicit, 3. / 64., 3. / 32.),
        (ExplicitMethod::Euler, 0., 3. / 32.),
        (ExplicitMethod::Heun, 3. / 128., 3. / 32.),
        (ExplicitMethod::RungeKutta, 11. / 512., 5. / 64.),
    ] {
        let mut mesh = reference.clone();
        mesh.step_with(0.5, method).unwrap();
        let tip = mesh.node(1).unwrap();
        assert!((tip.position - tip.reference - Vec3::X * displacement).norm() < 1e-14);
        assert!((tip.velocity - Vec3::X * speed).norm() < 1e-14);
        assert!((mesh.tetra_stress(0).unwrap()[0] - 24. * displacement).abs() < 1e-14);
    }
}

#[test]
fn collapsed_trial_or_final_bar_does_not_advance_the_mesh() {
    let mut reference = Mesh::default();
    reference.add_node(Vec3::ZERO, true).unwrap();
    reference.add_node(Vec3::X * 2., false).unwrap();
    reference.add_bar(0, 1, 0.5, 2., 4., 0.).unwrap();
    reference.set_load(1, -Vec3::X).unwrap();
    reference.step(1.).unwrap();
    // The compressed bar now balances the load. The free end is one
    // metre from the anchor and travelling towards it at one metre/s.
    let tip = reference.node(1).unwrap();
    assert_eq!((tip.position, tip.velocity), (Vec3::X, -Vec3::X));
    for method in METHODS {
        let mut mesh = reference.clone();
        // Collapse at the RK4 midpoint, the Heun predictor or the Euler endpoint.
        let dt = if method == ExplicitMethod::RungeKutta {
            2.
        } else {
            1.
        };
        assert_eq!(mesh.step_with(dt, method), Err(Error::DegenerateBar));
        same_state(&mesh, &reference, 2);
        let mut clean = reference.clone();
        mesh.step_with(DT, method).unwrap();
        clean.step_with(DT, method).unwrap();
        same_state(&mesh, &clean, 2);
    }
}

#[test]
fn invalid_time_gravity_and_massless_nodes_preserve_state() {
    for method in METHODS {
        let mut mesh = truss();
        mesh.step_with(DT, method).unwrap();
        let before = mesh.clone();
        for dt in [0., -DT, f64::NAN, f64::INFINITY, f64::from_bits(1)] {
            assert_eq!(mesh.step_with(dt, method), Err(Error::InvalidStep));
            same_state(&mesh, &before, 3);
        }
        mesh.gravity.z = f64::INFINITY;
        assert_eq!(mesh.step_with(DT, method), Err(Error::NonFinite));
        same_state(&mesh, &before, 3);
        mesh.gravity = Vec3::ZERO;
        mesh.add_node(Vec3::Y, false).unwrap();
        let before = mesh.clone();
        assert_eq!(mesh.step_with(DT, method), Err(Error::MasslessNode));
        same_state(&mesh, &before, 4);
    }
}
