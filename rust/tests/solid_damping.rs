//! Per-element Rayleigh damping for lumped-mass corotated tetrahedra.
use chrono_rs::{
    fea::Mesh,
    linear::LinearError,
    math::{Quat, Vec3},
    newmark::Newmark,
    nonlinear::{Network, Options},
    tetra::Rayleigh,
};

const UNIT: [Vec3; 4] = [Vec3::ZERO, Vec3::X, Vec3::Y, Vec3::Z];
const DAMPING: Rayleigh = Rayleigh {
    alpha: 0.3,
    beta: 0.015,
};

fn tetrahedron(clamped: bool) -> Mesh {
    let mut mesh = Mesh::default();
    for (i, p) in UNIT.into_iter().enumerate() {
        mesh.add_node(p, clamped && i < 3).unwrap();
    }
    // Volume = 1/6, nodal mass = 2, Lamé constants λ = μ = 240.
    mesh.add_tetra([0, 1, 2, 3], 48., 600., 0.25).unwrap();
    mesh
}

fn near(actual: f64, expected: f64) {
    assert!((actual - expected).abs() < 1e-10, "{actual} vs {expected}");
}

#[test]
fn absent_and_explicit_zero_coefficients_match_the_undamped_network() {
    let mesh = tetrahedron(true);
    let options = Options {
        hht_alpha: -0.2,
        ..Default::default()
    };
    let mut baseline = Network::from_mesh(&mesh, options).unwrap();
    let mut empty = Network::from_damped_mesh(&mesh, options, &[]).unwrap();
    let mut zero = Network::from_damped_mesh(
        &mesh,
        options,
        &[Rayleigh {
            alpha: 0.,
            beta: 0.,
        }],
    )
    .unwrap();
    for load in [[1., -2., 4.], [-3., 5., 1.], [0.; 3]] {
        for model in [&mut baseline, &mut empty, &mut zero] {
            model.step(0.01, &load).unwrap();
            assert_eq!(model.solid_damping_forces(0).unwrap(), [Vec3::ZERO; 4]);
        }
        assert_eq!(baseline.state(), empty.state());
        assert_eq!(baseline.state(), zero.state());
    }
}

#[test]
fn shared_apex_accumulates_material_specific_damping_and_elastic_forces() {
    let mut mesh = tetrahedron(true);
    for p in [Vec3::ZERO, Vec3::X, Vec3::Y] {
        mesh.add_node(p + Vec3::Z * 2., true).unwrap();
    }
    // The second base lies above the first, with the same free apex.
    // Apex contributions (m,k) are (2,120) and (1,60) respectively.
    mesh.add_tetra([3, 4, 5, 6], 24., 300., 0.25).unwrap();
    let damping = [
        Rayleigh {
            alpha: 0.4,
            beta: 0.02,
        },
        Rayleigh {
            alpha: 0.7,
            beta: 0.03,
        },
    ];
    assert!(matches!(
        Network::from_damped_mesh(&mesh, Options::default(), &damping[..1]),
        Err(LinearError::InvalidInput)
    ));
    let mut network = Network::from_damped_mesh(&mesh, Options::default(), &damping).unwrap();
    network
        .initialize(&[0., 0., 0.02], &[0., 0., 0.5], &[0., 0., 6.])
        .unwrap();
    for (step, load) in [6., -3., 0.].into_iter().enumerate() {
        if step != 0 {
            network.step(0.02, &[0., 0., load]).unwrap();
        }
        let state = network.state();
        let z = state.displacement[2];
        let v = state.velocity[2];
        let mut total = Vec3::Z * load;
        for (id, local, k, c) in [(0, 3, 120., 3.2), (1, 0, 60., 2.5)] {
            let elastic = network.solid_state(id).unwrap().forces[local];
            let viscous = network.solid_damping_forces(id).unwrap()[local];
            near(elastic.z, -k * z);
            near(viscous.z, -c * v);
            total += elastic + viscous;
        }
        for (force, &a) in [total.x, total.y, total.z]
            .into_iter()
            .zip(&state.acceleration)
        {
            near(force, 3. * a);
        }
    }
}

#[test]
fn rotated_element_applies_local_stiffness_to_local_velocity() {
    let q = Quat::from_axis_angle(Vec3::new(1., -2., 0.5), 1.3);
    let xyz = |p: Vec3| [p.x, p.y, p.z];
    let x: Vec<_> = UNIT
        .into_iter()
        .flat_map(|p| xyz(q.rotate(p) - p))
        .collect();
    let mut v = [0.; 12];
    v[9..].copy_from_slice(&xyz(q.rotate(Vec3::Z)));
    let mut model =
        Network::from_damped_mesh(&tetrahedron(false), Options::default(), &[DAMPING]).unwrap();
    model.initialize(&x, &v, &[0.; 12]).unwrap();
    // A unit local Z speed at node 3 induces strain rate ε̇zz=1. The
    // stiffness part balances internally. Only node 3 has mass drag.
    let local = [
        Vec3::new(40., 40., 120.),
        -Vec3::X * 40.,
        -Vec3::Y * 40.,
        -Vec3::Z * 120.,
    ];
    let forces = model.solid_damping_forces(0).unwrap();
    for (i, f) in local.into_iter().enumerate() {
        let drag = if i == 3 {
            Vec3::Z * (2. * DAMPING.alpha)
        } else {
            Vec3::ZERO
        };
        near((forces[i] - q.rotate(f * DAMPING.beta - drag)).norm(), 0.);
    }
    for elastic in model.solid_state(0).unwrap().forces {
        near(elastic.norm(), 0.);
    }
}

#[test]
fn axial_mode_decay_matches_damped_newmark() {
    let dt = 0.01;
    let mut reference =
        Newmark::new(vec![120.], vec![2.], DAMPING.alpha, DAMPING.beta, dt).unwrap();
    let mut solid =
        Network::from_damped_mesh(&tetrahedron(true), Options::default(), &[DAMPING]).unwrap();
    reference.initialize(&[0.02], &[0.], &[0.]).unwrap();
    solid
        .initialize(&[0., 0., 0.02], &[0.; 3], &[0.; 3])
        .unwrap();
    let energy = |x: f64, v: f64| 60. * x * x + v * v;
    let mut previous = energy(0.02, 0.);
    for _ in 0..200 {
        reference.step(&[0.]).unwrap();
        solid.step(dt, &[0.; 3]).unwrap();
        let s = solid.state();
        near(s.displacement[2], reference.displacement()[0]);
        near(s.velocity[2], reference.velocity()[0]);
        near(s.acceleration[2], reference.acceleration()[0]);
        let current = energy(s.displacement[2], s.velocity[2]);
        assert!(current <= previous + 1e-14);
        previous = current;
    }
    assert!(previous < 0.2 * energy(0.02, 0.));
}

#[test]
fn invalid_coefficients_lengths_and_element_indices_are_rejected() {
    let mesh = tetrahedron(true);
    let make = |damping: &[Rayleigh]| Network::from_damped_mesh(&mesh, Options::default(), damping);
    assert!(matches!(
        make(&[DAMPING, DAMPING]),
        Err(LinearError::InvalidInput)
    ));
    for bad in [-0.1, f64::NAN, f64::INFINITY] {
        for value in [
            Rayleigh {
                alpha: bad,
                ..DAMPING
            },
            Rayleigh {
                beta: bad,
                ..DAMPING
            },
        ] {
            assert!(matches!(make(&[value]), Err(LinearError::InvalidInput)));
        }
    }
    let model = make(&[DAMPING]).unwrap();
    assert!(model.solid_damping_forces(1).is_err());
}

#[test]
fn mesh_snapshot_retains_damping_and_allows_explicit_override() {
    let mut mesh = tetrahedron(true);
    mesh.set_corotated(true);
    mesh.set_velocity(3, Vec3::Z).unwrap();
    mesh.set_tetra_damping(0, DAMPING).unwrap();
    let expected = mesh.tetra_damping_forces(0).unwrap();
    assert!(expected[3].z < 0.);
    let snapshot = Network::from_mesh(&mesh, Options::default()).unwrap();
    let undamped = Network::from_damped_mesh(&mesh, Options::default(), &[]).unwrap();
    mesh.set_tetra_damping(0, Rayleigh::default()).unwrap();
    assert_eq!(snapshot.solid_damping_forces(0).unwrap(), expected);
    assert_eq!(undamped.solid_damping_forces(0).unwrap(), [Vec3::ZERO; 4]);
}
