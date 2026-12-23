//! Current-configuration 3D bars integrated as a nonlinear HHT network.
use chrono_rs::{
    fea::Mesh,
    math::Vec3,
    nonlinear::{Network, Options, Spring},
};

const OPTIONS: Options = Options {
    hht_alpha: -0.2,
    tolerance: 1e-10,
    max_iterations: 16,
};

fn near(actual: f64, expected: f64) {
    assert!((actual - expected).abs() < 1e-10, "{actual} vs {expected}");
}

#[test]
fn collinear_bars_follow_the_same_axial_motion_as_scalar_springs() {
    let mut mesh = Mesh::new(Vec3::ZERO);
    let a = mesh.add_node(Vec3::X, false).unwrap();
    let support = mesh.add_node(Vec3::ZERO, true).unwrap();
    let b = mesh.add_node(Vec3::X * 3., false).unwrap();
    // Lengths 1 and 2 give masses 2 and 4, half lumped at each end.
    mesh.add_bar(support, a, 0.5, 4., 80., 0.05).unwrap();
    mesh.add_bar(b, a, 0.5, 4., 80., 0.05).unwrap();
    let mut truss = Network::from_truss(&mesh, OPTIONS).unwrap();
    let mut scalar = Network::new(
        vec![3., 2.],
        vec![
            Spring {
                a: 0,
                b: None,
                stiffness: 40.,
                cubic: 0.,
                damping: 2.,
            },
            Spring {
                a: 0,
                b: Some(1),
                stiffness: 20.,
                cubic: 0.,
                damping: 1.,
            },
        ],
        OPTIONS,
    )
    .unwrap();
    let xyz = |[a, b]: [f64; 2]| [a, 0., 0., b, 0., 0.];
    let (x, v, f) = ([0.05, -0.03], [0.12, -0.04], [1., 2.]);
    truss.initialize(&xyz(x), &xyz(v), &xyz(f)).unwrap();
    scalar.initialize(&x, &v, &f).unwrap();
    for load in [[1., -1.], [-2., 3.], [0., 0.]]
        .into_iter()
        .cycle()
        .take(18)
    {
        truss.step(0.025, &xyz(load)).unwrap();
        scalar.step(0.025, &load).unwrap();
        let t = truss.state();
        let s = scalar.state();
        assert_eq!(t.time, s.time);
        for (full, reduced) in [
            (&t.displacement, &s.displacement),
            (&t.velocity, &s.velocity),
            (&t.acceleration, &s.acceleration),
        ] {
            assert_eq!(full.len(), 6);
            for (actual, expected) in full.iter().zip(xyz([reduced[0], reduced[1]])) {
                near(*actual, expected);
            }
        }
        let bar = truss.truss_bar(1).unwrap();
        let extension = s.displacement[1] - s.displacement[0];
        let speed = s.velocity[1] - s.velocity[0];
        near(bar.length, 2. + extension);
        near(bar.force, 20. * extension + speed);
        near(bar.stress, 40. * extension);
    }
    assert!(truss.truss_bar(2).is_err());
    assert!(scalar.truss_bar(0).is_err());
}

#[test]
fn symmetric_prestretched_bars_balance_gravity_persistent_and_endpoint_loads() {
    let mut mesh = Mesh::new(Vec3::Z * -9.8);
    mesh.use_lumped_gravity(); // The closed form gives weight to the bar mass too; ChMesh gives it none.
    let center = mesh.add_node(Vec3::ZERO, false).unwrap();
    for (x, y) in [(-3., -4.), (-3., 4.), (3., -4.), (3., 4.)] {
        let anchor = mesh.add_node(Vec3::new(x, y, 0.), true).unwrap();
        mesh.add_bar(anchor, center, 0.5, 2., 100., 0.01).unwrap();
    }
    mesh.set_load(center, Vec3::new(3., -2., -10.)).unwrap();
    let mut model = Network::from_truss(&mesh, OPTIONS).unwrap();
    // Each bar has a mass of 5 kg, giving the free node 10 kg in total.
    for (&a, expected) in model.state().acceleration.iter().zip([0.3, -0.2, -10.8]) {
        near(a, expected);
    }
    // A snapshot owns the forces, gravity and geometry used during the solve.
    mesh.gravity = Vec3::ZERO;
    mesh.set_load(center, Vec3::ZERO).unwrap();

    // Four 5-12-13 triangles. EA/L₀ = 10 N/m and extension = 8 m.
    let displacement = [0., 0., -12.];
    let load = [-3., 2., 108. - 4. * 80. * 12. / 13.];
    model.initialize(&displacement, &[0.; 3], &load).unwrap();
    model.step_ramp(0.1, &load, 3).unwrap();
    for (i, x) in displacement.into_iter().enumerate() {
        near(model.state().displacement[i], x);
        near(model.state().velocity[i], 0.);
        near(model.state().acceleration[i], 0.);
    }
    for i in 0..4 {
        let bar = model.truss_bar(i).unwrap();
        near(bar.rest_length, 5.);
        near(bar.length, 13.);
        near(bar.strain, 1.6);
        near(bar.stress, 160.);
        near(bar.force, 80.);
        near(bar.mass, 5.);
    }

    // Release only the vertical component of the extra force. The previous
    // net load vanishes, so the current force carries the HHT weight alone.
    model.step(0.1, &[-3., 2., 0.]).unwrap();
    let state = model.state();
    near(state.displacement[0], 0.);
    near(state.displacement[1], 0.);
    let z = state.displacement[2];
    assert!(z > -12.);
    let length = z.hypot(5.);
    let speed = state.velocity[2] * z / length;
    let force = 10. * (length - 5.) + 0.1 * speed;
    near(model.truss_bar(0).unwrap().force, force);
    near(
        10. * state.acceleration[2],
        0.8 * (-108. - 4. * force * z / length),
    );
}

#[test]
fn collapsed_bar_does_not_replace_accepted_geometry_or_history() {
    let mut mesh = Mesh::new(Vec3::ZERO);
    mesh.add_node(Vec3::ZERO, true).unwrap();
    mesh.add_node(Vec3::X, false).unwrap();
    mesh.add_bar(0, 1, 1., 2., 20., 0.).unwrap();
    let mut trial = Network::from_truss(&mesh, OPTIONS).unwrap();
    let inward = [-1., 0., 0.];
    let zero = [0.; 3];
    trial.initialize(&zero, &inward, &zero).unwrap();
    let mut control = trial.clone();
    assert!(trial.initialize(&inward, &zero, &zero).is_err());
    assert_eq!(trial.state(), control.state());
    // With no initial acceleration the first predictor lands at the support.
    assert!(trial.step(1., &zero).is_err());
    assert_eq!(trial.state(), control.state());
    assert_eq!(trial.truss_bar(0).unwrap().length, 1.);
    for system in [&mut control, &mut trial] {
        system.step(0.01, &zero).unwrap();
    }
    assert_eq!(trial.state(), control.state());
    assert!(trial.truss_bar(0).unwrap().length < 1.);
}
