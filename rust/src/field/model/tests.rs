use super::*;
use crate::field::stress::Elastic;

fn neo() -> StressMaterial {
    StressMaterial::NeoHookean(Elastic::new(1e7, 0.3, 800.).unwrap())
}

// One unit cube hexahedron, x = 0 face fixed when `clamp`.
fn cube(clamp: bool) -> DeformationModel {
    let mut m = DeformationModel::new(neo()).unwrap();
    let corners = [
        [0., 0., 0.],
        [1., 0., 0.],
        [1., 1., 0.],
        [0., 1., 0.],
        [0., 0., 1.],
        [1., 0., 1.],
        [1., 1., 1.],
        [0., 1., 1.],
    ];
    for c in corners {
        let n = m.add_node(Vec3::new(c[0], c[1], c[2])).unwrap();
        if clamp && c[0] == 0. {
            m.set_fixed(n, true).unwrap();
        }
    }
    m.add_hexahedron([0, 1, 2, 3, 4, 5, 6, 7]).unwrap();
    m
}

#[test]
fn gravity_totals_weight_for_every_rule() {
    for points in 1..=MAX_GRAVITY_POINTS {
        let mut m = cube(false);
        let t = m.add_node(Vec3::new(2., 0., 0.)).unwrap();
        m.add_tetrahedron([2, 1, 5, t]).unwrap();
        m.set_automatic_gravity(Some((Vec3::new(0., -9.81, 0.), points)))
            .unwrap();
        let total = m.residual().unwrap().iter().fold(Vec3::ZERO, |a, &b| a + b);
        // Cube of 1 m³ plus a tetrahedron of 1/6 m³, ρ = 800 kg/m³.
        let weight = -9.81 * 800. * (1. + 1. / 6.);
        assert!(
            (total.y - weight).abs() < 1e-9 * weight.abs(),
            "{points}: {total:?}"
        );
        assert!(total.x.abs() < 1e-9 && total.z.abs() < 1e-9);
    }
}

#[test]
fn rest_state_without_loads_is_static() {
    let mut m = cube(true);
    assert!(m.residual().unwrap().iter().all(|r| r.norm() == 0.));
    m.solve_static_linear().unwrap();
    assert_eq!(m.positions()[6], Vec3::new(1., 1., 1.));
    m.step_euler_implicit_linearized(1e-3).unwrap();
    assert!(m.velocities().iter().all(|v| v.norm() < 1e-12));
}

#[test]
fn linear_static_step_matches_the_axial_stiffness() {
    // A small pull on the free face of the clamped cube: K dx = F at rest.
    let mut m = cube(true);
    for n in [1, 2, 5, 6] {
        m.set_load(n, Vec3::new(250., 0., 0.)).unwrap();
    }
    m.solve_static_linear().unwrap();
    // The residual after one step is second order in the strain (1e-4).
    let r = m.residual().unwrap();
    let rmax = r.iter().map(|v| v.norm()).fold(0., f64::max);
    assert!(rmax < 1e-3 * 250., "{rmax}");
    let stretch = m.positions()[6].x - 1.;
    assert!(stretch > 0. && stretch < 1e-3, "{stretch}");
}

#[test]
fn implicit_step_conserves_momentum_without_supports() {
    let mut m = cube(false);
    for n in 0..8 {
        let p = m.positions()[n];
        m.set_state(n, p, Vec3::new(0.2, -0.1, 0.05)).unwrap();
    }
    // Free rigid translation: internal loads vanish and M v is preserved.
    let ok = m.step_euler_implicit_linearized(1e-3);
    // The stiffness has six zero modes, but M keeps H regular.
    ok.unwrap();
    for v in m.velocities() {
        assert!((*v - Vec3::new(0.2, -0.1, 0.05)).norm() < 1e-9);
    }
    assert!((m.time() - 1e-3).abs() < 1e-18);
}

#[test]
fn invalid_input_is_rejected_without_change() {
    let mut m = cube(true);
    let before = (m.positions().to_vec(), m.element_count());
    assert_eq!(m.add_tetrahedron([0, 1, 2, 99]), Err(Error::InvalidInput));
    assert_eq!(m.add_tetrahedron([0, 1, 1, 4]), Err(Error::InvalidInput));
    // Negatively oriented tetrahedron.
    assert_eq!(
        m.add_tetrahedron([0, 1, 3, 4]),
        Err(Error::Material(stress::Error::InvalidDeformation))
    );
    assert_eq!(
        m.add_node(Vec3::new(f64::NAN, 0., 0.)),
        Err(Error::InvalidInput)
    );
    assert_eq!(
        m.set_load(0, Vec3::new(f64::INFINITY, 0., 0.)),
        Err(Error::InvalidInput)
    );
    assert_eq!(m.set_fixed(99, true), Err(Error::InvalidInput));
    assert_eq!(
        m.set_automatic_gravity(Some((Vec3::ZERO, MAX_GRAVITY_POINTS + 1))),
        Err(Error::InvalidInput)
    );
    assert_eq!(
        m.set_quadrature_order(0, Some(11)),
        Err(Error::Material(stress::Error::InvalidParameter))
    );
    assert_eq!(
        m.step_euler_implicit_linearized(0.),
        Err(Error::InvalidInput)
    );
    assert_eq!(
        m.step_euler_implicit_linearized(f64::NAN),
        Err(Error::InvalidInput)
    );
    // All nodes fixed: nothing to solve.
    for n in 0..8 {
        m.set_fixed(n, true).unwrap();
    }
    assert_eq!(m.solve_static_linear(), Err(Error::SolveFailed));
    assert_eq!((m.positions().to_vec(), m.element_count()), before);
}

#[test]
fn viscous_stiffness_without_damping_factor_is_finite() {
    // ChFEModelDeformation passes no D when the R factor is zero, which the
    // compiled viscous laws dereference. Here the static step of a parallel
    // Neo-Hookean and Newtonian law uses K alone and equals the elastic one.
    let visco = StressMaterial::parallel(
        neo(),
        StressMaterial::ViscoNewton(stress::Viscous::new(20., 8.).unwrap()),
    )
    .unwrap();
    let mut a = cube(true);
    let mut b = cube(true);
    b.material = visco;
    for m in [&mut a, &mut b] {
        m.set_load(6, Vec3::new(10., -20., 5.)).unwrap();
        m.solve_static_linear().unwrap();
    }
    for (p, q) in a.positions().iter().zip(b.positions()) {
        assert!((*p - *q).norm() < 1e-15, "{p:?} {q:?}");
    }
}

#[test]
fn static_solve_zeroes_free_velocities() {
    let mut m = cube(true);
    m.set_state(6, Vec3::new(1., 1., 1.), Vec3::new(0.3, 0., 0.))
        .unwrap();
    m.solve_static_linear().unwrap();
    assert!(m.velocities().iter().all(|v| *v == Vec3::ZERO));
}

#[test]
fn fixed_node_velocity_does_not_enter_the_momentum() {
    // IntLoadResidual_Mv skips fixed nodes: the elastic step is the same
    // whatever velocity a fixed node holds.
    let mut a = cube(true);
    let mut b = cube(true);
    b.set_state(0, Vec3::ZERO, Vec3::new(5., -2., 1.)).unwrap();
    for m in [&mut a, &mut b] {
        m.set_load(6, Vec3::new(0., -50., 0.)).unwrap();
        m.step_euler_implicit_linearized(1e-3).unwrap();
    }
    for (p, q) in a.positions().iter().zip(b.positions()).skip(1) {
        assert_eq!(p, q);
    }
}

#[test]
fn quadrature_order_changes_the_stiffness() {
    let solve = |order: Option<usize>| {
        let mut m = cube(true);
        m.set_quadrature_order(0, order).unwrap();
        m.set_load(6, Vec3::new(0., -500., 0.)).unwrap();
        m.solve_static_linear().unwrap();
        m.positions()[6]
    };
    // Order 2 is the default of the hexahedron; order 1 under-integrates.
    assert_eq!(solve(Some(2)), solve(None));
    assert!((solve(Some(1)) - solve(None)).norm() > 1e-9);
}

#[test]
fn nonlinear_static_clears_free_velocities_only() {
    let mut m = cube(true);
    for n in 0..8 {
        m.set_state(n, m.positions()[n], Vec3::new(0.1, -0.2, 0.3))
            .unwrap();
    }
    let analysis = crate::truss::StaticAnalysis::Nonlinear {
        max_iterations: 0,
        tolerance: crate::truss::StaticTolerance::default(),
    };
    let report = m.solve_static(analysis).unwrap();
    assert_eq!(
        report,
        NewtonReport {
            iterations: 0,
            converged: false
        }
    );
    for n in 0..8 {
        let expect = if m.fixed[n] {
            Vec3::new(0.1, -0.2, 0.3)
        } else {
            Vec3::ZERO
        };
        assert_eq!(m.velocities()[n], expect);
    }
    // Without loads the first correction is zero and passes the test.
    let analysis = crate::truss::StaticAnalysis::Nonlinear {
        max_iterations: 10,
        tolerance: crate::truss::StaticTolerance::default(),
    };
    assert_eq!(
        m.solve_static(analysis).unwrap(),
        NewtonReport {
            iterations: 1,
            converged: true
        }
    );
}
