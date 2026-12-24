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

fn plastic() -> StressMaterial {
    StressMaterial::Plastic(
        stress::VonMisesPlastic::new(Elastic::new(1e7, 0.3, 800.).unwrap(), 1e-3).unwrap(),
    )
}

// The clamped cube with a plastic material, loaded at node 6.
fn plastic_cube(material: StressMaterial) -> DeformationModel {
    let mut m = cube(true);
    m = DeformationModel { material, ..m };
    m.committed = vec![0.; m.material.point_width() * 8];
    m.trial.clone_from(&m.committed);
    m.elements[0].data = 0..m.committed.len();
    m
}

fn pull(m: &mut DeformationModel, force: Vec3) -> NewtonReport {
    m.set_load(6, force).unwrap();
    m.solve_static(StaticAnalysis::Nonlinear {
        max_iterations: 200,
        tolerance: StaticTolerance::Residual(1e-6),
    })
    .unwrap()
}

#[test]
fn point_data_follows_the_quadrature() {
    let m = plastic_cube(plastic());
    assert_eq!(m.point_data(0).unwrap(), &[0.; 48][..]);
    assert_eq!(m.point_data(1), None);
    let mut m = m;
    m.set_quadrature_order(0, Some(3)).unwrap();
    assert_eq!(m.point_data(0).unwrap().len(), 6 * 27);
    // A material without history stores nothing.
    assert_eq!(cube(true).point_data(0).unwrap().len(), 0);
}

#[test]
fn plastic_strain_survives_unloading() {
    let mut m = plastic_cube(plastic());
    let elastic = pull(&mut m, Vec3::new(0., 1e3, 0.));
    assert!(elastic.converged);
    assert!(m.point_data(0).unwrap().iter().all(|&p| p == 0.));
    let r = pull(&mut m, Vec3::new(0., 2e3, 0.));
    assert!(r.converged, "{r:?}");
    let loaded = m.point_data(0).unwrap().to_vec();
    assert!(loaded.iter().any(|p| p.abs() > 1e-4), "{loaded:?}");
    // Unloading is elastic: the plastic strain stays and the cube keeps a
    // permanent set.
    let r = pull(&mut m, Vec3::ZERO);
    assert!(r.converged);
    // Points left on the yield surface may flow by rounding only.
    for (p, q) in m.point_data(0).unwrap().iter().zip(&loaded) {
        assert!((p - q).abs() < 1e-15, "{p} {q}");
    }
    assert!(m.positions()[6].y - 1. > 1e-4);
    // An elastic material returns to the reference shape.
    let mut e = cube(true);
    pull(&mut e, Vec3::new(0., 2e3, 0.));
    pull(&mut e, Vec3::ZERO);
    assert!((e.positions()[6].y - 1.).abs() < 1e-9);
}

#[test]
fn parallel_order_permutes_the_point_data() {
    let visco = || StressMaterial::ViscoNewton(stress::Viscous::new(20., 8.).unwrap());
    let elastic = || StressMaterial::StVenant(Elastic::new(1e7, 0.3, 800.).unwrap());
    let ab = StressMaterial::parallel(
        plastic(),
        StressMaterial::parallel(visco(), plastic()).unwrap(),
    )
    .unwrap();
    let ba = StressMaterial::parallel(
        StressMaterial::parallel(plastic(), visco()).unwrap(),
        plastic(),
    )
    .unwrap();
    assert_eq!(ab.point_width(), 12);
    assert_eq!(
        StressMaterial::parallel(visco(), elastic())
            .unwrap()
            .point_width(),
        0
    );
    let mut m = [plastic_cube(ab), plastic_cube(ba)];
    // Two plastic parts double the force at yield.
    for m in &mut m {
        assert!(pull(m, Vec3::new(0., 4e3, 0.)).converged);
    }
    for (p, q) in m[0].positions().iter().zip(m[1].positions()) {
        assert!((*p - *q).norm() < 1e-12, "{p:?} {q:?}");
    }
    let (a, b) = (m[0].point_data(0).unwrap(), m[1].point_data(0).unwrap());
    assert!(a.iter().any(|p| p.abs() > 1e-5));
    for (x, y) in a.iter().zip(b) {
        assert!((x - y).abs() < 1e-12);
    }
    // Two equal plastic parts carry equal histories.
    for point in a.chunks(12) {
        assert_eq!(point[..6], point[6..]);
    }
}

#[test]
fn rejected_solves_keep_the_point_data() {
    let mut m = plastic_cube(plastic());
    pull(&mut m, Vec3::new(0., 2e3, 0.));
    let before = (m.positions().to_vec(), m.committed.clone(), m.trial.clone());
    let same = |m: &DeformationModel| {
        assert_eq!(
            (m.positions().to_vec(), m.committed.clone(), m.trial.clone()),
            before
        )
    };
    m.set_load(6, Vec3::new(0., 3e3, 0.)).unwrap();
    let refuse = ImplicitSettings {
        max_iterations: 1,
        state_tolerance: 1e-300,
        accept_terminated: false,
        ..ImplicitSettings::default()
    };
    assert_eq!(
        m.step_euler_implicit(1e-3, refuse),
        Err(Error::NotConverged)
    );
    same(&m);
    assert!(m
        .step_euler_implicit(f64::NAN, ImplicitSettings::default())
        .is_err());
    same(&m);
    // A load that turns an element inside out fails in the residual of
    // the final state, which the commit evaluates; the compiled commit of
    // the starting trial accepts the solve, and the next one fails.
    m.set_load(6, Vec3::new(-1e12, 0., 0.)).unwrap();
    assert!(m.clone().solve_static_linear().is_err());
    same(&m);
    m.set_compiled_quirks(true);
    assert!(m.solve_static_linear().is_ok());
    let mut n = m.clone();
    assert!(n.solve_static_linear().is_err() || n.positions() != m.positions());
    // An order above the limit of the element is refused unchanged.
    let mut m = plastic_cube(plastic());
    pull(&mut m, Vec3::new(0., 2e3, 0.));
    let kept = m.committed.clone();
    assert!(m.set_quadrature_order(0, Some(11)).is_err());
    assert_eq!(m.committed, kept);
    // A new order starts without history.
    m.set_quadrature_order(0, Some(2)).unwrap();
    assert!(m.committed.iter().all(|&p| p == 0.));
}

#[test]
fn point_data_is_bounded_before_allocation() {
    let mut m = DeformationModel::new(plastic()).unwrap();
    let mut hexes = Vec::new();
    for i in 0..22 {
        let x = i as f64;
        let base = m.node_count();
        for c in [
            [0., 0., 0.],
            [1., 0., 0.],
            [1., 1., 0.],
            [0., 1., 0.],
            [0., 0., 1.],
            [1., 0., 1.],
            [1., 1., 1.],
            [0., 1., 1.],
        ] {
            m.add_node(Vec3::new(c[0] + 2. * x, c[1], c[2])).unwrap();
        }
        hexes.push(m.add_hexahedron(std::array::from_fn(|k| base + k)).unwrap());
    }
    // 6 values for each of 1000 points: 21 elements fit, the 22nd does not.
    for &h in &hexes[..21] {
        m.set_quadrature_order(h, Some(10)).unwrap();
    }
    let before = m.committed.len();
    assert_eq!(
        m.set_quadrature_order(hexes[21], Some(10)),
        Err(Error::InvalidInput)
    );
    assert_eq!(m.committed.len(), before);
    assert_eq!(m.point_data(hexes[21]).unwrap().len(), 48);
    assert!(before + 6000 - 48 > MAX_POINT_VALUES && before <= MAX_POINT_VALUES);
}

#[test]
fn quadrature_order_keeps_the_point_data_of_later_elements() {
    let mut m = plastic_cube(plastic());
    // A second element on the same nodes carries the same history.
    assert_eq!(m.add_hexahedron([0, 1, 2, 3, 4, 5, 6, 7]).unwrap(), 1);
    pull(&mut m, Vec3::new(0., 4e3, 0.));
    let second = m.point_data(1).unwrap().to_vec();
    assert!(second.iter().any(|p| p.abs() > 1e-5));
    m.set_quadrature_order(0, Some(3)).unwrap();
    assert_eq!(m.point_data(0).unwrap(), &[0.; 6 * 27][..]);
    assert_eq!(m.point_data(1).unwrap(), &second[..]);
    m.set_quadrature_order(0, Some(1)).unwrap();
    assert_eq!(m.point_data(1).unwrap(), &second[..]);
}

#[test]
fn adding_elements_is_bounded_by_the_point_data() {
    // Two plastic parts: 12 values at each of 8 points, so 1365 hexahedra
    // fit in MAX_POINT_VALUES; they share the nodes of one cube.
    let mut m = cube(false);
    m = DeformationModel {
        material: StressMaterial::parallel(plastic(), plastic()).unwrap(),
        ..m
    };
    m.elements.clear();
    m.committed.clear();
    m.trial.clear();
    let fit = MAX_POINT_VALUES / 96;
    for _ in 0..fit {
        m.add_hexahedron([0, 1, 2, 3, 4, 5, 6, 7]).unwrap();
    }
    let before = (m.element_count(), m.committed.len());
    assert_eq!(
        m.add_hexahedron([0, 1, 2, 3, 4, 5, 6, 7]),
        Err(Error::InvalidInput)
    );
    assert_eq!((m.element_count(), m.committed.len()), before);
    assert!(before.0 < MAX_ELEMENTS);
}

#[test]
fn linear_static_commits_the_trial_of_its_starting_shape() {
    // With compiled_quirks DoStaticLinear commits the trial of the residual
    // taken before the solve: the first call starts unstrained and commits
    // nothing, the second starts beyond yield and commits plastic strain.
    let mut m = plastic_cube(plastic());
    m.set_compiled_quirks(true);
    m.set_load(6, Vec3::new(0., 3e3, 0.)).unwrap();
    m.solve_static_linear().unwrap();
    assert!(m.point_data(0).unwrap().iter().all(|&p| p == 0.));
    m.solve_static_linear().unwrap();
    assert!(m.point_data(0).unwrap().iter().any(|p| p.abs() > 1e-5));
}

// The trial point data at the current state, computed from the committed
// data of `before` (the start of the last commit).
fn trial_at(m: &DeformationModel, before: &DeformationModel) -> Vec<f64> {
    let mut probe = before.clone();
    probe.positions.clone_from(&m.positions);
    probe.velocities.clone_from(&m.velocities);
    probe.evaluate().unwrap().1
}

#[test]
fn every_solve_commits_the_point_data_of_its_final_state() {
    // StateOnEndStep runs "after the state has been updated"
    // (ChSystem.h:795): the commit holds the plastic flow of the final
    // state. The compiled solvers commit the trial of their last residual,
    // taken before the last correction (compiled_quirks).
    let load = Vec3::new(0., 3e3, 0.);
    type Solve = fn(&mut DeformationModel) -> Result<(), Error>;
    let solves: [Solve; 4] = [
        |m| m.solve_static_linear(),
        |m| m.step_euler_implicit_linearized(1.),
        |m| {
            m.solve_static(StaticAnalysis::Nonlinear {
                max_iterations: 1,
                tolerance: StaticTolerance::default(),
            })
            .map(|_| ())
        },
        |m| {
            let settings = ImplicitSettings {
                max_iterations: 1,
                state_tolerance: 1e-30,
                ..ImplicitSettings::default()
            };
            m.step_euler_implicit(1., settings).map(|_| ())
        },
    ];
    for (i, solve) in solves.iter().enumerate() {
        let mut m = plastic_cube(plastic());
        m.set_load(6, load).unwrap();
        let before = m.clone();
        solve(&mut m).unwrap();
        let committed = m.point_data(0).unwrap().to_vec();
        assert!(committed.iter().any(|p| p.abs() > 1e-5), "{i}");
        assert_eq!(committed, trial_at(&m, &before), "{i}");
        let mut q = before.clone();
        q.set_compiled_quirks(true);
        solve(&mut q).unwrap();
        assert_eq!(q.positions, m.positions, "{i}");
        assert!(q.point_data(0).unwrap().iter().all(|&p| p == 0.), "{i}");
    }
}

#[test]
fn the_factorization_does_not_depend_on_the_node_numbering() {
    // A 40 × 4 × 4 block of hexahedra whose node numbers are scattered by
    // a stride: in the natural order of the numbers the band spans the
    // whole system and the factors fill past MAX_FACTOR_ENTRIES; the
    // fill-reducing order of the factorization follows the mesh instead.
    let (a, b, c) = (40, 4, 4);
    let count = (a + 1) * (b + 1) * (c + 1);
    // 97 is prime to 1025 nodes, so the numbers are a permutation.
    let stride = 97;
    let number = |i: usize, j: usize, k: usize| ((i * (b + 1) + j) * (c + 1) + k) * stride % count;
    let mut m = DeformationModel::new(neo()).unwrap();
    let mut at = vec![Vec3::ZERO; count];
    for i in 0..=a {
        for j in 0..=b {
            for k in 0..=c {
                at[number(i, j, k)] = Vec3::new(0.1 * i as f64, 0.1 * j as f64, 0.1 * k as f64);
            }
        }
    }
    for &p in &at {
        m.add_node(p).unwrap();
    }
    for i in 0..a {
        for j in 0..b {
            for k in 0..c {
                let n = |di, dj, dk| number(i + di, j + dj, k + dk);
                m.add_hexahedron([
                    n(0, 0, 0),
                    n(1, 0, 0),
                    n(1, 1, 0),
                    n(0, 1, 0),
                    n(0, 0, 1),
                    n(1, 0, 1),
                    n(1, 1, 1),
                    n(0, 1, 1),
                ])
                .unwrap();
            }
        }
    }
    for j in 0..=b {
        for k in 0..=c {
            m.set_fixed(number(0, j, k), true).unwrap();
        }
    }
    m.set_load(number(a, b, c), Vec3::new(0., -10., 0.))
        .unwrap();
    m.solve_static_linear().unwrap();
    assert!(m.positions()[number(a, b, c)].y < 0.4);
}

#[test]
fn the_linearized_step_damps_once() {
    // A viscous cube with small velocities is linear: the linearized step equals the converged implicit one. The
    // compiled step (ChTimestepperImplicit.cpp:557-566) damps by F(x0, v0) and by dt R once more.
    let step = |quirks: bool, linearized: bool| {
        let elastic = StressMaterial::StVenant(Elastic::new(1e4, 0.3, 800.).unwrap());
        let viscous = StressMaterial::ViscoLinear(stress::Viscous::new(2e3, 1e3).unwrap());
        let mut material = StressMaterial::parallel(elastic, viscous).unwrap();
        material.set_density(800.).unwrap();
        let mut m = DeformationModel {
            material,
            ..cube(true)
        };
        m.set_compiled_quirks(quirks);
        m.set_state(6, m.positions()[6], Vec3::new(1e-7, -2e-7, 3e-7))
            .unwrap();
        if linearized {
            m.step_euler_implicit_linearized(1e-2).unwrap();
        } else {
            let settings = ImplicitSettings {
                max_iterations: 20,
                state_tolerance: 1e-15,
                ..ImplicitSettings::default()
            };
            assert!(m.step_euler_implicit(1e-2, settings).unwrap().converged);
        }
        m.velocities()[6]
    };
    let implicit = step(false, false);
    let once = step(false, true);
    let twice = step(true, true);
    assert!(
        (once - implicit).norm() < 1e-5 * implicit.norm(),
        "{once:?} {implicit:?}"
    );
    assert!(
        (twice - implicit).norm() > 0.05 * implicit.norm(),
        "{twice:?} {implicit:?}"
    );
}
