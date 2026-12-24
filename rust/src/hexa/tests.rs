use super::*;
use crate::math::Quat;

const KINDS: [Kind; 2] = [Kind::Hexa8, Kind::Hexa20];

fn lattice(kind: Kind) -> Vec<Vec3> {
    (0..kind.nodes())
        .map(|i| {
            Vec3::new(
                f64::from(SIGNS[i][0]),
                f64::from(SIGNS[i][1]),
                f64::from(SIGNS[i][2]),
            )
        })
        .collect()
}

fn box_nodes(kind: Kind, size: Vec3) -> Vec<Vec3> {
    lattice(kind)
        .into_iter()
        .map(|p| {
            Vec3::new(
                0.5 * (p.x + 1.) * size.x,
                0.5 * (p.y + 1.) * size.y,
                0.5 * (p.z + 1.) * size.z,
            )
        })
        .collect()
}

// A smooth distortion that bends the mid-edge nodes off their edges.
fn skew(p: Vec3) -> Vec3 {
    Vec3::new(
        1.2 * p.x + 0.15 * p.y - 0.05 * p.z + 0.04 * p.y * p.z + 0.5,
        0.9 * p.y + 0.1 * p.x + 0.03 * p.z * p.x - 0.2,
        1.1 * p.z - 0.12 * p.x + 0.06 * p.x * p.y + 0.1,
    )
}

fn skewed(kind: Kind) -> Vec<Vec3> {
    box_nodes(kind, Vec3::new(1., 1., 1.))
        .into_iter()
        .map(skew)
        .collect()
}

fn material() -> Material {
    Material::new(300., 0.3, 8.).unwrap()
}

fn element(kind: Kind, reference: &[Vec3]) -> Element {
    Element::new(kind, reference, material(), None).unwrap()
}

#[test]
fn shape_functions_are_a_partition_of_unity_with_the_nodal_property() {
    for kind in KINDS {
        let z = Vec3::new(0.3, -0.7, 0.45);
        let n = shape_functions(kind, z);
        assert!((n.iter().sum::<f64>() - 1.).abs() < 1e-14);
        let g = shape_derivatives(kind, z);
        let sum = g.iter().fold(Vec3::ZERO, |a, &b| a + b);
        assert!(sum.norm() < 1e-14);
        for (j, node) in lattice(kind).into_iter().enumerate() {
            for (i, v) in shape_functions(kind, node).into_iter().enumerate() {
                assert!(
                    (v - f64::from(u8::from(i == j))).abs() < 1e-14,
                    "{kind:?} {i} {j}"
                );
            }
        }
    }
}

#[test]
fn shape_derivatives_match_finite_differences() {
    let h = 1e-6;
    for kind in KINDS {
        let z = Vec3::new(0.31, -0.52, 0.77);
        let g = shape_derivatives(kind, z);
        for axis in 0..3 {
            let step = [Vec3::X, Vec3::Y, Vec3::Z][axis] * h;
            let up = shape_functions(kind, z + step);
            let down = shape_functions(kind, z - step);
            for i in 0..kind.nodes() {
                let fd = (up[i] - down[i]) / (2. * h);
                assert!(
                    (fd - coordinates(g[i])[axis]).abs() < 1e-8,
                    "{kind:?} {i} {axis}"
                );
            }
        }
    }
}

#[test]
fn box_volume_mass_and_stiffness_symmetry() {
    for kind in KINDS {
        let e = element(kind, &box_nodes(kind, Vec3::new(2., 0.5, 1.5)));
        assert!((e.volume() - 1.5).abs() < 1e-13);
        assert!((e.mass() - 12.).abs() < 1e-12);
        assert!((e.lumped_node_mass() * kind.nodes() as f64 - 12.).abs() < 1e-12);
        let n = kind.dofs();
        let k = e.stiffness();
        for r in 0..n {
            for c in 0..n {
                assert!((k[r * n + c] - k[c * n + r]).abs() < 1e-10);
            }
        }
        // A uniform translation produces no force.
        for axis in 0..3 {
            for r in 0..n {
                let sum: f64 = (0..n / 3).map(|j| k[r * n + 3 * j + axis]).sum();
                assert!(sum.abs() < 1e-10, "{kind:?} row {r}");
            }
        }
    }
}

#[test]
fn rigid_motion_produces_no_force_and_no_strain() {
    let q = Quat::from_axis_angle(Vec3::new(1., 2., -2.) / 3., 2.3);
    for kind in KINDS {
        let reference = skewed(kind);
        let e = element(kind, &reference);
        let positions: Vec<Vec3> = reference
            .iter()
            .map(|&p| q.rotate(p) + Vec3::new(4., -1., 2.))
            .collect();
        let state = e
            .corotated(&positions, &vec![Vec3::ZERO; kind.nodes()])
            .unwrap();
        // Chrono rotates absolute positions, so a rigid translation shows up as
        // the same local displacement A^T t at every node. It carries no strain.
        let first = &state.displacement[..3];
        assert!(state
            .displacement
            .chunks(3)
            .all(|d| (0..3).all(|i| (d[i] - first[i]).abs() < 1e-12)));
        assert!(state.forces.iter().all(|f| f.norm() < 1e-10));
        let strain = e.strain(&positions, Vec3::new(0.2, 0.1, -0.4)).unwrap();
        assert!(strain.iter().all(|s| s.abs() < 1e-12));
        // The rotation matrix agrees with the applied rotation.
        for (j, axis) in [Vec3::X, Vec3::Y, Vec3::Z].into_iter().enumerate() {
            let column = Vec3::new(
                state.rotation[0][j],
                state.rotation[1][j],
                state.rotation[2][j],
            );
            let expected = q.rotate(axis);
            assert!((column - expected).norm() < 1e-12, "{kind:?} column {j}");
        }
    }
}

#[test]
fn uniform_and_quadratic_patch_tests() {
    for kind in KINDS {
        let size = Vec3::new(2., 1., 1.5);
        let reference = box_nodes(kind, size);
        let e = element(kind, &reference);
        let (ex, ey, ez) = (0.01, -0.004, 0.007);
        let stretched: Vec<Vec3> = reference
            .iter()
            .map(|p| Vec3::new(p.x * (1. + ex), p.y * (1. + ey), p.z * (1. + ez)))
            .collect();
        let d = e.material().stress_strain_matrix();
        let expected = [ex, ey, ez, 0., 0., 0.];
        for z in [
            Vec3::ZERO,
            Vec3::new(0.6, -0.3, 0.8),
            Vec3::new(-1., 1., 1.),
        ] {
            let strain = e.strain(&stretched, z).unwrap();
            let stress = e.stress(&stretched, z).unwrap();
            for i in 0..6 {
                assert!(
                    (strain[i] - expected[i]).abs() < 1e-13,
                    "{kind:?} strain {i}"
                );
                let s: f64 = (0..6).map(|j| d[i][j] * expected[j]).sum();
                assert!((stress[i] - s).abs() < 1e-10);
            }
        }
        if kind == Kind::Hexa20 {
            // u_x = c x^2 is in the span of the serendipity space.
            let c = 0.003;
            let bent: Vec<Vec3> = reference
                .iter()
                .map(|p| *p + Vec3::X * (c * p.x * p.x))
                .collect();
            for z in [Vec3::new(0.2, 0.1, -0.5), Vec3::new(-0.9, 0.7, 0.3)] {
                let strain = e.strain(&bent, z).unwrap();
                let x = 0.5 * (z.x + 1.) * size.x;
                assert!(
                    (strain[0] - 2. * c * x).abs() < 1e-12,
                    "x={x} strain {strain:?}"
                );
                assert!(strain[1..].iter().all(|v| v.abs() < 1e-12));
            }
        }
    }
}

#[test]
fn damping_forces_follow_the_rayleigh_model() {
    for kind in KINDS {
        let reference = skewed(kind);
        let damped = material()
            .with_damping(Rayleigh {
                alpha: 0.7,
                beta: 0.013,
            })
            .unwrap();
        let e = Element::new(kind, &reference, damped, None).unwrap();
        let plain = element(kind, &reference);
        let rest = vec![Vec3::ZERO; kind.nodes()];
        let v: Vec<Vec3> = (0..kind.nodes())
            .map(|i| Vec3::new(0.1 * i as f64, -0.2, 0.05 * (i * i % 7) as f64))
            .collect();
        let with = e.corotated(&reference, &v).unwrap().forces;
        let none = plain.corotated(&reference, &rest).unwrap().forces;
        // At the reference the rotation is the identity, so the force is
        // -(beta K + alpha m) v.
        let n = kind.dofs();
        let k = e.stiffness();
        let mass = e.lumped_node_mass();
        for (i, f) in with.iter().enumerate() {
            for a in 0..3 {
                let kv: f64 = (0..n)
                    .map(|c| k[(3 * i + a) * n + c] * coordinates(v[c / 3])[c % 3])
                    .sum();
                let expected = -(0.013 * kv + 0.7 * mass * coordinates(v[i])[a]);
                assert!(
                    (coordinates(*f)[a] - expected).abs() < 1e-10,
                    "{kind:?} {i} {a}"
                );
                assert!(coordinates(none[i])[a].abs() < 1e-10);
            }
        }
        // The matrix with unit factors equals K + R + M terms.
        let h = e.krm(&reference, 1., 1., 1.).unwrap();
        for r in 0..n {
            let diagonal = (1. + 0.7) * mass;
            let expected = (1. + 0.013) * k[r * n + r] + diagonal;
            assert!((h[r * n + r] - expected).abs() < 1e-9);
        }
    }
}

#[test]
fn gravity_distribution_depends_on_the_element() {
    let g = Vec3::new(0., 0., -9.81);
    let e8 = element(Kind::Hexa8, &box_nodes(Kind::Hexa8, Vec3::new(1., 2., 0.5)));
    let e20 = element(
        Kind::Hexa20,
        &box_nodes(Kind::Hexa20, Vec3::new(1., 2., 0.5)),
    );
    let weight = e8.mass() * g.z;
    for points in 1..=3 {
        for e in [&e8, &e20] {
            let total = e
                .gravity_forces(g, points)
                .unwrap()
                .iter()
                .fold(Vec3::ZERO, |a, &b| a + b);
            assert!((total.z - weight).abs() < 1e-10, "{points}");
        }
    }
    for f in e8.gravity_forces(g, 1).unwrap() {
        assert!((f.z - weight / 8.).abs() < 1e-12);
    }
    let f20 = e20.gravity_forces(g, 1).unwrap();
    for (i, f) in f20.iter().enumerate() {
        let share = if i < 8 { -0.25 } else { 0.25 };
        assert!((f.z - share * weight).abs() < 1e-10, "node {i}");
    }
    assert!(e20.gravity_forces(g, 0).is_err());
    assert_eq!(
        Element::new(
            Kind::Hexa8,
            &box_nodes(Kind::Hexa8, Vec3::new(1., 1., 1.)),
            Material::new(1., 0.3, 0.).unwrap(),
            None
        )
        .unwrap()
        .gravity_forces(g, 2)
        .unwrap(),
        vec![Vec3::ZERO; 8]
    );
}

#[test]
fn face_pressure_totals_depend_on_the_jacobian_convention() {
    let e = element(Kind::Hexa8, &box_nodes(Kind::Hexa8, Vec3::new(2., 3., 5.)));
    let positions = e.reference().to_vec();
    // Face 5 is the z = 5 face, with outward normal +Z; face 0 is z = 0.
    let areas = [6., 10., 15., 10., 15., 6.];
    for (face, area) in areas.into_iter().enumerate() {
        for points in 1..=3 {
            let exact: Vec3 = e
                .face_pressure(face, &positions, 2., points, Jacobian::Exact)
                .unwrap()
                .into_iter()
                .fold(Vec3::ZERO, |a, b| a + b);
            let chrono: Vec3 = e
                .face_pressure(face, &positions, 2., points, Jacobian::Chrono)
                .unwrap()
                .into_iter()
                .fold(Vec3::ZERO, |a, b| a + b);
            assert!((exact.norm() - 2. * area).abs() < 1e-11, "face {face}");
            assert!((chrono.norm() - 8. * area).abs() < 1e-11, "face {face}");
        }
    }
    // Face 5 is pushed in the -Z direction for positive pressure when the
    // corner order 4, 5, 6, 7 gives a +Z normal.
    let f = e
        .face_pressure(5, &positions, 1., 2, Jacobian::Exact)
        .unwrap();
    assert!(f[4..].iter().all(|v| v.z < 0.));
    assert!(e
        .face_pressure(6, &positions, 1., 2, Jacobian::Exact)
        .is_err());
    assert!(e
        .face_pressure(0, &positions, f64::NAN, 2, Jacobian::Exact)
        .is_err());
    assert!(e
        .face_pressure(0, &positions, 1., 0, Jacobian::Exact)
        .is_err());
}

#[test]
fn invalid_input_is_rejected() {
    let good = box_nodes(Kind::Hexa8, Vec3::new(1., 1., 1.));
    let m = material();
    assert_eq!(
        Element::new(Kind::Hexa8, &good[..7], m, None).unwrap_err(),
        Error::InvalidGeometry
    );
    let mut bad = good.clone();
    bad[3].x = f64::NAN;
    assert_eq!(
        Element::new(Kind::Hexa8, &bad, m, None).unwrap_err(),
        Error::InvalidGeometry
    );
    assert_eq!(
        Element::new(Kind::Hexa8, &good, m, Some(5)).unwrap_err(),
        Error::InvalidRule
    );
    // Swap two corners: the Jacobian turns negative.
    let mut inverted = good.clone();
    inverted.swap(0, 4);
    inverted.swap(1, 5);
    inverted.swap(2, 6);
    inverted.swap(3, 7);
    assert_eq!(
        Element::new(Kind::Hexa8, &inverted, m, None).unwrap_err(),
        Error::Degenerate
    );
    for (young, poisson, density) in [
        (0., 0.3, 1.),
        (1., 0.5, 1.),
        (1., -1., 1.),
        (1., 0.3, -1.),
        (f64::NAN, 0.3, 1.),
    ] {
        assert_eq!(
            Material::new(young, poisson, density).unwrap_err(),
            Error::InvalidMaterial
        );
    }
    let e = Element::new(Kind::Hexa8, &good, m, None).unwrap();
    assert_eq!(e.rotation(&good[..3]).unwrap_err(), Error::InvalidInput);
    assert_eq!(
        e.krm(&good, f64::INFINITY, 0., 0.).unwrap_err(),
        Error::InvalidInput
    );
    assert_eq!(
        e.corotated(&good, &good[..2]).unwrap_err(),
        Error::InvalidInput
    );
}

#[test]
fn reduced_rules_keep_the_volume() {
    for kind in KINDS {
        let reference = box_nodes(kind, Vec3::new(1., 1., 1.));
        for points in [kind.reduced_points(), kind.default_points(), 64] {
            let e = Element::new(kind, &reference, material(), Some(points)).unwrap();
            assert!((e.volume() - 1.).abs() < 1e-12, "{kind:?} {points}");
        }
    }
}

fn beam(kind: Kind, elements: usize) -> Mesh {
    let mut mesh = Mesh::new(Vec3::new(0., 0., -9.81)).unwrap();
    let steps = if kind == Kind::Hexa8 { 1 } else { 2 };
    let (nx, ny, nz) = (elements * steps, steps, steps);
    let mut ids = std::collections::BTreeMap::new();
    for i in 0..=nx {
        for j in 0..=ny {
            for k in 0..=nz {
                let odd = [i, j, k].iter().filter(|&&v| v % 2 == 1).count();
                if kind == Kind::Hexa20 && odd > 1 {
                    continue;
                }
                let p = Vec3::new(
                    i as f64 / steps as f64,
                    j as f64 / steps as f64,
                    k as f64 / steps as f64,
                );
                ids.insert((i, j, k), mesh.add_node(skew(p), i == 0).unwrap());
            }
        }
    }
    let m = Material::new(2.0e7, 0.3, 1.)
        .unwrap()
        .with_damping(Rayleigh {
            alpha: 0.1,
            beta: 0.002,
        })
        .unwrap();
    for e in 0..elements {
        let nodes: Vec<usize> = (0..kind.nodes())
            .map(|n| {
                let s = SIGNS[n];
                let base = [e * steps, 0, 0];
                let at =
                    |a: usize| (base[a] as i32 + steps as i32 * (1 + i32::from(s[a])) / 2) as usize;
                ids[&(at(0), at(1), at(2))]
            })
            .collect();
        mesh.add_element(kind, &nodes, m, None).unwrap();
    }
    mesh
}

#[test]
fn static_and_transient_beam_solves_are_consistent() {
    for kind in KINDS {
        let mut mesh = beam(kind, 2);
        let tip = (0..mesh.node_count())
            .filter(|&i| mesh.position(i).unwrap().x > 2.5)
            .collect::<Vec<_>>();
        for &i in &tip {
            mesh.set_load(i, Vec3::new(0., 0.01, -0.02)).unwrap();
        }
        let before = mesh.position(*tip.last().unwrap()).unwrap();
        let mut stat = mesh.clone();
        stat.solve_static_linear().unwrap();
        let after = stat.position(*tip.last().unwrap()).unwrap();
        assert!(after.z < before.z, "{kind:?} the tip sinks");
        // Equilibrium residual of the linear step is second order in the displacement.
        let residual = stat.forces().unwrap();
        let free: f64 = (0..stat.node_count())
            .filter(|&i| stat.position(i).unwrap().x > 0.9)
            .map(|i| residual[i].norm())
            .fold(0., f64::max);
        assert!(free < 5e-3, "{kind:?} residual {free}");
        // Fixed nodes carry the reaction: internal forces balance, so all the forces sum to the loads and weight.
        let sum = residual.iter().fold(Vec3::ZERO, |s, &f| s + f);
        let mass: f64 = stat.node_masses().iter().sum();
        let applied =
            Vec3::new(0., 0.01, -0.02) * tip.len() as f64 + Vec3::new(0., 0., -9.81) * mass;
        assert!(
            (sum - applied).norm() < 1e-9 * applied.norm(),
            "{kind:?} {sum:?} {applied:?}"
        );
        for _ in 0..4 {
            mesh.step_chrono_implicit(0.01).unwrap();
        }
        assert!((mesh.time() - 0.04).abs() < 1e-15);
        let moved = mesh.position(*tip.last().unwrap()).unwrap();
        assert!(moved.z < before.z && mesh.velocity(*tip.last().unwrap()).unwrap().z < 0.);
        for i in 0..mesh.node_count() {
            if mesh.position(i).unwrap().x < 0.01 {
                assert_eq!(mesh.velocity(i).unwrap(), Vec3::ZERO);
            }
        }
    }
}

#[test]
fn mesh_rejections_leave_the_mesh_unchanged() {
    let mut mesh = Mesh::new(Vec3::ZERO).unwrap();
    for p in box_nodes(Kind::Hexa8, Vec3::new(1., 1., 1.)) {
        mesh.add_node(p, false).unwrap();
    }
    let m = material();
    let ids: Vec<usize> = (0..8).collect();
    assert!(mesh.add_element(Kind::Hexa8, &ids[..7], m, None).is_err());
    let mut repeated = ids.clone();
    repeated[7] = 0;
    assert!(mesh.add_element(Kind::Hexa8, &repeated, m, None).is_err());
    assert!(mesh.add_element(Kind::Hexa8, &ids, m, Some(3)).is_err());
    assert_eq!(mesh.element_count(), 0);
    assert!(mesh
        .add_node(Vec3::new(f64::INFINITY, 0., 0.), false)
        .is_err());
    assert_eq!(mesh.node_count(), 8);
    mesh.add_element(Kind::Hexa8, &ids, m, None).unwrap();
    assert!(mesh.set_load(8, Vec3::X).is_err());
    assert!(mesh.set_load(0, Vec3::new(f64::NAN, 0., 0.)).is_err());
    assert!(mesh.step_chrono_implicit(0.).is_err());
    assert!(Mesh::new(Vec3::new(f64::NAN, 0., 0.)).is_err());
    // A free mesh under an unbalanced load moves rigidly in a transient step: the momentum grows by F dt.
    for i in 0..8 {
        mesh.set_load(i, Vec3::X).unwrap();
    }
    let mut free = mesh.clone();
    free.step_chrono_implicit(0.01).unwrap();
    let mass = free.node_masses();
    let momentum: f64 = (0..8).map(|i| mass[i] * free.velocity(i).unwrap().x).sum();
    assert!((momentum - 8. * 0.01).abs() < 1e-12, "{momentum}");
    // Its static solve has no equilibrium: the rigid modes leave a residual of the order of the load.
    let before = mesh.clone();
    assert_eq!(mesh.solve_static_linear().unwrap_err(), Error::SolveFailed);
    assert_eq!(mesh.position(0), before.position(0));
    // A self-balanced load has equilibria, and the solve returns one of them.
    let mut balanced = mesh.clone();
    for i in 0..8 {
        balanced
            .set_load(i, Vec3::X * if i % 2 == 0 { 1. } else { -1. })
            .unwrap();
    }
    assert!(balanced.solve_static_linear().is_ok());
    // A mesh without a free node has nothing to solve.
    let mut fixed = Mesh::new(Vec3::ZERO).unwrap();
    fixed.add_node(Vec3::ZERO, true).unwrap();
    assert_eq!(
        fixed.solve_static_linear().unwrap_err(),
        Error::InvalidInput
    );
    assert_eq!(
        fixed.step_chrono_implicit(0.01).unwrap_err(),
        Error::InvalidInput
    );
}

#[test]
fn slender_static_solves_are_not_taken_for_mechanisms() {
    // A cantilever of cubes with a tip force: the rounding of one solve grows with (L / h)^3 and passes the residual
    // limit of the static solve at 1,000 cubes, though the solution is good. The deflection keeps the L^3 of 400.
    let tip = |n: usize, supported: bool| {
        let mut m = Mesh::new(Vec3::ZERO).unwrap();
        for i in 0..=n {
            for (y, z) in [(0., 0.), (1., 0.), (1., 1.), (0., 1.)] {
                m.add_node(Vec3::new(i as f64, y, z), supported && i == 0)
                    .unwrap();
            }
        }
        for i in 0..n {
            let (a, b) = (4 * i, 4 * i + 4);
            let ids = [a, b, b + 1, a + 1, a + 3, b + 3, b + 2, a + 2];
            m.add_element(
                Kind::Hexa8,
                &ids,
                Material::new(2e11, 0.3, 7800.).unwrap(),
                None,
            )
            .unwrap();
        }
        for k in 0..4 {
            m.set_load(4 * n + k, Vec3::new(0., 0., 1e-6)).unwrap();
        }
        m.solve_static_linear()?;
        Ok(m.position(4 * n).unwrap().z)
    };
    let (short, long) = (tip(400, true).unwrap(), tip(1000, true).unwrap());
    let ratio = long / short / 2.5f64.powi(3);
    assert!((ratio - 1.).abs() < 2e-3, "{short:e} {long:e} {ratio}");
    // A free bar under a net force has no equilibrium.
    for n in [1, 2, 7, 50, 1000] {
        assert_eq!(tip(n, false), Err(Error::SolveFailed), "{n}");
    }
}
