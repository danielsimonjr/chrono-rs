//! Sparse nodal response against independent dense tetrahedral assembly.
use chrono_rs::{
    harmonic,
    math::Vec3,
    mesh_io::{HarmonicOptions, MeshData},
    solid_modes, tetra10,
};

const OPTIONS: HarmonicOptions = HarmonicOptions {
    young: 210_000.,
    poisson: 0.27,
    density: 1000.,
    frequency: 3.75,
    alpha: 0.7,
    beta: 0.002,
    max_entries: 10_000,
};

fn free_components(forces: &[Vec3], fixed: &[bool]) -> Vec<f64> {
    forces
        .iter()
        .zip(fixed)
        .filter(|(_, clamped)| !**clamped)
        .flat_map(|(v, _)| [v.x, v.y, v.z])
        .collect()
}

fn compare(mesh: &MeshData, fixed: &[bool], k: &[f64], m: &[f64]) {
    let factor = mesh.factor_harmonic(fixed, OPTIONS).unwrap();
    let n = mesh.points.len();
    let dense = |load: &[Vec3]| {
        harmonic::solve(
            k,
            m,
            &free_components(load, fixed),
            OPTIONS.frequency,
            OPTIONS.alpha,
            OPTIONS.beta,
        )
        .unwrap()
    };

    // Loads include nonzero entries on the supports. They must not affect
    // the free solution and all clamped displacements must remain zero.
    let f: Vec<_> = (0..n).map(|i| Vec3::new(1. + i as f64, -2., 3.)).collect();
    let g: Vec<_> = (0..n).map(|i| Vec3::new(-4., 0.5 * i as f64, 1.)).collect();
    let zero = vec![Vec3::ZERO; n];
    for (real, imag) in [(&f, &g), (&zero, &f), (&g, &zero)] {
        let a = dense(real);
        let b = dense(imag);
        // For symmetric K and M, Aᴴ = conjugate(A). The dense reference
        // accepts real loads, so superpose two solves with the proper phase.
        for (sign, (u, v)) in [
            (1., factor.solve(real, imag).unwrap()),
            (-1., factor.solve_adjoint(real, imag).unwrap()),
        ] {
            assert_eq!((u.len(), v.len()), (n, n));
            for (i, &clamped) in fixed.iter().enumerate() {
                if clamped {
                    assert_eq!((u[i], v[i]), (Vec3::ZERO, Vec3::ZERO));
                }
            }
            let re = free_components(&u, fixed);
            let im = free_components(&v, fixed);
            for i in 0..re.len() {
                let expected_re = a.real[i] - sign * b.imaginary[i];
                let expected_im = b.real[i] + sign * a.imaginary[i];
                let error = (re[i] - expected_re).hypot(im[i] - expected_im);
                assert!(
                    error < 1e-13 + 1e-10 * expected_re.hypot(expected_im),
                    "DOF {i}, phase sign {sign}: complex error {error}"
                );
            }
        }
    }
}

#[test]
fn four_node_elements_accumulate_at_shared_free_nodes() {
    let mesh = MeshData {
        points: vec![
            Vec3::ZERO,
            Vec3::new(0.2, 0.25, 1.),
            Vec3::X,
            Vec3::Y,
            Vec3::new(1., 1., 1.),
        ],
        tetrahedra: vec![[0, 2, 3, 1], [2, 4, 3, 1]],
        ..MeshData::default()
    };
    let fixed = [true, false, true, true, false];
    let elements: Vec<_> = mesh
        .tetrahedra
        .iter()
        .map(|&nodes| solid_modes::Element {
            nodes,
            young: OPTIONS.young,
            poisson: OPTIONS.poisson,
            density: OPTIONS.density,
        })
        .collect();
    let (k, m) = solid_modes::assemble(&mesh.points, &fixed, &elements).unwrap();
    compare(&mesh, &fixed, &k, &m);
}

#[test]
fn ten_node_element_preserves_midside_dofs_and_consistent_mass() {
    let mut points = vec![Vec3::ZERO, Vec3::X, Vec3::Y, Vec3::new(0.2, 0.25, 1.)];
    for (a, b) in [(0, 1), (1, 2), (2, 0), (0, 3), (1, 3), (2, 3)] {
        points.push((points[a] + points[b]) * 0.5);
    }
    let nodes = [0, 1, 2, 3, 4, 5, 6, 7, 8, 9];
    let fixed: Vec<_> = points.iter().map(|p| p.z == 0.).collect();
    let mesh = MeshData {
        points,
        quadratic: vec![nodes],
        ..MeshData::default()
    };
    let element = tetra10::Element {
        nodes,
        young: OPTIONS.young,
        poisson: OPTIONS.poisson,
        density: OPTIONS.density,
    };
    let (k, m) = tetra10::assemble(&mesh.points, &fixed, &[element]).unwrap();
    compare(&mesh, &fixed, &k, &m);
}

#[test]
fn invalid_constraints_and_loads_leave_valid_factors_usable() {
    let mesh = MeshData {
        points: vec![Vec3::ZERO, Vec3::X, Vec3::Y, Vec3::Z],
        tetrahedra: vec![[0, 1, 2, 3]],
        ..MeshData::default()
    };
    for fixed in [&[false; 4][..], &[true; 4], &[true, false]] {
        assert!(mesh.factor_harmonic(fixed, OPTIONS).is_err());
    }
    let fixed = [true, true, true, false];
    assert!(mesh
        .factor_harmonic(
            &fixed,
            HarmonicOptions {
                max_entries: 1,
                ..OPTIONS
            }
        )
        .is_err());
    let factor = mesh.factor_harmonic(&fixed, OPTIONS).unwrap();
    let zero = [Vec3::ZERO; 4];
    assert!(factor.solve(&zero[..3], &zero).is_err());
    assert!(factor.solve_adjoint(&zero, &zero[..3]).is_err());
    let mut bad = zero;
    bad[3].x = f64::NAN;
    assert!(factor.solve(&zero, &bad).is_err());
    assert!(factor.solve_adjoint(&bad, &zero).is_err());
    let (re, im) = factor.solve(&zero, &zero).unwrap();
    assert_eq!(re, zero);
    assert_eq!(im, zero);
}
