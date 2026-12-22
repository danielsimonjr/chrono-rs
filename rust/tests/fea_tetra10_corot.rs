//! ChElementTetraCorot_10 against the compiled Chrono class
//! (`fea-tetra10-corot.sh`), with the eight-digit Gauss rule that Chrono
//! types (`compiled_quirks`). Every group is compared relative to its
//! largest entry: `|a - b| <= 1e-11 max|B|`. The rotation comes from a polar
//! iteration that stops at a relative change of 1e-6, so a different but
//! equally valid rounding of F can shift it by the square of that change;
//! the same bound covers it.
use chrono_rs::{
    math::Vec3,
    tetra10::{shape_functions, Corotational, Material},
};

const TOLERANCE: f64 = 1e-11;

fn points(v: &[f64]) -> [Vec3; 10] {
    std::array::from_fn(|i| Vec3::new(v[3 * i], v[3 * i + 1], v[3 * i + 2]))
}

#[test]
fn tetra10_corotational_matches_chrono() {
    let rows: Vec<Vec<f64>> = include_str!("fea-tetra10-corot.csv")
        .lines()
        .map(|l| l.split(',').map(|v| v.parse().unwrap()).collect())
        .collect();
    assert_eq!(rows.len(), 15);
    let (mut compared, mut worst) = (0usize, 0f64);
    // Strains, stresses and forces of an element at rest are rounding noise
    // around zero: compare them against a strain of 1e-4 and the matching
    // stress E 1e-4 and force E L² 1e-4 (L = V^(1/3)).
    let mut group = |label: &str, actual: &[f64], expected: &[f64], floor: f64| {
        assert_eq!(actual.len(), expected.len());
        let scale = expected.iter().fold(floor, |a, b| a.max(b.abs()));
        for (a, b) in actual.iter().zip(expected) {
            let error = (a - b).abs() / scale;
            compared += 1;
            worst = worst.max(error);
            assert!(error <= TOLERANCE, "{label}: {a} vs {b} (scale {scale})");
        }
    };
    let (mut element, mut young) = (None, 0.);
    for row in &rows {
        if row[0] == 0. {
            assert_eq!(row.len(), 979);
            let material = Material {
                young: row[2],
                poisson: row[3],
                density: row[4],
                rayleigh_alpha: row[5],
                rayleigh_beta: row[6],
            };
            let e = Corotational::new(points(&row[7..37]), material, true).unwrap();
            group("volume", &[e.volume()], &row[37..38], 0.);
            group("K", e.stiffness(), &row[38..938], 0.);
            group("N", &shape_functions(0.2, 0.3, 0.1), &row[938..948], 0.);
            let (q, det) = e.load(0.2, 0.3, 0.1, Vec3::new(1., -2., 3.)).unwrap();
            group("Qi", &q, &row[948..978], 0.);
            group("detJ", &[det], &row[978..979], 0.);
            young = row[2];
            element = Some(e);
            continue;
        }
        assert_eq!(row.len(), 1026);
        let e = element.as_ref().unwrap();
        let (p, v) = (points(&row[3..33]), points(&row[33..63]));
        let label = format!("case {} state {}", row[1], row[2]);
        let a = e.rotation(&p).unwrap();
        group(&format!("{label} A"), a.as_flattened(), &row[63..72], 0.);
        group(
            &format!("{label} Fi"),
            &e.internal_forces(&p, &v).unwrap(),
            &row[72..102],
            young * e.volume().powf(2. / 3.) * 1e-4,
        );
        group(
            &format!("{label} H"),
            &e.krm(&p, 0.5, 0.3, 2.).unwrap(),
            &row[102..1002],
            0.,
        );
        for (k, z) in [
            [0.58541020, 0.1381966, 0.1381966, 0.1381966],
            [0., 0.5, 0.5, 0.],
        ]
        .iter()
        .enumerate()
        {
            let (strain, stress) = e.strain_stress(&p, *z).unwrap();
            let at = 1002 + 12 * k;
            group(&format!("{label} strain"), &strain, &row[at..at + 6], 1e-4);
            group(
                &format!("{label} stress"),
                &stress,
                &row[at + 6..at + 12],
                young * 1e-4,
            );
        }
    }
    println!("tetra10 corotational: {compared} values compared, largest scaled error {worst:e}");
}

fn curved() -> [Vec3; 10] {
    let c = [
        Vec3::new(0.1, -0.2, 0.05),
        Vec3::new(1.3, 0.1, -0.1),
        Vec3::new(0.2, 0.9, 0.15),
        Vec3::new(0.35, 0.25, 1.1),
    ];
    let edges = [(0, 1), (1, 2), (0, 2), (0, 3), (1, 3), (2, 3)];
    std::array::from_fn(|i| {
        if i < 4 {
            c[i]
        } else {
            let (a, b) = edges[i - 4];
            (c[a] + c[b]) * 0.5 + Vec3::new(0.02, -0.015, 0.01) * ((i % 3) as f64 - 1.)
        }
    })
}

const STEEL: Material = Material {
    young: 2e9,
    poisson: 0.3,
    density: 7800.,
    rayleigh_alpha: 0.,
    rayleigh_beta: 0.,
};

#[test]
fn isoparametric_element_passes_the_patch_test_where_the_compiled_one_does_not() {
    // Symmetric affine field: the polar rotation is the identity and the
    // strain is exact everywhere in an isoparametric element.
    let x = curved();
    let g = [
        [0.01, 0.002, -0.001],
        [0.002, -0.004, 0.003],
        [-0.001, 0.003, 0.006],
    ];
    let p = x.map(|v| {
        v + Vec3::new(
            g[0][0] * v.x + g[0][1] * v.y + g[0][2] * v.z,
            g[1][0] * v.x + g[1][1] * v.y + g[1][2] * v.z,
            g[2][0] * v.x + g[2][1] * v.y + g[2][2] * v.z,
        )
    });
    let exact = [
        g[0][0],
        g[1][1],
        g[2][2],
        2. * g[0][1],
        2. * g[1][2],
        2. * g[0][2],
    ];
    let z = [0.4, 0.3, 0.2, 0.1];
    let true_element = Corotational::new(x, STEEL, false).unwrap();
    let a = true_element.rotation(&p).unwrap();
    for (i, row) in a.iter().enumerate() {
        for (j, v) in row.iter().enumerate() {
            assert!((v - f64::from(u8::from(i == j))).abs() < 1e-12);
        }
    }
    let (strain, stress) = true_element.strain_stress(&p, z).unwrap();
    for (s, e) in strain.iter().zip(exact) {
        assert!((s - e).abs() < 1e-14, "{s} vs {e}");
    }
    // Hooke's law with the Lamé constants of E and nu: engineering shear
    // strains, so the shear stress is mu times the strain.
    let (young, nu) = (STEEL.young, STEEL.poisson);
    let lambda = young * nu / ((1. + nu) * (1. - 2. * nu));
    let mu = young / (2. * (1. + nu));
    let trace = exact[0] + exact[1] + exact[2];
    let hooke: [f64; 6] = std::array::from_fn(|i| {
        if i < 3 {
            lambda * trace + 2. * mu * exact[i]
        } else {
            mu * exact[i]
        }
    });
    for (s, e) in stress.iter().zip(hooke) {
        assert!((s - e).abs() < 1e-13 * young * 0.01, "{s} vs {e}");
    }
    // Chrono's integer-division Jacobian (and its use of the current shape)
    // breaks the patch test of a curved element: the largest strain error is
    // 7.8e-5, about 0.8 % of the largest strain 0.01.
    let compiled = Corotational::new(x, STEEL, true).unwrap();
    let (strain, _) = compiled.strain_stress(&p, z).unwrap();
    let error = strain
        .iter()
        .zip(exact)
        .fold(0f64, |m, (s, e)| m.max((s - e).abs()));
    assert!(error > 5e-5, "{error}");
}

// Largest |K u| over the 30 rows, relative to max|K| max|u|.
fn rigid_residual(stiffness: &[f64], u: &[f64; 30]) -> f64 {
    let k_max = stiffness.iter().fold(0f64, |m, v| m.max(v.abs()));
    let u_max = u.iter().fold(0f64, |m, v| m.max(v.abs()));
    (0..30)
        .map(|i| {
            (0..30)
                .map(|j| stiffness[i * 30 + j] * u[j])
                .sum::<f64>()
                .abs()
        })
        .fold(0f64, f64::max)
        / (k_max * u_max)
}

#[test]
fn isoparametric_stiffness_of_a_curved_element_has_the_rigid_null_space() {
    // Three translations and three infinitesimal rotations u = w x X carry
    // no strain, so K u = 0 for every node of a curved element. The compiled
    // Jacobian breaks this for the rotations.
    let x = curved();
    let exact = Corotational::new(x, STEEL, false).unwrap();
    let compiled = Corotational::new(x, STEEL, true).unwrap();
    let mut worst_compiled = 0f64;
    for axis in [Vec3::X, Vec3::Y, Vec3::Z] {
        let translation: [f64; 30] = std::array::from_fn(|i| [axis.x, axis.y, axis.z][i % 3]);
        let rotation: [f64; 30] = std::array::from_fn(|i| {
            let w = axis.cross(x[i / 3]);
            [w.x, w.y, w.z][i % 3]
        });
        for u in [&translation, &rotation] {
            let r = rigid_residual(exact.stiffness(), u);
            assert!(r < 1e-14, "{axis:?}: {r:e}");
        }
        assert!(rigid_residual(compiled.stiffness(), &translation) < 1e-14);
        worst_compiled = worst_compiled.max(rigid_residual(compiled.stiffness(), &rotation));
    }
    assert!(worst_compiled > 1e-4, "{worst_compiled:e}");
}

#[test]
fn straight_elements_agree_up_to_the_eight_digit_rule() {
    let c = [Vec3::ZERO, Vec3::X, Vec3::Y, Vec3::Z];
    let edges = [(0, 1), (1, 2), (0, 2), (0, 3), (1, 3), (2, 3)];
    let x: [Vec3; 10] = std::array::from_fn(|i| {
        if i < 4 {
            c[i]
        } else {
            (c[edges[i - 4].0] + c[edges[i - 4].1]) * 0.5
        }
    });
    let exact = Corotational::new(x, STEEL, false).unwrap();
    let compiled = Corotational::new(x, STEEL, true).unwrap();
    let scale = exact.stiffness().iter().fold(0f64, |m, v| m.max(v.abs()));
    let error = exact
        .stiffness()
        .iter()
        .zip(compiled.stiffness())
        .fold(0f64, |m, (a, b)| m.max((a - b).abs()));
    assert!(
        error / scale < 1e-7 && error / scale > 1e-12,
        "{}",
        error / scale
    );
}

#[test]
fn corotational_tetra10_rejects_invalid_input() {
    let x = curved();
    let bad = |m: Material| Corotational::new(x, m, false).is_err();
    assert!(bad(Material {
        poisson: 0.5,
        ..STEEL
    }));
    assert!(bad(Material {
        young: -1.,
        ..STEEL
    }));
    assert!(bad(Material {
        density: 0.,
        ..STEEL
    }));
    assert!(bad(Material {
        rayleigh_alpha: -0.1,
        ..STEEL
    }));
    assert!(bad(Material {
        rayleigh_beta: f64::NAN,
        ..STEEL
    }));
    let mut flat = x;
    flat[3] = flat[0];
    assert!(Corotational::new(flat, STEEL, false).is_err());
    let e = Corotational::new(x, STEEL, false).unwrap();
    let mut p = x;
    p[2].x = f64::NAN;
    assert!(e.rotation(&p).is_err());
    assert!(e.krm(&x, f64::INFINITY, 0., 0.).is_err());
    assert!(e
        .internal_forces(&x, &[Vec3::new(f64::NAN, 0., 0.); 10])
        .is_err());
    assert!(e.strain_stress(&x, [0.5, 0.5, 0.5, 0.5]).is_err());
    // The compiled B matrix takes any finite volume coordinates, but no
    // value that is not finite, and never returns one.
    let compiled = Corotational::new(x, STEEL, true).unwrap();
    for z in [
        [f64::NAN, 0., 0., 1.],
        [0., f64::INFINITY, 0., 0.],
        [1e300, 1e300, -1e300, 0.],
    ] {
        assert!(compiled.strain_stress(&x, z).is_err(), "{z:?}");
    }
    assert!(compiled.strain_stress(&x, [0.4, 0.3, 0.2, 0.1]).is_ok());
    assert!(e.load(0.1, 0.1, f64::NAN, Vec3::X).is_none());
    // At rest in the reference the forces vanish.
    let f = e.internal_forces(&x, &[Vec3::ZERO; 10]).unwrap();
    assert!(f.iter().all(|v| v.abs() < 1e-3), "{f:?}");
}
