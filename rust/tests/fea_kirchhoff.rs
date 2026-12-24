//! Replays src/tests/rust/fea-kirchhoff.sh: the elasticities, the Rayleigh
//! damping and a plasticity law of ChMaterialShellKirchhoff. Each row holds the
//! operation code, the arguments and the outputs of the compiled classes; the
//! operations are listed in the generator.
use chrono_rs::math::Vec3;
use chrono_rs::shell_material::{
    finite_difference_tangent, tangent_columns, tangent_points, KirchhoffElasticity,
    KirchhoffInternalData, KirchhoffMaterial, KirchhoffPlasticity, KirchhoffRayleigh,
    KirchhoffReturnMapping, Matrix6, ELASTOPLASTIC_STEP, STIFFNESS_STEP,
};

// Closed forms: the layer integration of Material::layer and the C++ formulas
// agree to a few ulps of the largest entry of a row.
const CLOSED: f64 = 1e-13;
// Forward differences turn each ulp of a stress into ulp / step; 16 ulps of
// the largest stress of the row over the step bound the difference, far
// below any change of a sign, factor or branch.
fn difference_tolerance(scale: f64, step: f64) -> f64 {
    16. * f64::EPSILON * scale / step
}

/// The plasticity law of the generator.
struct Test;

impl KirchhoffReturnMapping for Test {
    fn return_mapping(
        &self,
        elasticity: &KirchhoffElasticity,
        eps: Vec3,
        kur: Vec3,
        data: &KirchhoffInternalData,
        z_inf: f64,
        z_sup: f64,
        angle: f64,
    ) -> Option<(Vec3, Vec3, KirchhoffInternalData, bool)> {
        let (mut n, mut m) = elasticity.compute_stress(eps, kur, z_inf, z_sup, angle)?;
        let yield_ = 1. + 2. * data.p_strain_acc;
        if n.x > yield_ {
            let excess = n.x - yield_;
            n.x = yield_ + 0.25 * excess;
            m.y *= 0.5;
            let d = KirchhoffInternalData {
                p_strain_acc: data.p_strain_acc + 0.5 * excess,
            };
            return Some((n, m, d, true));
        }
        Some((n, m, *data, false))
    }
}

fn elasticity(e: usize) -> KirchhoffElasticity {
    match e {
        0 => KirchhoffElasticity::isotropic(70., 0.3).unwrap(),
        1 => KirchhoffElasticity::orthotropic(50., 20., 0.25, 8.).unwrap(),
        2 => KirchhoffElasticity::orthotropic_isotropic(40., 0.2).unwrap(),
        _ => {
            let mut g = KirchhoffElasticity::generic();
            let mut m = [[0.; 6]; 6];
            for (i, row) in m.iter_mut().enumerate() {
                for (j, v) in row.iter_mut().enumerate() {
                    *v = 10. * f64::from(u8::from(i == j)) + 0.5 * (i + 1) as f64 - 0.25 * j as f64;
                }
            }
            g.set_ematrix(m).unwrap();
            g
        }
    }
}

fn v3(a: &[f64], i: usize) -> Vec3 {
    Vec3::new(a[i], a[i + 1], a[i + 2])
}
fn push(o: &mut Vec<f64>, v: Vec3) {
    o.extend([v.x, v.y, v.z]);
}
fn flat(m: &Matrix6) -> Vec<f64> {
    m.iter().flatten().copied().collect()
}

/// The outputs and, per output, the forward difference step that produced it (0 for closed forms).
fn run(op: u32, a: &[f64]) -> (Vec<f64>, Vec<f64>) {
    let el = elasticity(a[0] as usize);
    let mut o = Vec::new();
    let mut steps = Vec::new();
    let mark = |o: &Vec<f64>, steps: &mut Vec<f64>, step: f64| steps.resize(o.len(), step);
    match op {
        0..=2 => {
            let (zi, zs, angle, eps, kur) = (a[1], a[2], a[3], v3(a, 4), v3(a, 7));
            match op {
                0 => {
                    let (n, m) = el.compute_stress(eps, kur, zi, zs, angle).unwrap();
                    push(&mut o, n);
                    push(&mut o, m);
                }
                1 => {
                    o = flat(
                        &el.compute_stiffness_matrix(eps, kur, zi, zs, angle)
                            .unwrap(),
                    )
                }
                _ => {
                    o = flat(
                        &el.finite_difference_stiffness(eps, kur, zi, zs, angle)
                            .unwrap(),
                    )
                }
            }
            mark(&o, &mut steps, if op == 2 { STIFFNESS_STEP } else { 0. });
        }
        3 => {
            o = match a[0] as usize {
                0 => vec![el.young_modulus().unwrap(), el.poisson_ratio().unwrap()],
                3 => flat(&el.ematrix().unwrap()),
                _ => vec![
                    el.young_modulus_x().unwrap(),
                    el.young_modulus_y().unwrap(),
                    el.poisson_ratio_xy().unwrap(),
                    el.poisson_ratio_yx().unwrap(),
                    el.shear_modulus_xy().unwrap(),
                ],
            };
            mark(&o, &mut steps, 0.);
        }
        10 => {
            let mut d = KirchhoffRayleigh::new(el, a[1]).unwrap();
            d.set_compiled_quirks(true);
            let mut material = KirchhoffMaterial::new(el, None, Some(d));
            let d = material.damping_mut().unwrap();
            let (la, lb, de, dk) = (v3(a, 2), v3(a, 5), v3(a, 8), v3(a, 11));
            o.push(d.beta());
            for l in [la, lb] {
                let (n, m) = d.compute_stress(de, dk, l.x, l.y, l.z).unwrap();
                push(&mut o, n);
                push(&mut o, m);
            }
            o.extend(flat(
                &d.compute_damping_matrix(de, dk, lb.x, lb.y, lb.z).unwrap(),
            ));
            mark(&o, &mut steps, 0.);
            o.extend(flat(
                &d.finite_difference_damping(de, dk, lb.x, lb.y, lb.z)
                    .unwrap(),
            ));
            mark(&o, &mut steps, STIFFNESS_STEP);
            d.set_beta(2. * a[1]).unwrap();
            o.push(d.beta());
            let (n, m) = d.compute_stress(de, dk, lb.x, lb.y, lb.z).unwrap();
            push(&mut o, n);
            push(&mut o, m);
            mark(&o, &mut steps, 0.);
        }
        20 => {
            let material =
                KirchhoffMaterial::new(el, Some(KirchhoffPlasticity::new(Box::new(Test))), None);
            let (zi, zs, angle, eps, kur) = (a[1], a[2], a[3], v3(a, 4), v3(a, 7));
            let data = KirchhoffInternalData {
                p_strain_acc: a[10],
            };
            let (n, m, new) = material
                .compute_stress(eps, kur, zi, zs, angle, Some(&data))
                .unwrap();
            push(&mut o, n);
            push(&mut o, m);
            o.push(new.unwrap().p_strain_acc);
            let p = material.plasticity().unwrap();
            let plastic = p
                .compute_stress_with_return_mapping(&el, eps, kur, &data, zi, zs, angle)
                .unwrap()
                .3;
            o.push(f64::from(u8::from(plastic)));
            let (n, m, none) = material
                .compute_stress(eps, kur, zi, zs, angle, None)
                .unwrap();
            assert!(none.is_none());
            push(&mut o, n);
            push(&mut o, m);
            mark(&o, &mut steps, 0.);
            o.extend(flat(
                &material
                    .compute_stiffness_matrix(eps, kur, zi, zs, angle, Some(&data))
                    .unwrap(),
            ));
            let direct = p
                .compute_stiffness_matrix_elastoplastic(&el, eps, kur, &data, zi, zs, angle)
                .unwrap();
            assert_eq!(flat(&direct), o[o.len() - 36..]);
            mark(
                &o,
                &mut steps,
                if plastic { ELASTOPLASTIC_STEP } else { 0. },
            );
            o.extend(flat(
                &material
                    .compute_stiffness_matrix(eps, kur, zi, zs, angle, None)
                    .unwrap(),
            ));
            o.extend([p.nr_yield_tolerance, f64::from(p.nr_yield_maxiters)]);
            o.push(p.create_plasticity_data(3).unwrap().len() as f64);
            mark(&o, &mut steps, 0.);
        }
        _ => panic!("operation {op}"),
    }
    (o, steps)
}

#[test]
fn replay_matches_the_compiled_kirchhoff_materials() {
    let rows: Vec<Vec<f64>> = include_str!("fea-kirchhoff.csv")
        .lines()
        .map(|l| l.split(',').map(|x| x.parse().unwrap()).collect())
        .collect();
    let (mut worst, mut worst_fd) = (0f64, 0f64);
    for (line, row) in rows.iter().enumerate() {
        let (op, nargs) = (row[0] as u32, row[1] as usize);
        let (args, expected) = (&row[2..2 + nargs], &row[2 + nargs..]);
        let (got, steps) = run(op, args);
        assert_eq!(got.len(), expected.len(), "row {line} op {op}");
        let scale = expected.iter().fold(1f64, |s, v| s.max(v.abs()));
        for (i, ((g, e), step)) in got.iter().zip(expected).zip(&steps).enumerate() {
            let err = (g - e).abs();
            let tol = if *step == 0. {
                CLOSED * scale
            } else {
                difference_tolerance(scale, *step)
            };
            if *step == 0. {
                worst = worst.max(err / scale);
            } else {
                worst_fd = worst_fd.max(err / scale);
            }
            assert!(
                err <= tol,
                "row {line} op {op} entry {i}: {g} vs {e} (tolerance {tol:e})"
            );
        }
    }
    assert_eq!(rows.len(), 124);
    eprintln!(
        "{} rows, largest relative error {worst:e} closed, {worst_fd:e} differences",
        rows.len()
    );
}

#[test]
fn rayleigh_damping_keeps_the_matrix_of_the_first_layer() {
    // ChMaterialShellKirchhoff.h:342: "its [E] stiffness matrix will be fetched just once for all". The first
    // ComputeStress fills E_const; later layers reuse it, with and without the compiled quirks.
    let el = elasticity(0);
    let (rate, curv) = (Vec3::new(0.1, -0.2, 0.3), Vec3::new(1., 0.5, -0.25));
    let mut plain = KirchhoffRayleigh::new(el, 0.5).unwrap();
    let mut quirk = plain;
    quirk.set_compiled_quirks(true);
    assert!(quirk.compiled_quirks() && !plain.compiled_quirks());
    let first = el
        .compute_stiffness_matrix(Vec3::ZERO, Vec3::ZERO, -0.5, 0.5, 0.)
        .unwrap();
    let offset = el
        .compute_stiffness_matrix(Vec3::ZERO, Vec3::ZERO, 0.0, 0.6, 0.)
        .unwrap();
    // Before any stress the compiled class reads an unset E_const: refused with the quirks; by default the
    // matrix of the layer of the call.
    assert!(quirk
        .compute_damping_matrix(rate, curv, -0.5, 0.5, 0.)
        .is_none());
    let r = plain
        .compute_damping_matrix(rate, curv, 0.0, 0.6, 0.)
        .unwrap();
    assert!((r[0][3] - 0.5 * offset[0][3]).abs() < 1e-15 && r[0][3] != 0.);
    for d in [&mut plain, &mut quirk] {
        d.compute_stress(rate, curv, -0.5, 0.5, 0.).unwrap();
        // The second layer, offset by 0.3 m, gets beta K(first layer): the centred first layer has no
        // membrane-bending coupling, so a pure curvature rate gives no n.
        let (n, m) = d.compute_stress(Vec3::ZERO, Vec3::X, 0.0, 0.6, 0.).unwrap();
        assert_eq!(n, Vec3::ZERO);
        assert!((m.x - 0.5 * first[3][3]).abs() < 1e-12);
        let r = d.compute_damping_matrix(rate, curv, 0.0, 0.6, 0.).unwrap();
        for (row, k) in r.iter().zip(&first) {
            for (a, b) in row.iter().zip(k) {
                assert!((a - 0.5 * b).abs() < 1e-15, "{a} vs {b}");
            }
        }
    }
}

#[test]
fn rejected_inputs_leave_the_materials_unchanged() {
    assert!(KirchhoffElasticity::isotropic(-1., 0.3).is_none());
    assert!(KirchhoffElasticity::isotropic(1., 1.).is_none());
    assert!(KirchhoffElasticity::isotropic(1., -1.).is_none());
    assert!(KirchhoffElasticity::isotropic(f64::NAN, 0.).is_none());
    assert!(KirchhoffElasticity::orthotropic(1., 4., 0.5, 1.).is_none());
    assert!(KirchhoffElasticity::orthotropic(1., 1., 0.2, 0.).is_none());
    // A plane stress law takes Poisson ratios up to 1.
    assert!(KirchhoffElasticity::isotropic(1., 0.6).is_some());
    let el = elasticity(1);
    assert!(el
        .compute_stress(Vec3::X, Vec3::ZERO, 0.2, 0.2, 0.)
        .is_none());
    assert!(el
        .compute_stress(Vec3::X, Vec3::ZERO, 0.4, 0.2, 0.)
        .is_none());
    assert!(el
        .compute_stress(Vec3::new(f64::NAN, 0., 0.), Vec3::ZERO, -0.2, 0.2, 0.)
        .is_none());
    assert!(el
        .compute_stiffness_matrix(Vec3::X, Vec3::ZERO, -0.2, 0.2, f64::INFINITY)
        .is_none());
    assert!(
        el.ematrix().is_none() && el.young_modulus().is_none() && el.young_modulus_x() == Some(50.)
    );
    let mut g = elasticity(3);
    let before = g;
    assert!(g.set_ematrix([[f64::NAN; 6]; 6]).is_none());
    assert_eq!(g, before);
    assert!(KirchhoffElasticity::default().ematrix().unwrap()[2][2] == 1.);
    let mut iso = elasticity(0);
    assert!(iso.set_ematrix([[0.; 6]; 6]).is_none());
    assert!(KirchhoffRayleigh::new(el, -1.).is_none());
    let mut d = KirchhoffRayleigh::new(el, 0.1).unwrap();
    let saved = d;
    assert!(d.set_beta(f64::NAN).is_none());
    assert!(d
        .compute_stress(Vec3::X, Vec3::ZERO, 0.3, 0.1, 0.)
        .is_none());
    assert!(d
        .finite_difference_damping(Vec3::X, Vec3::ZERO, 0.3, 0.1, 0.)
        .is_none());
    assert_eq!(d, saved);
    let p = KirchhoffPlasticity::new(Box::new(Test));
    let data = KirchhoffInternalData {
        p_strain_acc: f64::NAN,
    };
    assert!(p
        .compute_stress_with_return_mapping(&el, Vec3::X, Vec3::ZERO, &data, -0.1, 0.1, 0.)
        .is_none());
    assert!(p.create_plasticity_data((1 << 20) + 1).is_none());
    assert_eq!(p.create_plasticity_data(1 << 20).unwrap().len(), 1 << 20);
    // The material: setters and getters.
    let mut material = KirchhoffMaterial::new(el, None, None);
    assert!(material.plasticity().is_none() && material.damping().is_none());
    material.set_plasticity(Some(KirchhoffPlasticity::new(Box::new(Test))));
    material.set_damping(Some(d));
    material.set_elasticity(elasticity(2));
    assert_eq!(material.elasticity(), &elasticity(2));
    assert_eq!(material.damping(), Some(&d));
    assert!(material.plasticity().is_some());
    // The forward difference pieces compose into finite_difference_tangent.
    let strain = [0.1, 0.2, 0.3, 0.4, 0.5, 0.6];
    let points = tangent_points(&strain, 0.5);
    // Each component goes up and down in place: the earlier ones carry their rounding.
    assert_eq!(
        points[2],
        [0.1 + 0.5 - 0.5, 0.2 + 0.5 - 0.5, 0.8, 0.4, 0.5, 0.6]
    );
    let law = |s: &[f64; 6]| Some(s.map(|v| 3. * v));
    let k = finite_difference_tangent(law, &strain, 0.5).unwrap();
    assert_eq!(
        k,
        tangent_columns(
            &law(&strain).unwrap(),
            &points.map(|p| law(&p).unwrap()),
            0.5
        )
        .unwrap()
    );
    assert!((k[4][4] - 3.).abs() < 1e-15 && k[4][3] == 0.);
    assert!(tangent_columns(&[0.; 6], &[[f64::NAN; 6]; 6], 0.5).is_none());
    assert_eq!(KirchhoffInternalData::default().p_strain_acc, 0.);
}
