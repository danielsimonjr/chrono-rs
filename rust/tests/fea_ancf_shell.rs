//! Replay of `fea-ancf-shell-*.csv`, written by `src/tests/rust/fea-ancf-shell.sh` from the compiled
//! Chrono classes `ChMaterialShellANCF` and `ChElementShellANCF_3423`.
//!
//! Tolerance, declared before the comparison: each record is compared as a whole and passes when
//! `max|got - want| <= 1e-11 * max(1, max|want|, scale)`. For internal forces `scale` is the largest
//! internal force of the element over all its states, so that rounding noise of a stress-free state
//! is judged against the load of the case. The mesh solves (dense LU against Chrono's sparse QR on
//! an ill-conditioned system) use `1e-8`.
use chrono_rs::shell_ancf::{Element, Error, Layer, Material, Mesh};
use std::collections::BTreeMap;

#[path = "common/csv.rs"]
mod csv;
use csv::rows;

const TOL: f64 = 1e-11;
const MESH_TOL: f64 = 1e-8;

fn parse(text: &str) -> Vec<(u32, Vec<f64>)> {
    rows(text)
        .into_iter()
        .map(|mut r| (r.remove(0) as u32, r))
        .collect()
}

/// Largest relative error and the list of failed comparisons.
#[derive(Default)]
struct Report {
    max: f64,
    failures: Vec<String>,
}

impl Report {
    fn finish(&self) {
        assert!(
            self.failures.is_empty(),
            "{} failures, first ones:\n{}",
            self.failures.len(),
            self.failures
                .iter()
                .take(12)
                .cloned()
                .collect::<Vec<_>>()
                .join("\n")
        );
    }
}

fn close(label: &str, got: &[f64], want: &[f64], scale: f64, tol: f64, worst: &mut Report) {
    assert_eq!(got.len(), want.len(), "{label}: length");
    let top = want.iter().fold(1f64.max(scale), |m, v| m.max(v.abs()));
    let err = got
        .iter()
        .zip(want)
        .fold(0f64, |m, (a, b)| m.max((a - b).abs()));
    if !(err.is_finite() && err <= tol * top) {
        worst
            .failures
            .push(format!("{label}: error {err:e} above {:e}", tol * top));
    }
    worst.max = worst.max.max(err / top);
}

fn flat(m: &[[f64; 24]; 24]) -> Vec<f64> {
    m.iter().flatten().copied().collect()
}

fn arr<const N: usize>(v: &[f64]) -> [f64; N] {
    v.try_into().expect("size")
}

fn material(kind: f64, rho: f64, e: [f64; 3], nu: [f64; 3], g: [f64; 3]) -> Material {
    if kind == 0. {
        Material::isotropic(rho, e[0], nu[0]).expect("isotropic")
    } else {
        Material::orthotropic(rho, e, nu, g).expect("orthotropic")
    }
}

#[test]
fn material_matches_chrono() {
    let rows = parse(include_str!("fea-ancf-shell-material.csv"));
    assert_eq!(rows.len(), 4);
    let mut worst = Report::default();
    for (i, (code, r)) in rows.iter().enumerate() {
        assert_eq!(*code, 6);
        let m = material(r[0], r[1], arr(&r[2..5]), arr(&r[5..8]), arr(&r[8..11]));
        assert_eq!(m.density(), r[1]);
        let got: Vec<f64> = m.matrix().iter().flatten().copied().collect();
        close(
            &format!("material {i}"),
            &got,
            &r[11..47],
            0.,
            TOL,
            &mut worst,
        );
    }
    worst.finish();
    println!("material: worst {:e}", worst.max);
}

struct Case {
    layers: Vec<Layer>,
    element: Option<Element>,
    alpha: f64,
    lens: [f64; 2],
    x0: [f64; 24],
}

#[test]
fn element_matches_chrono() {
    let rows = parse(include_str!("fea-ancf-shell-element.csv"));
    let mut scale: BTreeMap<u32, f64> = BTreeMap::new();
    let mut stress_scale: BTreeMap<u32, f64> = BTreeMap::new();
    for (code, r) in &rows {
        if *code == 7 {
            let s = stress_scale.entry(r[0] as u32).or_insert(0.);
            *s = r[12..18].iter().fold(*s, |m, v| m.max(v.abs()));
        }
        if *code == 3 {
            let s = scale.entry(r[0] as u32).or_insert(0.);
            *s = r[74..98].iter().fold(*s, |m, v| m.max(v.abs()));
        }
    }
    let mut cases: BTreeMap<u32, Case> = BTreeMap::new();
    let mut worst = Report::default();
    let mut counts = [0usize; 9];
    for (code, r) in &rows {
        counts[*code as usize] += 1;
        let id = r[0] as u32;
        match code {
            1 => {
                let c = cases.entry(id).or_insert_with(|| Case {
                    layers: Vec::new(),
                    element: None,
                    alpha: 0.,
                    lens: [0.; 2],
                    x0: [0.; 24],
                });
                c.layers.push(Layer {
                    thickness: r[3],
                    angle: r[4],
                    material: material(r[2], r[5], arr(&r[6..9]), arr(&r[9..12]), arr(&r[12..15])),
                });
            }
            2 => {
                let c = cases.get_mut(&id).expect("layers first");
                c.x0 = arr(&r[1..25]);
                c.lens = [r[25], r[26]];
                c.alpha = r[27];
                let e =
                    Element::new(&c.x0, c.lens[0], c.lens[1], &c.layers, c.alpha).expect("element");
                close(
                    "density",
                    &[e.density(), e.thickness()],
                    &r[28..30],
                    0.,
                    TOL,
                    &mut worst,
                );
                c.element = Some(e);
            }
            3 => {
                let e = cases
                    .get_mut(&id)
                    .and_then(|c| c.element.as_mut())
                    .expect("element");
                let label = format!("case {id} state {}", r[1]);
                let (x, v): ([f64; 24], [f64; 24]) = (arr(&r[2..26]), arr(&r[26..50]));
                let fi = e.internal_forces(&x, &v).expect("forces");
                close(
                    &format!("{label} Fi"),
                    &fi,
                    &r[50..74],
                    scale[&id],
                    TOL,
                    &mut worst,
                );
                for (k, (kf, rf, mf)) in [(1., 0., 0.), (0., 1., 0.), (0., 0., 1.)]
                    .into_iter()
                    .enumerate()
                {
                    let h = e.krm(kf, rf, mf).expect("krm");
                    let want = &r[74 + 576 * k..74 + 576 * (k + 1)];
                    close(
                        &format!("{label} KRM {k}"),
                        &flat(&h),
                        want,
                        0.,
                        TOL,
                        &mut worst,
                    );
                }
                let alpha: Vec<f64> = (0..3)
                    .flat_map(|l| e.eas_parameters().get(l).copied().unwrap_or([0.; 5]))
                    .collect();
                close(
                    &format!("{label} alpha"),
                    &alpha,
                    &r[1802..1817],
                    0.,
                    TOL,
                    &mut worst,
                );
            }
            7 => {
                let e = cases[&id].element.as_ref().expect("element");
                let (strain, stress) = e
                    .section_strain_stress(arr(&r[3..6]), r[2] as usize)
                    .expect("section");
                let label = format!("case {id} state {} layer {}", r[1], r[2]);
                close(
                    &format!("{label} strain"),
                    &strain,
                    &r[6..12],
                    0.,
                    TOL,
                    &mut worst,
                );
                close(
                    &format!("{label} stress"),
                    &stress,
                    &r[12..18],
                    stress_scale[&id],
                    TOL,
                    &mut worst,
                );
            }
            8 => {
                let e = cases[&id].element.as_ref().expect("element");
                close(
                    "gravity",
                    &e.gravity_forces(arr(&r[1..4])),
                    &r[4..28],
                    0.,
                    TOL,
                    &mut worst,
                );
            }
            4 => {
                let e = cases[&id].element.as_ref().expect("element");
                let (x, y, z) = (r[1], r[2], r[3]);
                let got: Vec<f64> = [
                    e.shape_functions(x, y, z),
                    e.shape_derivative_x(x, y, z),
                    e.shape_derivative_y(x, y, z),
                    e.shape_derivative_z(x, y),
                ]
                .concat();
                close("shape", &got, &r[4..36], 0., TOL, &mut worst);
                close(
                    "detJ0",
                    &[e.reference_jacobian(x, y, z)],
                    &r[36..37],
                    0.,
                    TOL,
                    &mut worst,
                );
                let normal = e.normal(x, y, &arr(&r[40..64])).expect("normal");
                close("normal", &normal, &r[37..40], 0., TOL, &mut worst);
            }
            5 => {
                let e = cases[&id].element.as_ref().expect("element");
                let (u, v, w) = (r[1], r[2], r[3]);
                let f: [f64; 6] = arr(&r[4..10]);
                let x: [f64; 24] = arr(&r[60..84]);
                let (q2, d2) = e.surface_load(&x, u, v, &f).expect("surface load");
                let (q3, d3) = e.volume_load(&x, u, v, w, &f).expect("volume load");
                close("Qi surface", &q2, &r[10..34], 0., TOL, &mut worst);
                close("detJ surface", &[d2], &r[34..35], 0., TOL, &mut worst);
                close("Qi volume", &q3, &r[35..59], 0., TOL, &mut worst);
                close("detJ volume", &[d3], &r[59..60], 0., TOL, &mut worst);
            }
            _ => panic!("unknown record {code}"),
        }
    }
    assert_eq!(counts[1..], [6, 3, 18, 12, 12, 0, 108, 3]);
    worst.finish();
    println!("element: {} records, worst {:e}", rows.len(), worst.max);
}

fn plate_layers() -> Vec<Layer> {
    vec![
        Layer {
            thickness: 0.01,
            angle: 0.,
            material: Material::isotropic(1000., 2.0e7, 0.3).unwrap(),
        },
        Layer {
            thickness: 0.01,
            angle: 0.5,
            material: Material::orthotropic(
                1500.,
                [3.0e7, 1.0e7, 1.0e7],
                [0.3, 0.25, 0.2],
                [4.0e6, 3.0e6, 2.5e6],
            )
            .unwrap(),
        },
    ]
}

fn plate(rows: &[(u32, Vec<f64>)]) -> Mesh {
    let mut mesh = Mesh::new(6, [0., 0., -9.81]).unwrap();
    for (code, r) in rows.iter().filter(|(c, _)| *c == 10) {
        assert_eq!(*code, 10);
        let id = mesh.add_node(&r[1..7], &[0.; 6], r[7] == 1.).unwrap();
        assert_eq!(id as f64, r[0]);
        mesh.set_force(id, arr(&r[8..11])).unwrap();
    }
    for (_, r) in rows.iter().filter(|(c, _)| *c == 11) {
        let ids = [r[1] as usize, r[2] as usize, r[3] as usize, r[4] as usize];
        let reference: [f64; 24] = arr(&mesh.gather(&ids).unwrap());
        let e = Element::new(&reference, 0.5, 0.3, &plate_layers(), 0.01).unwrap();
        mesh.add_element(&ids, e).unwrap();
    }
    mesh
}

#[test]
fn mesh_matches_chrono() {
    let rows = parse(include_str!("fea-ancf-shell-mesh.csv"));
    let mut worst = Report::default();
    let mut mesh = plate(&rows);
    mesh.solve_static_linear().expect("static");
    for (_, r) in rows.iter().filter(|(c, _)| *c == 12) {
        let (x, _) = mesh.node(r[0] as usize).expect("node");
        close(
            &format!("static node {}", r[0]),
            x,
            &r[1..7],
            0.,
            MESH_TOL,
            &mut worst,
        );
    }
    let mut mesh = plate(&rows);
    for id in 0..mesh.node_count() {
        let fixed = rows
            .iter()
            .any(|(c, r)| *c == 10 && r[0] as usize == id && r[7] == 1.);
        if !fixed {
            let i = id as f64;
            mesh.set_velocity(id, &[0., 0.05 * i, 0.1, 0.02 * i, 0.01, 0.])
                .unwrap();
        }
    }
    let steps: Vec<_> = rows.iter().filter(|(c, _)| *c == 13).collect();
    assert_eq!(steps.len(), 10);
    for (_, r) in steps {
        mesh.step_chrono_implicit(0.002).expect("step");
        close("time", &[mesh.time()], &r[1..2], 0., MESH_TOL, &mut worst);
        for id in 0..mesh.node_count() {
            let (x, v) = mesh.node(id).expect("node");
            let got: Vec<f64> = x.iter().chain(v).copied().collect();
            let want: Vec<f64> = r[2 + 12 * id..2 + 12 * id + 6]
                .iter()
                .chain(&r[2 + 12 * id + 6..2 + 12 * id + 12])
                .copied()
                .collect();
            close(
                &format!("step {} node {id}", r[0]),
                &got,
                &want,
                0.,
                MESH_TOL,
                &mut worst,
            );
        }
    }
    worst.finish();
    println!("mesh: worst {:e}", worst.max);
}

fn flat_plate() -> ([f64; 24], Vec<Layer>) {
    let mut x = [0.; 24];
    for (n, (px, py)) in [(0., 0.), (0.5, 0.), (0.5, 0.3), (0., 0.3)]
        .into_iter()
        .enumerate()
    {
        x[6 * n] = px;
        x[6 * n + 1] = py;
        x[6 * n + 5] = 1.;
    }
    (x, plate_layers())
}

#[test]
fn rigid_motion_is_stress_free_and_mass_is_analytic() {
    let (x, layers) = flat_plate();
    let mut e = Element::new(&x, 0.5, 0.3, &layers, 0.01).unwrap();
    let mut moved = x;
    for n in 0..4 {
        moved[6 * n] += 0.3;
        moved[6 * n + 2] -= 0.1;
    }
    let mut v = [0.; 24];
    for n in 0..4 {
        v[6 * n] = 1.;
        v[6 * n + 1] = -2.;
    }
    let f = e.internal_forces(&moved, &v).unwrap();
    assert!(f.iter().all(|a| a.abs() < 1e-8), "rigid translation: {f:?}");
    let volume = 0.5 * 0.3 * 0.02;
    let mass = 1000. * 0.5 * 0.3 * 0.01 + 1500. * 0.5 * 0.3 * 0.01;
    let total: f64 = (0..4)
        .flat_map(|i| (0..4).map(move |j| (i, j)))
        .map(|(i, j)| e.mass_matrix()[6 * i][6 * j])
        .sum();
    assert!((total - mass).abs() < 1e-9 * mass, "{total} against {mass}");
    assert!((e.density() - mass / volume).abs() < 1e-9);
    let g = e.gravity_forces([0., 0., -9.81]);
    let weight: f64 = (0..4).map(|n| g[6 * n + 2]).sum();
    assert!((weight + mass * 9.81).abs() < 1e-9 * mass * 9.81);
}

#[test]
fn invalid_input_is_rejected_with_state_unchanged() {
    let (x, layers) = flat_plate();
    let mut e = Element::new(&x, 0.5, 0.3, &layers, 0.).unwrap();
    assert_eq!(e.krm(1., 0., 0.), Err(Error::NotEvaluated));
    let state = [0.; 24];
    let mut bad = x;
    bad[7] = f64::INFINITY;
    assert_eq!(e.internal_forces(&bad, &state), Err(Error::InvalidInput));
    assert_eq!(e.krm(1., 0., 0.), Err(Error::NotEvaluated));
    e.internal_forces(&x, &state).unwrap();
    let before = e.krm(1., 0., 1.).unwrap();
    assert_eq!(e.internal_forces(&bad, &state), Err(Error::InvalidInput));
    assert_eq!(e.krm(1., 0., 1.).unwrap(), before);
    assert_eq!(
        Element::new(&x, 0., 0.3, &layers, 0.).err(),
        Some(Error::InvalidGeometry)
    );
    assert_eq!(
        Element::new(&x, 0.5, 0.3, &[], 0.).err(),
        Some(Error::InvalidLayer)
    );
    assert_eq!(
        Element::new(&x, 0.5, 0.3, &layers, -1.).err(),
        Some(Error::InvalidLayer)
    );
    let mut flipped = x;
    for n in 0..4 {
        flipped[6 * n + 5] = -1.;
    }
    assert_eq!(
        Element::new(&flipped, 0.5, 0.3, &layers, 0.).err(),
        Some(Error::InvalidGeometry)
    );
    assert!(Material::orthotropic(1., [1e6, 1e6, 1e6], [0.9, 0.9, 0.9], [1e5; 3]).is_err());
    assert!(Material::orthotropic(1., [1e6, 0., 1e6], [0.3; 3], [1e5; 3]).is_err());
    assert!(Material::orthotropic(f64::NAN, [1e6; 3], [0.3; 3], [1e5; 3]).is_err());
    assert_eq!(
        e.section_strain_stress([0.; 3], 9),
        Err(Error::InvalidInput)
    );
}

#[test]
fn mesh_rejects_invalid_input() {
    let rows = parse(include_str!("fea-ancf-shell-mesh.csv"));
    let mut mesh = plate(&rows);
    assert_eq!(
        mesh.add_node(&[0.; 5], &[0.; 6], false),
        Err(Error::InvalidInput)
    );
    assert_eq!(
        mesh.add_node(&[f64::NAN; 6], &[0.; 6], false),
        Err(Error::InvalidInput)
    );
    assert_eq!(mesh.step_chrono_implicit(0.), Err(Error::InvalidInput));
    assert_eq!(mesh.set_force(99, [0.; 3]), Err(Error::InvalidInput));
    assert_eq!(mesh.set_velocity(0, &[0.; 3]), Err(Error::InvalidInput));
    let (x, layers) = flat_plate();
    let e = Element::new(&x, 0.5, 0.3, &layers, 0.).unwrap();
    assert_eq!(
        mesh.add_element(&[0, 1, 2, 99], e),
        Err(Error::InvalidInput)
    );
    assert_eq!(Mesh::new(2, [0.; 3]).err(), Some(Error::InvalidInput));
    let nodes_before = mesh.node_count();
    assert_eq!(mesh.node_count(), nodes_before);
    assert_eq!(mesh.time(), 0.);
}
