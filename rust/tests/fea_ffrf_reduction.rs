//! Replay ChFfrfReduction::BuildFromMatrices, SetRayleighDamping, SetModalDamping and ChFfrfReductionResult::Recover
//! (ChFfrfReduction.h) from fea-ffrf-reduction.csv and fea-ffrf-reduction.txt (src/tests/rust/fea-ffrf-reduction.sh).
use chrono_rs::{
    ffrf::reduction::{
        RecoveredState, ReducedModel, Reduction, ReductionResult, SolidRecovery, Tetrahedron,
        Triplets,
    },
    math::{Frame, Quat, Vec3},
};
use std::collections::BTreeMap;

/// Relative to the largest entry of each compared matrix. The fixed-interface solve and the eigenvectors are
/// computed by other factorizations than the compiled ones (dense Cholesky and Jacobi sweeps against Eigen's sparse
/// LDLT, tridiagonal QR and Lanczos); the basis then agrees to about the condition number of `K_II` times the
/// rounding unit. The measured largest error over all cases is 1.3e-13 (see the printed summary); the bound keeps a
/// factor of about eight.
const TOLERANCE: f64 = 1e-12;

/// The field codes of the generator, in order.
const NAMES: [&str; 26] = [
    "positions",
    "M",
    "K",
    "boundary",
    "settings",
    "tetrahedra",
    "reference_center",
    "reference_positions",
    "Psi",
    "eigenvalues",
    "counts",
    "Mbar",
    "Kbar",
    "Gamma",
    "M0",
    "C",
    "H",
    "boundary_reference",
    "surface",
    "solid_stress",
    "rayleigh",
    "modal",
    "recover_q",
    "recover_frame",
    "recovered_nodes",
    "recovered_solids",
];

type Case = BTreeMap<String, (usize, usize, Vec<f64>)>;

fn cases() -> BTreeMap<usize, Case> {
    let mut all: BTreeMap<usize, Case> = BTreeMap::new();
    for line in include_str!("fea-ffrf-reduction.csv").lines() {
        let mut f = line.split(',');
        let case: usize = f.next().unwrap().parse().unwrap();
        let code: usize = f.next().unwrap().parse().unwrap();
        let name = NAMES[code].to_owned();
        let v: Vec<f64> = f.map(|x| x.parse().unwrap()).collect();
        all.entry(case)
            .or_default()
            .insert(name, (v[0] as usize, v[1] as usize, v[2..].to_vec()));
    }
    all
}

fn triplets(c: &Case, name: &str) -> Vec<(usize, usize, f64)> {
    c[name]
        .2
        .as_chunks::<3>()
        .0
        .iter()
        .map(|e| (e[0] as usize, e[1] as usize, e[2]))
        .collect()
}

fn build(c: &Case) -> ReductionResult {
    let positions: Vec<Vec3> = c["positions"]
        .2
        .as_chunks::<3>()
        .0
        .iter()
        .map(|p| Vec3::new(p[0], p[1], p[2]))
        .collect();
    let boundary: Vec<u32> = c["boundary"].2.iter().map(|&x| x as u32).collect();
    let settings = &c["settings"].2;
    let tets: Vec<Tetrahedron> = c["tetrahedra"]
        .2
        .as_chunks::<6>()
        .0
        .iter()
        .map(|t| Tetrahedron {
            nodes: [t[0] as u32, t[1] as u32, t[2] as u32, t[3] as u32],
            young_modulus: t[4],
            poisson_ratio: t[5],
        })
        .collect();
    let (m, k) = (triplets(c, "M"), triplets(c, "K"));
    let size = 3 * positions.len();
    Reduction::build_from_matrices(
        &positions,
        Triplets { size, entries: &m },
        Triplets { size, entries: &k },
        &boundary,
        settings[0] as u32,
        settings[1] != 0.,
        &tets,
    )
    .unwrap()
}

fn compare(label: &str, actual: &[f64], expected: &[f64], worst: &mut f64) {
    assert_eq!(actual.len(), expected.len(), "{label} length");
    let scale = expected.iter().fold(1e-300_f64, |s, v| s.max(v.abs()));
    for (i, (a, e)) in actual.iter().zip(expected).enumerate() {
        let error = (a - e).abs() / scale;
        *worst = worst.max(error);
        assert!(
            error <= TOLERANCE,
            "{label}[{i}]: {a} vs {e} (relative {error:e})"
        );
    }
}

fn columns(a: &[f64], rows: usize, cols: usize, range: std::ops::Range<usize>) -> Vec<f64> {
    (0..rows)
        .flat_map(|i| range.clone().map(move |j| a[i * cols + j]))
        .collect()
}

// P = Psi_d Psi_d^T of the dynamic columns: invariant under a rotation inside a repeated eigenspace.
fn projector(a: &[f64], rows: usize, cols: usize, range: std::ops::Range<usize>) -> Vec<f64> {
    let mut p = vec![0.; rows * rows];
    for i in 0..rows {
        for j in 0..rows {
            p[i * rows + j] = range
                .clone()
                .map(|k| a[i * cols + k] * a[j * cols + k])
                .sum();
        }
    }
    p
}

fn flat(v: &[Vec3]) -> Vec<f64> {
    v.iter().flat_map(|p| [p.x, p.y, p.z]).collect()
}

#[test]
fn replays_compiled_reductions() {
    let all = cases();
    assert_eq!(all.len(), 5);
    let mut worst = 0_f64;
    for (&id, c) in &all {
        let r = build(c);
        let w = &mut worst;
        let counts = &c["counts"].2;
        assert_eq!(
            [
                r.num_requested_modes,
                r.num_dynamic_modes,
                r.num_gravity_shapes
            ]
            .map(f64::from),
            [counts[0], counts[1], counts[2]],
            "case {id} counts"
        );
        let center = r.reference_center;
        compare(
            &format!("{id} reference_center"),
            &[center.x, center.y, center.z],
            &c["reference_center"].2,
            w,
        );
        compare(
            &format!("{id} reference_positions"),
            &flat(&r.reference_positions),
            &c["reference_positions"].2,
            w,
        );
        compare(
            &format!("{id} eigenvalues"),
            &r.fixed_interface_eigenvalues,
            &c["eigenvalues"].2,
            w,
        );
        compare(
            &format!("{id} boundary_reference"),
            &flat(&r.model.boundary_reference),
            &c["boundary_reference"].2,
            w,
        );
        let surface: Vec<f64> = r.surface.iter().flatten().map(|&i| f64::from(i)).collect();
        assert_eq!(surface, c["surface"].2, "case {id} surface");
        let stress: Vec<f64> = r
            .solid_recovery
            .iter()
            .flat_map(|s: &SolidRecovery| s.stress.as_flattened().to_vec())
            .collect();
        compare(
            &format!("{id} solid_stress"),
            &stress,
            &c["solid_stress"].2,
            w,
        );
        let (rows, nq, psi) = &c["Psi"];
        assert_eq!(r.num_coordinates(), *nq, "case {id} nq");
        let nb = 3 * c["boundary"].2.len();
        let nd = r.num_dynamic_modes as usize;
        if id < 3 {
            // Distinct eigenvalues: every entry is defined.
            compare(&format!("{id} Psi"), &r.psi, psi, w);
            for name in ["Mbar", "Kbar", "Gamma", "M0", "C", "H"] {
                let actual = match name {
                    "Mbar" => &r.model.mbar,
                    "Kbar" => &r.model.kbar,
                    "Gamma" => &r.model.gamma,
                    "M0" => &r.model.m0,
                    "C" => &r.model.c,
                    _ => &r.model.h,
                };
                compare(&format!("{id} {name}"), actual, &c[name].2, w);
            }
        } else {
            // A repeated pair: the static and gravity columns and the projector of the dynamic columns.
            compare(
                &format!("{id} static"),
                &columns(&r.psi, *rows, *nq, 0..nb),
                &columns(psi, *rows, *nq, 0..nb),
                w,
            );
            compare(
                &format!("{id} gravity"),
                &columns(&r.psi, *rows, *nq, nb + nd..*nq),
                &columns(psi, *rows, *nq, nb + nd..*nq),
                w,
            );
            compare(
                &format!("{id} projector"),
                &projector(&r.psi, *rows, *nq, nb..nb + nd),
                &projector(psi, *rows, *nq, nb..nb + nd),
                w,
            );
        }
        if let Some((_, _, rayleigh)) = c.get("rayleigh") {
            let mut model: ReducedModel = r.model.clone();
            Reduction::set_rayleigh_damping(&mut model, 0.7, 2e-4).unwrap();
            compare(&format!("{id} rayleigh"), &model.rbar, rayleigh, w);
            Reduction::set_modal_damping(&mut model, 0.03).unwrap();
            compare(&format!("{id} modal"), &model.rbar, &c["modal"].2, w);
            let q = &c["recover_q"].2;
            let f = &c["recover_frame"].2;
            let frame = Frame::new(
                Vec3::new(f[0], f[1], f[2]),
                Quat::new(f[3], f[4], f[5], f[6]),
            );
            let state: RecoveredState = r.recover(&frame, q).unwrap();
            let nodes: Vec<f64> = state
                .nodes
                .iter()
                .flat_map(|n| {
                    let (p, q) = (n.position, n.rotation);
                    [p.x, p.y, p.z, q.w, q.x, q.y, q.z]
                })
                .collect();
            compare(
                &format!("{id} recovered_nodes"),
                &nodes,
                &c["recovered_nodes"].2,
                w,
            );
            let solids: Vec<f64> = state.solids.iter().flatten().copied().collect();
            compare(
                &format!("{id} recovered_solids"),
                &solids,
                &c["recovered_solids"].2,
                w,
            );
        }
    }
    eprintln!("largest relative error {worst:e}");
}

struct Input {
    positions: Vec<Vec3>,
    m: Vec<(usize, usize, f64)>,
    k: Vec<(usize, usize, f64)>,
    msize: usize,
    tets: Vec<Tetrahedron>,
}

impl Input {
    fn from(c: &Case) -> Self {
        let positions: Vec<Vec3> = c["positions"]
            .2
            .as_chunks::<3>()
            .0
            .iter()
            .map(|p| Vec3::new(p[0], p[1], p[2]))
            .collect();
        let tets = c["tetrahedra"]
            .2
            .as_chunks::<6>()
            .0
            .iter()
            .map(|t| Tetrahedron {
                nodes: [t[0] as u32, t[1] as u32, t[2] as u32, t[3] as u32],
                young_modulus: t[4],
                poisson_ratio: t[5],
            })
            .collect();
        Self {
            msize: 3 * positions.len(),
            positions,
            m: triplets(c, "M"),
            k: triplets(c, "K"),
            tets,
        }
    }
    fn entry(list: &[(usize, usize, f64)], r: usize, c: usize) -> f64 {
        list.iter()
            .filter(|e| e.0 == r && e.1 == c)
            .map(|e| e.2)
            .sum()
    }
    fn run(&self, boundary: &[u32], modes: u32, gravity: bool) -> String {
        Reduction::build_from_matrices(
            &self.positions,
            Triplets {
                size: self.msize,
                entries: &self.m,
            },
            Triplets {
                size: 3 * self.positions.len(),
                entries: &self.k,
            },
            boundary,
            modes,
            gravity,
            &self.tets,
        )
        .map(|_| "no exception".to_owned())
        .unwrap_or_else(|e| e.to_string())
    }
}

#[test]
fn rejects_as_compiled_with_the_state_unchanged() {
    let all = cases();
    let expected: BTreeMap<&str, &str> = include_str!("fea-ffrf-reduction.txt")
        .lines()
        .map(|l| l.split_once('\t').unwrap())
        .collect();
    let small = || Input::from(&all[&1]);
    let b = [0, 2, 9];
    let mut actual: BTreeMap<&str, String> = BTreeMap::new();
    actual.insert("two_boundary", small().run(&[0, 2], 0, true));
    let mut i = small();
    i.positions[3].y = f64::NAN;
    actual.insert("nonfinite_position", i.run(&b, 0, true));
    let mut i = small();
    i.msize -= 3;
    i.m.retain(|e| e.0 < i.msize && e.1 < i.msize);
    actual.insert("mass_size", i.run(&b, 0, true));
    let mut i = small();
    i.k.push((4, 4, 1e3));
    actual.insert("rigid_motion", i.run(&b, 0, true));
    let mut i = small();
    i.m.push((4, 7, 1e-3));
    actual.insert("nonsymmetric_mass", i.run(&b, 0, true));
    let mut i = small();
    let d = Input::entry(&i.m, 4, 4);
    i.m.push((4, 4, 0.5 * d));
    actual.insert("anisotropic_mass", i.run(&b, 0, true));
    let mut i = small();
    for k in 3..6 {
        let d = Input::entry(&i.m, k, k);
        i.m.push((k, k, -2. * d));
    }
    actual.insert("indefinite_mass", i.run(&b, 0, true));
    actual.insert("too_many_modes", small().run(&b, 28, true));
    actual.insert("boundary_range", small().run(&[0, 2, 12], 0, true));
    actual.insert("boundary_duplicate", small().run(&[0, 2, 2], 0, true));
    let mut i = small();
    i.tets[0].nodes[1] = i.tets[0].nodes[0];
    actual.insert("degenerate_tet", i.run(&b, 0, true));
    let mut i = small();
    i.tets[1].poisson_ratio = 0.5;
    actual.insert("tet_material", i.run(&b, 0, true));
    let mut i = small();
    i.tets[2].nodes[3] = 99;
    actual.insert("tet_node", i.run(&b, 0, true));
    let mut i = Input::from(&all[&3]);
    i.tets.clear();
    actual.insert("collinear_boundary", i.run(&[0, 1, 2], 0, false));
    let lattice = Input::from(&all[&4]);
    actual.insert("sparse_end", lattice.run(&[0, 2, 6, 8], 68, false));
    actual.insert("sparse_cutoff_end", lattice.run(&[0, 2, 6, 8], 67, false));
    // Recovery and damping on the reduced small block; each rejection leaves the model as it was.
    let r = build(&all[&1]);
    let q = vec![0.; r.num_coordinates() - 1];
    actual.insert(
        "recover_incomplete",
        r.recover(&Frame::default(), &q).unwrap_err().to_string(),
    );
    let mut model = r.model.clone();
    Reduction::set_rayleigh_damping(&mut model, 0.7, 2e-4).unwrap();
    let before = model.clone();
    actual.insert(
        "rayleigh_negative",
        Reduction::set_rayleigh_damping(&mut model, -1., 0.)
            .unwrap_err()
            .to_string(),
    );
    actual.insert(
        "modal_negative",
        Reduction::set_modal_damping(&mut model, -0.1)
            .unwrap_err()
            .to_string(),
    );
    assert_eq!(model, before);
    let mut bad = model.clone();
    for row in bad.gamma.as_chunks_mut::<6>().0.iter_mut() {
        row[2] = 0.;
    }
    let unchanged = bad.clone();
    actual.insert(
        "modal_axis",
        Reduction::set_modal_damping(&mut bad, 0.1)
            .unwrap_err()
            .to_string(),
    );
    assert_eq!(bad, unchanged);
    assert_eq!(actual.len(), expected.len());
    for (label, text) in &expected {
        assert_eq!(actual[label].as_str(), *text, "{label}");
    }
}
