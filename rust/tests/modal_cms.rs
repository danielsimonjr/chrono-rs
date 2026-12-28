//! Replay of `ChCmsAssembly` (modal-cms.sh): ten reductions of a slewing-beam part, a free
//! floating beam with an internal body and a Reissner shell (the last three with the static
//! correction mode, two of them in the Herting basis), each followed by three reduced states.
//! The reductions take Chrono's modes (`CmsAssembly::reduce_with_modes`), so the algebra is compared
//! directly; `reduce` with the Rust eigenvalue solver is compared separately.
//!
//! Tolerances, relative to the largest entry of each Chrono quantity: the static and dynamic modes
//! come from solves with the internal stiffness `K_IIc` (Chrono factorizes it by sparse QR, the port
//! by sparse LU), whose condition number reaches 1e7 for the beam (axial against bending
//! stiffness); their roundoff is about `cond * eps = 2e-9`. Every reduced quantity inherits it:
//! 1e-8 relative is declared for the reduction, the Herting basis and the states (the largest
//! error measured is 8e-11, on the mass matrix of the free floating beam).
use chrono_rs::cms::{
    CmsAssembly, CmsDamping, CmsError, CmsQuirks, CmsSettings, FullModel, Mat, Modes, ReductionType,
};
use chrono_rs::math::{Quat, Vec3};
use chrono_rs::modal_eigen::KrylovSchurSolver;

struct Reader {
    v: Vec<f64>,
    at: usize,
}

impl Reader {
    fn new(line: &str) -> Self {
        Self {
            v: line.split(',').map(|x| x.parse().unwrap()).collect(),
            at: 0,
        }
    }
    fn next(&mut self) -> f64 {
        self.at += 1;
        self.v[self.at - 1]
    }
    fn mat(&mut self) -> Mat {
        let (r, c) = (self.next() as usize, self.next() as usize);
        let m = Mat::from_rows(r, c, &self.v[self.at..self.at + r * c]).unwrap();
        self.at += r * c;
        m
    }
    fn vec(&mut self) -> Vec<f64> {
        self.mat().data().to_vec()
    }
    fn done(&self) {
        assert_eq!(self.at, self.v.len());
    }
}

struct Model {
    id: usize,
    assembly: CmsAssembly,
    gravity: Vec3,
}

// Largest difference relative to the largest entry of the reference.
fn error(a: &[f64], b: &[f64]) -> f64 {
    assert_eq!(a.len(), b.len());
    let scale = b.iter().fold(0_f64, |s, x| s.max(x.abs()));
    let diff = a
        .iter()
        .zip(b)
        .fold(0_f64, |s, (x, y)| s.max((x - y).abs()));
    if scale > 0. {
        diff / scale
    } else {
        diff
    }
}

struct Check {
    worst: f64,
    name: String,
}

impl Check {
    fn new() -> Self {
        Self {
            worst: 0.,
            name: String::new(),
        }
    }
    fn compare(&mut self, what: &str, a: &[f64], b: &[f64], tol: f64) {
        let e = error(a, b);
        if e / tol > self.worst {
            self.worst = e / tol;
            self.name = what.to_string();
        }
        assert!(e <= tol, "{what}: relative error {e:e} above {tol:e}");
    }
}

struct Input {
    id: usize,
    kind: usize,
    model: FullModel,
    settings: CmsSettings,
    damping: CmsDamping,
    modes: Modes,
    gravity: Vec3,
    frequencies: Vec<f64>,
    scale_cq: f64,
    rest: Reader,
}

fn parse_model(line: &str) -> Input {
    let mut r = Reader::new(line);
    let id = r.next() as usize;
    let kind = r.next() as usize;
    let herting = r.next() == 1.;
    let num_modes = r.next() as usize;
    let damping_kind = r.next() as usize;
    let (alpha, beta) = (r.next(), r.next());
    let correction = r.next() == 1.;
    let factors = r.vec();
    let g = r.vec();
    let (nb, ni, ncb, nci) = (
        r.next() as usize,
        r.next() as usize,
        r.next() as usize,
        r.next() as usize,
    );
    let (m, k, rr, cq, custom, reduced) = (r.mat(), r.mat(), r.mat(), r.mat(), r.mat(), r.mat());
    let f0p = r.vec();
    let f0q = r.vec();
    let x0 = r.vec();
    let eigenvalues = r.vec();
    let vectors = r.mat();
    let frequencies = r.vec();
    let scale_cq = r.next();
    let model = FullModel {
        boundary_items: nb,
        internal_items: ni,
        boundary_constraints: ncb,
        internal_constraints: nci,
        mass: m.data().to_vec(),
        stiffness: k.data().to_vec(),
        jacobian: cq.data().to_vec(),
        positions: x0,
        frame_position: Vec3::new(f0p[0], f0p[1], f0p[2]),
        frame_rotation: Quat::new(f0q[0], f0q[1], f0q[2], f0q[3]),
    };
    let settings = CmsSettings {
        reduction: if herting {
            ReductionType::Herting
        } else {
            ReductionType::CraigBampton
        },
        static_correction: correction,
        internal_nodes_update: correction || kind == 1,
        automatic_gravity: kind == 1,
        modal_solver: Default::default(),
        // Chrono's Jacobian of the floating frame; no damping input of the fixture is rejected.
        quirks: CmsQuirks {
            compiled_quirks: true,
        },
    };
    let damping = match damping_kind {
        0 => CmsDamping::None,
        1 => CmsDamping::Rayleigh { alpha, beta },
        2 => CmsDamping::FactorRmm { factors },
        3 => CmsDamping::FactorRayleigh {
            factors,
            alpha,
            beta,
        },
        4 => CmsDamping::ReductionR {
            full: rr.data().to_vec(),
        },
        5 => CmsDamping::ReductionR {
            full: custom.data().to_vec(),
        },
        _ => CmsDamping::Custom {
            reduced: reduced.data().to_vec(),
        },
    };
    assert_eq!(eigenvalues.len(), num_modes);
    let modes = Modes {
        eigenvalues,
        vectors: (0..num_modes).map(|j| vectors.col(j)).collect(),
    };
    Input {
        id,
        kind,
        model,
        settings,
        damping,
        modes,
        gravity: Vec3::new(g[0], g[1], g[2]),
        frequencies,
        scale_cq,
        rest: r,
    }
}

fn read_model(line: &str, check: &mut Check, compiled_quirks: bool) -> Model {
    let Input {
        id,
        kind: _,
        model,
        settings,
        damping,
        modes,
        gravity,
        frequencies,
        scale_cq,
        rest: mut r,
    } = parse_model(line);
    let settings = CmsSettings {
        quirks: CmsQuirks { compiled_quirks },
        ..settings
    };
    let a = CmsAssembly::reduce_with_modes(&model, settings, &damping, modes).unwrap();
    let tol = 1e-8;
    let tag = |s: &str| format!("model {id} {s}");
    check.compare(&tag("frequencies"), a.frequencies(), &frequencies, 1e-14);
    assert_eq!(a.constraint_scale(), scale_cq);
    check.compare(
        &tag("Psi"),
        a.reduction_matrix().data(),
        r.mat().data(),
        tol,
    );
    let (m_red, k_red, r_red) = a.reduced_matrices();
    check.compare(&tag("M_red"), m_red.data(), r.mat().data(), tol);
    check.compare(&tag("K_red"), k_red.data(), r.mat().data(), tol);
    check.compare(&tag("R_red"), r_red.data(), r.mat().data(), tol);
    let (q0, p_perp) = a.projections();
    check.compare(&tag("Q_0"), q0.data(), r.mat().data(), tol);
    check.compare(&tag("P_perp"), p_perp.data(), r.mat().data(), tol);
    let (n_red, c_red) = a.inertia_invariants_matrices();
    for (i, n) in n_red.iter().enumerate() {
        check.compare(&tag(&format!("N_{i}")), n.data(), r.mat().data(), tol);
    }
    check.compare(&tag("C_red"), c_red.data(), r.mat().data(), tol);
    let t = a.modal_matrices();
    check.compare(&tag("modal M"), t.mass.data(), r.mat().data(), tol);
    check.compare(&tag("modal K"), t.stiffness.data(), r.mat().data(), tol);
    check.compare(&tag("modal R"), t.damping.data(), r.mat().data(), tol);
    r.done();
    Model {
        id,
        assembly: a,
        gravity,
    }
}

fn replay_state(model: &mut Model, line: &str, check: &mut Check) {
    let mut r = Reader::new(line);
    assert_eq!(r.next() as usize, model.id);
    let state = r.next() as usize;
    let tag = |s: &str| format!("model {} state {state} {s}", model.id);
    // Chrono updates when the state is scattered, then once more.
    let a = &mut model.assembly;
    let (x, v) = (r.vec(), r.vec());
    a.set_state(&x, &v).unwrap();
    a.update().unwrap();
    let tol = 1e-8;
    let (f, residual) = a.floating_frame();
    let p = f.position;
    let q = f.rotation;
    check.compare(&tag("F position"), &[p.x, p.y, p.z], &r.vec(), tol);
    check.compare(&tag("F rotation"), &[q.w, q.x, q.y, q.z], &r.vec(), tol);
    let (u, w) = (f.velocity, f.angular_velocity);
    check.compare(&tag("F velocity"), &[u.x, u.y, u.z], &r.vec(), tol);
    check.compare(&tag("F angular velocity"), &[w.x, w.y, w.z], &r.vec(), tol);
    // Both iterations stop below Chrono's threshold 1e-8 |M_red| for the residual of the frame.
    let res_ref = r.vec();
    let residual = residual.to_vec();
    let norm = |v: &[f64]| v.iter().map(|x| x * x).sum::<f64>().sqrt();
    let threshold = 1e-8 * norm(a.reduced_matrices().0.data());
    assert!(
        norm(&residual) < threshold && norm(&res_ref) < threshold,
        "{residual:?}"
    );
    let d = a.local_deformations();
    check.compare(&tag("u"), &d.displacement, &r.vec(), tol);
    check.compare(&tag("e"), &d.elastic, &r.vec(), tol);
    check.compare(&tag("edt"), &d.elastic_velocity, &r.vec(), tol);
    let g = a.quadratic_velocity_terms(&a.local_velocities()).unwrap();
    check.compare(&tag("quadratic terms"), &g, &r.vec(), tol);
    let forces_ref = r.vec();
    let applied = r.vec();
    let forces = a.forces(model.gravity, &applied).unwrap();
    check.compare(&tag("forces"), &forces, &forces_ref, tol);
    check.compare(&tag("internal forces"), a.internal_forces(), &r.vec(), tol);
    let t = a.tangent_matrices(1., 1., 1.).unwrap();
    check.compare(
        &tag("Psi"),
        a.reduction_matrix().data(),
        r.mat().data(),
        tol,
    );
    let (m_red, k_red, _) = a.reduced_matrices();
    check.compare(&tag("M_red"), m_red.data(), r.mat().data(), tol);
    check.compare(&tag("K_red"), k_red.data(), r.mat().data(), tol);
    check.compare(&tag("modal M"), t.mass.data(), r.mat().data(), tol);
    check.compare(&tag("modal K"), t.stiffness.data(), r.mat().data(), tol);
    check.compare(&tag("modal R"), t.damping.data(), r.mat().data(), tol);
    // As the generator: the internal items are recovered in the update when SetInternalNodesUpdate
    // is on (before the forces update the static correction mode), and on request otherwise.
    if !a.settings().internal_nodes_update {
        a.update_internal_state();
    }
    let (full_x, full_v) = a.full_state();
    check.compare(&tag("full positions"), full_x, &r.vec(), tol);
    let nb6 = 6 * a.sizes().0;
    check.compare(&tag("internal speeds"), &full_v[nb6..], &r.vec(), tol);
    r.done();
}

#[test]
fn reductions_and_states_match_chrono() {
    let mut check = Check::new();
    // Chrono's iteration of the floating frame converges on every state of the fixture, so the
    // default iteration, which starts with it, gives the same frame.
    for compiled_quirks in [true, false] {
        let mut lines = include_str!("modal-cms.csv").lines();
        let mut models = 0;
        while let Some(line) = lines.next() {
            let mut model = read_model(line, &mut check, compiled_quirks);
            for _ in 0..3 {
                replay_state(&mut model, lines.next().unwrap(), &mut check);
            }
            models += 1;
        }
        assert_eq!(models, 10);
    }
    eprintln!(
        "worst fraction of the tolerance {:.3e} ({})",
        check.worst, check.name
    );
}

fn inputs() -> Vec<Input> {
    let lines: Vec<&str> = include_str!("modal-cms.csv").lines().collect();
    lines.iter().step_by(4).map(|l| parse_model(l)).collect()
}

fn reduced_block(m: &Mat, from: usize, to: usize) -> Vec<f64> {
    m.block(from, from, to - from, to - from).data().to_vec()
}

// The Rust eigenvalue solver finds the same frequencies. Its modes differ from Chrono's by sign
// (and by a rotation within the bending pairs of the beam), so only the quantities that do not
// depend on them are compared: the boundary block of the Craig-Bampton matrices, built from the
// static modes alone, and the modal blocks, which are the identity and the diagonal of the
// eigenvalues for mass-normalized modes. The solver converges to 1e-10, which bounds the error.
#[test]
fn reduction_with_the_rust_eigenvalue_solver() {
    let solver = KrylovSchurSolver {
        tolerance: 1e-10,
        max_iterations: 500,
    };
    let tol = 1e-8;
    let mut check = Check::new();
    for input in inputs() {
        let tag = |s: &str| format!("model {} {s}", input.id);
        let num_modes = input.modes.eigenvalues.len();
        let a = CmsAssembly::reduce(
            &input.model,
            input.settings,
            &input.damping,
            num_modes,
            &solver,
        )
        .unwrap();
        check.compare(
            &tag("frequencies"),
            a.frequencies(),
            &input.frequencies,
            tol,
        );
        if input.settings.reduction == ReductionType::CraigBampton {
            let b = CmsAssembly::reduce_with_modes(
                &input.model,
                input.settings,
                &input.damping,
                input.modes,
            )
            .unwrap();
            let nb6 = 6 * input.model.boundary_items;
            let n = nb6 + num_modes;
            for (x, y, what) in [
                (a.reduced_matrices().0, b.reduced_matrices().0, "M_red"),
                (a.reduced_matrices().1, b.reduced_matrices().1, "K_red"),
            ] {
                check.compare(
                    &tag(&format!("{what} boundary")),
                    &reduced_block(x, 0, nb6),
                    &reduced_block(y, 0, nb6),
                    tol,
                );
                check.compare(
                    &tag(&format!("{what} modal")),
                    &reduced_block(x, nb6, n),
                    &reduced_block(y, nb6, n),
                    tol,
                );
            }
        }
    }
    eprintln!(
        "worst fraction of the tolerance {:.3e} ({})",
        check.worst, check.name
    );
}

// The reductions with the Rust modes and with Chrono's modes span the same subspace and have the
// same reduced eigenvalues, whatever the signs of the modes and the rotations inside a repeated
// pair: the orthogonal projector Psi (Psi' Psi)^-1 Psi' onto the columns of the reduction matrix
// and the eigenvalues of the pencil (K_red, M_red) do not depend on a change of basis of the
// modal coordinates. Both are compared at 1e-8 where the comparison itself is that accurate. The
// reduced mass matrices of models 5, 7 and 9 have condition numbers of 1.3e9, 5.1e9 and 6.8e12:
// a well conditioned change of the modal basis of Chrono's own matrices, which changes no
// eigenvalue, already moves their power sums by up to 1.9e-7, 2.5e-7 and 1.9e-5. Their power sums
// are compared at 2e-7. The projector of model 9 moves by 7.5e-7 in the same way and is compared at
// 5e-7.
#[test]
fn rust_modes_span_the_reduction_of_chrono() {
    let solver = KrylovSchurSolver {
        tolerance: 1e-10,
        max_iterations: 500,
    };
    let mut check = Check::new();
    let projector = |psi: &Mat| {
        let gram = psi.tr_mul(psi);
        psi.mul(&gram.solve(&psi.transpose()).unwrap())
    };
    // Traces of the powers of M_red^-1 K_red, the power sums of the reduced eigenvalues (K_red
    // is only semidefinite for a floating assembly, so the eigenvalues are not solved for).
    let pencil = |a: &CmsAssembly| {
        let (m, k, _) = a.reduced_matrices();
        let mk = m.solve(k).unwrap();
        let trace = |x: &Mat| (0..x.rows()).map(|i| x.get(i, i)).sum::<f64>();
        let mk2 = mk.mul(&mk);
        vec![trace(&mk), trace(&mk2), trace(&mk2.mul(&mk))]
    };
    for input in inputs() {
        let tag = |s: &str| format!("model {} {s}", input.id);
        let num_modes = input.modes.eigenvalues.len();
        let a = CmsAssembly::reduce(
            &input.model,
            input.settings,
            &input.damping,
            num_modes,
            &solver,
        )
        .unwrap();
        let b = CmsAssembly::reduce_with_modes(
            &input.model,
            input.settings,
            &input.damping,
            input.modes.clone(),
        )
        .unwrap();
        check.compare(
            &tag("projector"),
            projector(a.reduction_matrix()).data(),
            projector(b.reduction_matrix()).data(),
            if input.id == 9 { 5e-7 } else { 1e-8 },
        );
        let (pa, pb) = (pencil(&a), pencil(&b));
        let tol = if matches!(input.id, 5 | 7 | 9) {
            2e-7
        } else {
            1e-8
        };
        check.compare(&tag("reduced eigenvalue power sums"), &pa, &pb, tol);
    }
    eprintln!(
        "worst fraction of the tolerance {:.3e} ({})",
        check.worst, check.name
    );
}

#[test]
fn invalid_inputs_are_rejected() {
    let mut all = inputs();
    let solver = KrylovSchurSolver::default();
    // Herting needs six modes for the rigid-body modes.
    let herting = all.remove(1);
    assert_eq!(herting.settings.reduction, ReductionType::Herting);
    assert!(matches!(
        CmsAssembly::reduce(
            &herting.model,
            herting.settings,
            &herting.damping,
            5,
            &solver
        ),
        Err(CmsError::TooFewModes)
    ));
    let mut modes = herting.modes.clone();
    modes.vectors[0].pop();
    assert!(matches!(
        CmsAssembly::reduce_with_modes(&herting.model, herting.settings, &herting.damping, modes),
        Err(CmsError::InvalidInput)
    ));
    // Constraint counts whose sum overflows.
    let huge = FullModel {
        boundary_constraints: usize::MAX,
        internal_constraints: 1,
        ..herting.model.clone()
    };
    assert!(matches!(
        CmsAssembly::reduce_with_modes(
            &huge,
            herting.settings,
            &herting.damping,
            herting.modes.clone()
        ),
        Err(CmsError::InvalidInput)
    ));
    let mut modes = herting.modes.clone();
    modes.eigenvalues[2] = f64::NAN;
    assert!(matches!(
        CmsAssembly::reduce_with_modes(&herting.model, herting.settings, &herting.damping, modes),
        Err(CmsError::InvalidInput)
    ));
    // The internal link of the free floating beam declared as a boundary link.
    let floating = &all[4];
    assert_eq!(floating.id, 5);
    assert_eq!(
        (
            floating.model.boundary_constraints,
            floating.model.internal_constraints
        ),
        (0, 6)
    );
    let mut model = floating.model.clone();
    model.boundary_constraints = 6;
    model.internal_constraints = 0;
    assert!(matches!(
        CmsAssembly::reduce_with_modes(
            &model,
            floating.settings,
            &floating.damping,
            floating.modes.clone()
        ),
        Err(CmsError::BoundaryLinkOnInternalItem)
    ));
    let mut model = floating.model.clone();
    model.mass.pop();
    assert!(matches!(
        CmsAssembly::reduce_with_modes(
            &model,
            floating.settings,
            &floating.damping,
            floating.modes.clone()
        ),
        Err(CmsError::InvalidInput)
    ));
    // States of a wrong size or not finite leave the assembly as it was.
    let beam = &all[0];
    let mut a = CmsAssembly::reduce_with_modes(
        &beam.model,
        beam.settings,
        &beam.damping,
        beam.modes.clone(),
    )
    .unwrap();
    let (x, v) = a.state();
    let mut bad = x.clone();
    bad.pop();
    assert!(matches!(a.set_state(&bad, &v), Err(CmsError::InvalidInput)));
    let mut bad = v.clone();
    bad[3] = f64::INFINITY;
    assert!(matches!(a.set_state(&x, &bad), Err(CmsError::InvalidInput)));
    assert_eq!(a.state(), (x.clone(), v.clone()));
    assert!(matches!(
        a.forces(Vec3::new(0., 0., 0.), &[1.]),
        Err(CmsError::InvalidInput)
    ));
    assert!(matches!(
        a.quadratic_velocity_terms(&[0.]),
        Err(CmsError::InvalidInput)
    ));
}

// Chrono reads past its vectors for an empty list of damping factors and for the factors with a
// static correction mode, and multiplies the full damping matrix with the rows of the multipliers
// when there are internal constraints; `compiled_quirks` rejects those inputs, the default damps
// the missing modes with zero and reduces with the velocity rows.
#[test]
fn damping_quirks() {
    let all = inputs();
    let quirks = |on: bool, s: CmsSettings| CmsSettings {
        quirks: CmsQuirks {
            compiled_quirks: on,
        },
        ..s
    };
    let floating = &all[5];
    assert_eq!(floating.id, 5);
    let undamped = CmsAssembly::reduce_with_modes(
        &floating.model,
        floating.settings,
        &CmsDamping::None,
        floating.modes.clone(),
    )
    .unwrap();
    assert!(undamped
        .reduced_matrices()
        .2
        .data()
        .iter()
        .all(|&v| v == 0.));
    let nb6 = 6 * floating.model.boundary_items;
    let n = floating.modes.eigenvalues.len();
    for damping in [
        CmsDamping::FactorRmm { factors: vec![] },
        CmsDamping::FactorRmm {
            factors: vec![0.02],
        },
        CmsDamping::ReductionR {
            full: floating.model.mass.iter().map(|m| 0.01 * m).collect(),
        },
    ] {
        let reduce = |on| {
            CmsAssembly::reduce_with_modes(
                &floating.model,
                quirks(on, floating.settings),
                &damping,
                floating.modes.clone(),
            )
        };
        assert!(
            matches!(reduce(true), Err(CmsError::InvalidInput)),
            "{damping:?}"
        );
        let a = reduce(false).unwrap();
        let r = a.reduced_matrices().2;
        assert_eq!(r.rows(), nb6 + n + 1);
        if let CmsDamping::FactorRmm { factors } = &damping {
            // R = 2 ω ζ on the modes, zero on the static correction mode.
            for i in 0..n {
                let expected = 2.
                    * (std::f64::consts::TAU
                        * a.frequencies()[i]
                        * factors.first().copied().unwrap_or(0.));
                assert!((r.get(nb6 + i, nb6 + i) - expected).abs() <= 1e-14 * expected.abs());
            }
            assert_eq!(r.get(nb6 + n, nb6 + n), 0.);
        }
    }
}

#[test]
fn projected_damping_tracks_static_loads_and_survives_restore() {
    let floating = &inputs()[5];
    let n = 6 * (floating.model.boundary_items + floating.model.internal_items);
    let mut full = Mat::zeros(n, n);
    for i in 0..n {
        full.set(i, i, 0.02 + 0.001 * i as f64);
        if i > 0 {
            full.set(i, i - 1, -0.004);
            full.set(i - 1, i, -0.004);
        }
    }
    let mut a = CmsAssembly::reduce_with_modes(
        &floating.model,
        CmsSettings {
            quirks: CmsQuirks::default(),
            ..floating.settings
        },
        &CmsDamping::ReductionR {
            full: full.data().to_vec(),
        },
        floating.modes.clone(),
    )
    .unwrap();
    let count = 6 * floating.model.internal_items;
    for start in [0.1, -0.5] {
        let previous = a.reduced_matrices().2.clone();
        let loads: Vec<_> = (0..count)
            .map(|i| start + (1.3 - start) * i as f64 / (count - 1) as f64)
            .collect();
        a.forces(Vec3::ZERO, &loads).unwrap();
        let r = a.reduced_matrices().2;
        let v = a.reduction_matrix().block(0, 0, n, r.cols());
        let expected = v.tr_mul(&full.mul(&v));
        assert_ne!(r.col(r.cols() - 1), previous.col(r.cols() - 1));
        for (&x, &y) in r.data().iter().zip(expected.data()) {
            assert!((x - y).abs() <= 1e-10 * y.abs().max(1.));
        }
        let bytes = a.save_reduced_model().unwrap();
        a = CmsAssembly::load_reduced_model(&bytes).unwrap();
        assert_eq!(bytes, a.save_reduced_model().unwrap());
    }
}

// SetFullStateReset does nothing in the reduced state (ChCmsAssembly.cpp:1457); the default puts
// the reduced state back to the initial configuration at rest.
// The results of the modal analysis that Chrono computes in DoModalReduction (and clears after it)
// are those printed by the generator before the reduction; the damping ratios follow from the
// diagonal of the reduced matrices: alpha / (2 w) + beta w / 2 for Rayleigh damping of
// Craig-Bampton modes, whose K_jj / M_jj is the eigenvalue.
#[test]
fn getters_of_the_modal_analysis_and_the_settings() {
    let mut rayleigh = 0;
    for input in inputs() {
        let settings = CmsSettings {
            quirks: CmsQuirks::default(),
            ..input.settings
        };
        let a = CmsAssembly::reduce_with_modes(
            &input.model,
            settings,
            &input.damping,
            input.modes.clone(),
        )
        .unwrap();
        assert_eq!(a.eigenvalues(), &input.modes.eigenvalues[..]);
        assert_eq!(a.eigenvectors(), &input.modes.vectors[..]);
        assert_eq!(*a.settings(), settings);
        assert_eq!(
            a.settings().automatic_gravity,
            input.settings.automatic_gravity
        );
        let correction = input.settings.static_correction && input.settings.internal_nodes_update;
        assert_eq!(a.uses_static_correction(), correction);
        let (nb, _, nm) = a.sizes();
        let (x, v) = a.state();
        let (q, qd) = a.modal_coordinates();
        assert_eq!((q, qd), (&x[7 * nb..], &v[6 * nb..]));
        assert_eq!(q.len(), nm);
        let count = input.modes.eigenvalues.len();
        let ratios = a.damping_ratios();
        assert_eq!(ratios.len(), count);
        match input.damping {
            CmsDamping::None => assert!(ratios.iter().all(|z| *z == Some(0.))),
            CmsDamping::Rayleigh { alpha, beta }
                if input.settings.reduction == ReductionType::CraigBampton =>
            {
                rayleigh += 1;
                for (z, f) in ratios.iter().zip(a.frequencies()) {
                    let w = std::f64::consts::TAU * f;
                    let expected = alpha / (2. * w) + beta * w / 2.;
                    assert!(
                        (z.unwrap() - expected).abs() <= 1e-10 * expected,
                        "{z:?} {expected}"
                    );
                }
            }
            _ => assert!(ratios.iter().all(|z| z.is_some_and(f64::is_finite))),
        }
        // Chrono returns no damping ratios (the fixture settings keep its quirks).
        assert!(input.settings.quirks.compiled_quirks);
        let b = CmsAssembly::reduce_with_modes(
            &input.model,
            input.settings,
            &input.damping,
            input.modes,
        )
        .unwrap();
        assert!(b.damping_ratios().is_empty());
    }
    assert!(rayleigh > 0);
}

#[test]
fn reset_to_the_initial_state() {
    let beam = &inputs()[0];
    let mut a = CmsAssembly::reduce_with_modes(
        &beam.model,
        beam.settings,
        &beam.damping,
        beam.modes.clone(),
    )
    .unwrap();
    let (x0, v0) = a.state();
    let mut x = x0.clone();
    let mut v = v0.clone();
    x[0] += 0.1;
    let last = x.len() - 1;
    x[last] = 1e-3;
    v[1] = 0.5;
    a.set_state(&x, &v).unwrap();
    a.reset(true);
    assert_eq!(a.state(), (x, v));
    a.reset(false);
    assert_eq!(a.state(), (x0, v0));
    assert_eq!(a.full_state().0, a.initial_state());
    // The floating frame is F0 again, at rest, with no residual.
    let (f, residual) = a.floating_frame();
    assert_eq!(f, a.initial_frame());
    assert!(residual.iter().all(|&r| r == 0.));
}

// Boundary positions and rotations of the initial state moved by the rigid motion (t, r), with the
// rotation of boundary item 0 turned by `extra` more (in its own frame), and zero modal coordinates.
fn moved_state(a: &CmsAssembly, t: Vec3, r: Quat, extra: Quat) -> (Vec<f64>, Vec<f64>) {
    let nb = a.sizes().0;
    let (mut x, v) = a.state();
    let x0 = a.initial_state();
    for i in 0..nb {
        let p = r.rotate(Vec3::new(x0[7 * i], x0[7 * i + 1], x0[7 * i + 2])) + t;
        let mut q = r * Quat::new(x0[7 * i + 3], x0[7 * i + 4], x0[7 * i + 5], x0[7 * i + 6]);
        if i == 0 {
            q = q * extra;
        }
        x[7 * i..7 * i + 7].copy_from_slice(&[p.x, p.y, p.z, q.w, q.x, q.y, q.z]);
    }
    (x, v)
}

// The motion (r, t) in ten equal steps of the rotation angle and of the translation, as a time
// integrator moves the frame: the residual has other roots far from the initial frame.
fn steps(r: Quat, t: Vec3) -> Vec<(Quat, Vec3)> {
    let (axis, angle) = (
        Vec3::new(r.x, r.y, r.z).normalized(),
        2. * r.w.clamp(-1., 1.).acos(),
    );
    (1..=10)
        .map(|k| {
            let s = k as f64 / 10.;
            (Quat::from_axis_angle(axis, s * angle), t * s)
        })
        .collect()
}

fn shell(compiled_quirks: bool) -> CmsAssembly {
    let input = inputs().remove(6);
    assert_eq!(input.kind, 2);
    let settings = CmsSettings {
        quirks: CmsQuirks { compiled_quirks },
        ..input.settings
    };
    CmsAssembly::reduce_with_modes(&input.model, settings, &input.damping, input.modes).unwrap()
}

// A rigid motion of the boundary moves the frame with it and leaves no deformation: F = T F0,
// e = 0 and the full positions T x0. The iteration stops below 1e-8 |M_red|, which bounds the error
// of F; 1e-8 relative is declared.
#[test]
fn rigid_motion_of_the_shell() {
    let tol = 1e-8;
    let mut check = Check::new();
    for quirks in [false, true] {
        let mut a = shell(quirks);
        let f0 = a.initial_frame();
        let r = Quat::from_axis_angle(Vec3::new(0.3, 0.5, 0.8).normalized(), 2.5);
        let t = Vec3::new(1., -2., 0.5);
        let mut x = vec![];
        for (r, t) in steps(r, t) {
            let v;
            (x, v) = moved_state(&a, t, r, Quat::IDENTITY);
            a.set_state(&x, &v).unwrap();
            a.update().unwrap();
        }
        let (f, _) = a.floating_frame();
        let p = r.rotate(f0.position) + t;
        let q = r * f0.rotation;
        let tag = |s: &str| format!("quirks {quirks} {s}");
        check.compare(
            &tag("F position"),
            &[f.position.x, f.position.y, f.position.z],
            &[p.x, p.y, p.z],
            tol,
        );
        let sign = if f.rotation.w * q.w < 0. { -1. } else { 1. };
        let fq = [f.rotation.w, f.rotation.x, f.rotation.y, f.rotation.z].map(|c| sign * c);
        check.compare(&tag("F rotation"), &fq, &[q.w, q.x, q.y, q.z], tol);
        let e = a.local_deformations().elastic;
        let scale = x.iter().fold(0_f64, |s, v| s.max(v.abs()));
        assert!(e.iter().all(|v| v.abs() <= tol * scale), "{e:?}");
        a.update_internal_state();
        let x0 = a.initial_state().to_vec();
        let full = a.full_state().0;
        for i in 0..x0.len() / 7 {
            let p = r.rotate(Vec3::new(x0[7 * i], x0[7 * i + 1], x0[7 * i + 2])) + t;
            check.compare(
                &tag("full positions"),
                &full[7 * i..7 * i + 3],
                &[p.x, p.y, p.z],
                tol,
            );
        }
    }
    eprintln!(
        "worst fraction of the tolerance {:.3e} ({})",
        check.worst, check.name
    );
}

// Chrono's iteration diverges for a rigid rotation of the shell by 0.3 rad in one step (its full
// increments overshoot in the nearly singular rotational block) and accepts the diverged frame;
// the default iteration finds F = T F0 with zero deformation. Larger single steps reach another
// root of the residual, so the rigid motion above is taken in steps.
#[test]
fn rigid_rotation_of_the_shell_in_one_step() {
    let r = Quat::from_axis_angle(Vec3::new(0.3, 0.5, 0.8).normalized(), 0.3);
    let t = Vec3::new(1., -2., 0.5);
    let mut chrono = shell(true);
    let (x, v) = moved_state(&chrono, t, r, Quat::IDENTITY);
    chrono.set_state(&x, &v).unwrap();
    let threshold = 1e-8 * chrono.reduced_matrices().0.norm();
    let norm = |v: &[f64]| v.iter().map(|x| x * x).sum::<f64>().sqrt();
    assert!(norm(chrono.floating_frame().1) > 1e6 * threshold);
    let mut a = shell(false);
    let f0 = a.initial_frame();
    a.set_state(&x, &v).unwrap();
    let (f, residual) = a.floating_frame();
    assert!(norm(residual) < threshold);
    let p = r.rotate(f0.position) + t;
    let tol = 1e-8;
    let mut check = Check::new();
    check.compare(
        "F position",
        &[f.position.x, f.position.y, f.position.z],
        &[p.x, p.y, p.z],
        tol,
    );
    let e = a.local_deformations().elastic;
    assert!(e.iter().all(|v| v.abs() <= tol), "{e:?}");
}

// A large elastic rotation of one boundary node, reached in steps: the default iteration
// converges at every step. An iteration that does not converge is an error and leaves the state.
#[test]
fn large_boundary_rotation_of_the_shell() {
    let r = Quat::from_axis_angle(Vec3::new(0.3, 0.5, 0.8).normalized(), 2.5);
    let t = Vec3::new(1., -2., 0.5);
    let axis = Vec3::new(1., 0.2, -0.4).normalized();
    let mut a = shell(false);
    let threshold = 1e-8 * a.reduced_matrices().0.norm();
    for (k, (r, t)) in steps(r, t).into_iter().enumerate() {
        let extra = Quat::from_axis_angle(axis, 0.12 * (k + 1) as f64);
        let (x, v) = moved_state(&a, t, r, extra);
        a.set_state(&x, &v).unwrap();
        let residual = a.floating_frame().1;
        assert!(residual.iter().map(|v| v * v).sum::<f64>().sqrt() < threshold);
    }
    let before = (a.state(), a.floating_frame().0);
    let (mut x, v) = a.state();
    // A boundary node far away: no frame satisfies the residual within 50 increments.
    x[0] += 1e9;
    let result = a.set_state(&x, &v);
    assert!(result.is_err(), "{result:?}");
    assert_eq!((a.state(), a.floating_frame().0), before);
}

// One step of the linearized implicit Euler method of Chrono (ChTimestepperEulerImplicitLinearized,
// ChTimestepperImplicit.cpp:538-567) for M a = f(x, v) with the tangent stiffness K = -df/dx and
// damping R = -df/dv: (M + h R + h² K) v_new = h f + M v, then x += h v_new. Returns v_new - v.
fn implicit_euler_increment(m: &Mat, r: &Mat, k: &Mat, f: &[f64], v: &[f64], h: f64) -> Vec<f64> {
    let a = m.add(&r.scale(h)).add(&k.scale(h * h));
    let mv = m.mul_vec(v);
    let rhs: Vec<f64> = f.iter().zip(&mv).map(|(f, mv)| h * f + mv).collect();
    let rhs = Mat::from_rows(rhs.len(), 1, &rhs).unwrap();
    let v_new = a.solve(&rhs).unwrap();
    v_new.data().iter().zip(v).map(|(a, b)| a - b).collect()
}

// The reduced beam of model 0 (5 Euler elements, both end nodes on the boundary, no constraint,
// free in space) and its full linear model M u'' + K u = 0 move from the same initial velocities:
// a rigid drift of 0.02 m/s and an elastic part. Both take the same steps of the linearized
// implicit Euler method of Chrono (h = 0.2 ms, 150 steps, about 1.4 periods of the first bending
// mode), the reduced one with its tangent matrices and forces and the floating frame found at each
// step. The positions of all nodes of the reduced beam come from the recovery of the internal
// items. The elastic displacements stay below 1e-7 m, so the geometric nonlinearity of the floating
// frame changes them by about 1e-7 of their size.
// - With all 24 modes of the internal items, the reduction is a change of coordinates of the full
//   linear model. 1e-6 of the elastic amplitude is declared: the nonlinearity and the roundoff of
//   positions of 1 m over 150 steps (about 1e-14 m). Measured: 2.8e-7.
// - With the 6 modes of Chrono's fixture, the initial velocity is the first free-free bending mode
//   of the full model, which the Craig-Bampton basis approximates as a Rayleigh-Ritz basis does.
//   1e-3 of the elastic amplitude is declared for the truncation. Measured: 2.1e-4.
#[test]
fn reduced_beam_moves_as_the_full_model() {
    let input = inputs().remove(0);
    assert_eq!(
        (
            input.kind,
            input.model.boundary_items,
            input.model.internal_items
        ),
        (0, 2, 4)
    );
    let model = &input.model;
    let n = 36;
    let full_m = Mat::from_rows(n, n, &model.mass).unwrap();
    let full_k = Mat::from_rows(n, n, &model.stiffness).unwrap();
    let zero = Mat::zeros(n, n);
    let x0 = model.positions.clone();
    let settings = CmsSettings {
        internal_nodes_update: true,
        static_correction: false,
        automatic_gravity: false,
        ..input.settings
    };
    let solver = KrylovSchurSolver {
        tolerance: 1e-12,
        max_iterations: 500,
    };
    let (h, steps) = (2e-4, 150);
    let drift = Vec3::new(0.02, 0., 0.);
    for (num_modes, tol) in [(24, 1e-6), (6, 1e-3)] {
        let mut a =
            CmsAssembly::reduce(model, settings, &CmsDamping::None, num_modes, &solver).unwrap();
        // Velocity of the full model in the frame F0 from the reduced one: v = Psi v_red.
        let f0 = a.initial_frame().rotation;
        let (x, mut v) = a.state();
        let psi = a.reduction_matrix().block(0, 0, n, 12 + num_modes);
        let to_full = |v_red_local: &[f64]| -> Vec<f64> {
            let mut u = psi.mul_vec(v_red_local);
            for i in 0..6 {
                let t = f0.rotate(Vec3::new(u[6 * i], u[6 * i + 1], u[6 * i + 2]));
                u[6 * i..6 * i + 3].copy_from_slice(&[t.x, t.y, t.z]);
            }
            u
        };
        // Elastic part of the initial velocity: the first bending mode for the truncated basis,
        // a combination of all modes otherwise; then a rigid drift of all items.
        let mut elastic_full = if num_modes == 24 {
            let mut v_loc = vec![0.; 12 + num_modes];
            for (k, q) in v_loc[12..].iter_mut().enumerate() {
                *q = if k % 2 == 0 { 1. } else { -0.5 } / (k + 1) as f64;
            }
            to_full(&v_loc)
        } else {
            let modes = chrono_rs::modal::modes(&model.stiffness, &model.mass, 8).unwrap();
            let first = modes.iter().find(|m| m.frequency > 1.).unwrap();
            first.shape.clone()
        };
        let peak = elastic_full.iter().fold(0_f64, |s, x| s.max(x.abs()));
        let scale = 1e-7 / (peak / 300.);
        elastic_full.iter_mut().for_each(|x| *x *= scale);
        let mut v_full = elastic_full.clone();
        for i in 0..6 {
            for (c, d) in [drift.x, drift.y, drift.z].into_iter().enumerate() {
                v_full[6 * i + c] += d;
            }
        }
        // Reduced velocities: the boundary items take the full velocities; the modal ones follow
        // from the internal velocities by the mass-weighted least squares of the dynamic modes.
        v[..12].copy_from_slice(&v_full[..12]);
        let mut rhs_full = v_full.clone();
        for i in 0..6 {
            let t = f0.conjugate().rotate(Vec3::new(
                rhs_full[6 * i],
                rhs_full[6 * i + 1],
                rhs_full[6 * i + 2],
            ));
            rhs_full[6 * i..6 * i + 3].copy_from_slice(&[t.x, t.y, t.z]);
        }
        let pd = psi.block(12, 12, 24, num_modes);
        let ps = psi.block(12, 0, 24, 12);
        let vi: Vec<f64> = rhs_full[12..]
            .iter()
            .zip(ps.mul_vec(&rhs_full[..12]))
            .map(|(a, b)| a - b)
            .collect();
        let ptp = pd.tr_mul(&pd);
        let ptv = Mat::from_rows(num_modes, 1, &pd.tr_mul_vec(&vi)).unwrap();
        let qd = ptp.solve(&ptv).unwrap();
        v[12..].copy_from_slice(qd.data());
        a.set_state(&x, &v).unwrap();
        // The full model starts from the velocities that the reduced basis represents.
        let v_red_local = a.local_velocities();
        let mut v_full = to_full(&v_red_local);
        let mut u_full = vec![0.; n];
        let (mut worst, mut amplitude) = (0_f64, 0_f64);
        for _ in 0..steps {
            // Reduced step.
            let t = a.tangent_matrices(1., 1., 1.).unwrap();
            let f = a.forces(Vec3::ZERO, &[0.; 24]).unwrap();
            let (mut x, mut v) = a.state();
            let dv = implicit_euler_increment(&t.mass, &t.damping, &t.stiffness, &f, &v, h);
            v.iter_mut().zip(&dv).for_each(|(v, d)| *v += d);
            for i in 0..2 {
                for c in 0..3 {
                    x[7 * i + c] += h * v[6 * i + c];
                }
                let w = Vec3::new(v[6 * i + 3], v[6 * i + 4], v[6 * i + 5]) * h;
                let q = Quat::new(x[7 * i + 3], x[7 * i + 4], x[7 * i + 5], x[7 * i + 6]);
                let q = if w.norm() > 0. {
                    q * Quat::from_axis_angle(w.normalized(), w.norm())
                } else {
                    q
                };
                let q = q.normalized();
                x[7 * i + 3..7 * i + 7].copy_from_slice(&[q.w, q.x, q.y, q.z]);
            }
            for k in 0..num_modes {
                x[14 + k] += h * v[12 + k];
            }
            a.set_state(&x, &v).unwrap();
            // Full step.
            let ku = full_k.mul_vec(&u_full);
            let f: Vec<f64> = ku.iter().map(|x| -x).collect();
            let dv = implicit_euler_increment(&full_m, &zero, &full_k, &f, &v_full, h);
            v_full.iter_mut().zip(&dv).for_each(|(v, d)| *v += d);
            u_full
                .iter_mut()
                .zip(&v_full)
                .for_each(|(u, v)| *u += h * v);
            // Positions of all nodes, without the rigid drift.
            let full = a.full_state().0.to_vec();
            for i in 0..6 {
                for c in 0..3 {
                    let reduced = full[7 * i + c];
                    let linear = x0[7 * i + c] + u_full[6 * i + c];
                    worst = worst.max((reduced - linear).abs());
                }
            }
            let rigid: Vec<f64> = (0..6)
                .flat_map(|i| (0..3).map(move |c| (i, c)))
                .map(|(i, c)| (u_full[6 * i + c] - u_full[c]).abs())
                .collect();
            amplitude = amplitude.max(rigid.iter().fold(0_f64, |s, x| s.max(*x)));
        }
        eprintln!(
            "{num_modes} modes: largest position difference {worst:.3e} m, elastic amplitude {amplitude:.3e} m, ratio {:.3e}",
            worst / amplitude
        );
        assert!(
            worst <= tol * amplitude,
            "{num_modes} modes: {worst:e} above {tol:e} of {amplitude:e}"
        );
    }
}

// One step of the linearized implicit Euler method on the reduced state, with the floating frame
// found after the step. Rotations of the boundary items turn by h w in their own frame.
fn reduced_step(a: &mut CmsAssembly, h: f64) {
    let (nb, ni, nm) = (a.sizes().0, a.sizes().1, a.sizes().2);
    let t = a.tangent_matrices(1., 1., 1.).unwrap();
    let f = a.forces(Vec3::ZERO, &vec![0.; 6 * ni]).unwrap();
    let (mut x, mut v) = a.state();
    let dv = implicit_euler_increment(&t.mass, &t.damping, &t.stiffness, &f, &v, h);
    v.iter_mut().zip(&dv).for_each(|(v, d)| *v += d);
    for i in 0..nb {
        for c in 0..3 {
            x[7 * i + c] += h * v[6 * i + c];
        }
        let w = Vec3::new(v[6 * i + 3], v[6 * i + 4], v[6 * i + 5]) * h;
        let q = Quat::new(x[7 * i + 3], x[7 * i + 4], x[7 * i + 5], x[7 * i + 6]);
        let q = if w.norm() > 0. {
            q * Quat::from_axis_angle(w.normalized(), w.norm())
        } else {
            q
        };
        let q = q.normalized();
        x[7 * i + 3..7 * i + 7].copy_from_slice(&[q.w, q.x, q.y, q.z]);
    }
    for k in 0..nm {
        x[7 * nb + k] += h * v[6 * nb + k];
    }
    a.set_state(&x, &v).unwrap();
}

// The reduced free beam of model 0 (6 modes) spins about the z axis through its center at 5 rad/s
// through 0.5 rad, from the velocities of a rigid rotation. The floating frame turns with it, and
// the quadratic velocity terms give the centripetal forces. Reference: the rigid rotation of the
// initial node positions. The centrifugal stretch of the beam (m w² L² / (8 EA) = 1.3e-7 m) is far
// below the error of the time integration, which converges: measured 1.9e-2, 2.7e-3, 3.9e-4,
// 6.8e-5 and 1.8e-5 m for h = 0.8, 0.4, 0.2, 0.1 and 0.05 ms. Declared: at most 1e-4 m for
// h = 0.1 ms, and an error at least 3 times smaller for h = 0.05 ms.
#[test]
fn reduced_beam_spins_as_a_rigid_body() {
    let input = inputs().remove(0);
    let settings = CmsSettings {
        internal_nodes_update: true,
        static_correction: false,
        automatic_gravity: false,
        ..input.settings
    };
    let solver = KrylovSchurSolver {
        tolerance: 1e-12,
        max_iterations: 500,
    };
    let (spin, angle) = (5., 0.5);
    let center = Vec3::new(0.5, 0., 0.);
    let x0 = input.model.positions.clone();
    let run = |h: f64| -> f64 {
        let mut a =
            CmsAssembly::reduce(&input.model, settings, &CmsDamping::None, 6, &solver).unwrap();
        let (x, mut v) = a.state();
        for i in 0..2 {
            let p = Vec3::new(x[7 * i], x[7 * i + 1], x[7 * i + 2]);
            let u = Vec3::new(0., 0., spin).cross(p - center);
            v[6 * i..6 * i + 6].copy_from_slice(&[u.x, u.y, u.z, 0., 0., spin]);
        }
        a.set_state(&x, &v).unwrap();
        let steps = (angle / spin / h).round() as usize;
        for _ in 0..steps {
            reduced_step(&mut a, h);
        }
        let r = Quat::from_axis_angle(Vec3::Z, spin * h * steps as f64);
        a.update_internal_state();
        let full = a.full_state().0;
        (0..6)
            .map(|i| {
                let p0 = Vec3::new(x0[7 * i], x0[7 * i + 1], x0[7 * i + 2]);
                let p = center + r.rotate(p0 - center);
                (Vec3::new(full[7 * i], full[7 * i + 1], full[7 * i + 2]) - p).norm()
            })
            .fold(0., f64::max)
    };
    let (coarse, fine) = (run(1e-4), run(5e-5));
    eprintln!("spinning beam: error {coarse:.3e} m (h = 0.1 ms), {fine:.3e} m (h = 0.05 ms)");
    assert!(coarse <= 1e-4, "{coarse:e}");
    assert!(coarse >= 3. * fine, "{coarse:e} {fine:e}");
}
