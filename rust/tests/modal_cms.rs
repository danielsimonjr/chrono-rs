//! Replay of `ChCmsAssembly` (modal-cms.sh): seven reductions of a slewing-beam part, a free
//! floating beam with an internal body and a Reissner shell, each followed by three reduced states.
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
    CmsAssembly, CmsDamping, CmsError, CmsSettings, DampingQuirks, FullModel, Mat, Modes,
    ReductionType,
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
    kind: usize,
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
        damping: rr.data().to_vec(),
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
        quirks: DampingQuirks::default(),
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

fn read_model(line: &str, check: &mut Check) -> Model {
    let Input {
        id,
        kind,
        model,
        settings,
        damping,
        modes,
        gravity,
        frequencies,
        scale_cq,
        rest: mut r,
    } = parse_model(line);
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
        kind,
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
    if model.kind != 1 && !matches!(model.id, 5) {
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
    let mut lines = include_str!("modal-cms.csv").lines();
    let mut models = 0;
    while let Some(line) = lines.next() {
        let mut model = read_model(line, &mut check);
        for _ in 0..3 {
            replay_state(&mut model, lines.next().unwrap(), &mut check);
        }
        models += 1;
    }
    assert_eq!(models, 7);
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
        quirks: DampingQuirks {
            compiled_quirks: on,
        },
        ..s
    };
    let floating = &all[5];
    assert_eq!(floating.id, 5);
    let nb6 = 6 * floating.model.boundary_items;
    let n = floating.modes.eigenvalues.len();
    for damping in [
        CmsDamping::FactorRmm { factors: vec![] },
        CmsDamping::FactorRmm {
            factors: vec![0.02],
        },
        CmsDamping::ReductionR {
            full: floating.model.damping.clone(),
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

// SetFullStateReset does nothing in the reduced state (ChCmsAssembly.cpp:1457); the default puts
// the reduced state back to the initial configuration at rest.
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
}
