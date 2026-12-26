//! Component mode synthesis (`ChCmsAssembly`). DATA input is the full model, the damping model,
//! the modes, the gravity and the reduced states; the result replaces it. All dimensions are
//! bounded before any matrix entry count is calculated.
//!
//! Input: M and K (n x n, n = 6 (boundary + internal items)), Cq (constraints x n), the
//! positions and rotations of the items (7 each), the position and rotation of the frame F0
//! (3 + 4), the damping model (kind, alpha, beta, factor count, factors, then the full damping
//! matrix for kind 4 or the reduced one for kind 5), the eigenvalues and the mode shapes (one
//! after the other) or, with flag 64, the tolerance of the Krylov-Schur solver, the gravity (3),
//! then for each state the loads on the internal items (6 per
//! item: force, torque) and the positions and velocities of the reduced state.
//!
//! Output, each vector preceded by its length and each matrix by its rows and columns (row-major):
//! the frequencies, the constraint scale, Psi, M_red, K_red, R_red, Q_0, P_perp, the
//! inertia invariants N_0, N_1, N_2 and C_red, the modal M, K, R of the initial state, the
//! eigenvalues and the eigenvectors (one per row) of the modal analysis, the damping ratios (NaN
//! where there is none), whether the static correction is used and the automatic gravity, the
//! initial full positions, then for
//! each state the frame F (position, rotation, velocity, angular velocity), its residual, the
//! local deformations u, e and edt, the quadratic velocity terms, the reduced forces, the internal
//! forces, Psi, M_red, K_red, the modal M, K, R, and the full positions and velocities. With the
//! reset flag, the reduced positions and velocities and the full ones after the reset follow. At the end the times of the
//! matrix assembly, the modal solver and the setup, s, and their sum after `ResetTimers`.
mod items;
use super::geometry::DATA;
use crate::{
    cms::{CmsAssembly, CmsDamping, CmsQuirks, CmsSettings, FullModel, Mat, Modes, ReductionType},
    math::{Quat, Vec3},
    modal_eigen::KrylovSchurSolver,
    timer::{Clock, TimedStep},
};
use std::cell::RefCell;

thread_local! {
    static PENDING: RefCell<Option<TimedStep<(), Vec<f64>>>> = const { RefCell::new(None) };
}

// Bounds of one call, below 96 MiB of Wasm memory: the dense matrices of the full model grow with
// the square of the items and constraints, those of the reduced model with the square of the
// modes, and the output with the states. 250 items, 700 modes or 100 states of a model of 120
// items took 242 to 390 MiB.
const MAX_ITEMS: usize = 120;
const MAX_CONSTRAINTS: usize = 720;
const MAX_MODES: usize = 100;
const MAX_STATES: usize = 100;
const MAX_OUTPUT: usize = 1 << 20;

// Length of the output: the reduction, then each state (see the module documentation).
fn output_length(nb: usize, ni: usize, nci: usize, nm: usize, states: usize) -> usize {
    let items = nb + ni;
    let n_red = 6 * nb + nm;
    let square = 2 + n_red * n_red;
    let psi = 2 + (6 * items + nci) * n_red;
    let reduction = (1 + nm) + 1 + psi + 10 * square + (2 + 6 * n_red) + (2 + 9 * n_red);
    // The modal analysis (at most nm modes of at most 6 items rows), the damping ratios, two flags
    // and the initial state.
    let analysis = (1 + nm) + (2 + nm * 6 * items) + (1 + nm) + 2 + (1 + 7 * items);
    let state =
        19 + 5 * (1 + n_red) + (1 + 6 * ni) + psi + 5 * square + (1 + 7 * items) + (1 + 6 * items);
    let reset = (1 + 7 * nb + nm) + (1 + n_red) + (1 + 7 * items) + (1 + 6 * items);
    reduction + analysis + states * state + reset + 4
}

async fn reduce_and_replay(
    input: Vec<f64>,
    sizes: [usize; 6],
    flags: u32,
    mut clock: Clock,
) -> Option<Vec<f64>> {
    let [nb, ni, ncb, nci, num_modes, states] = sizes;
    if nb > MAX_ITEMS
        || ni > MAX_ITEMS - nb
        || ncb > MAX_CONSTRAINTS
        || nci > MAX_CONSTRAINTS - ncb
        || states > MAX_STATES
        || num_modes > MAX_MODES.min(6 * (nb + ni))
        || output_length(nb, ni, nci, num_modes + 1, states) > MAX_OUTPUT
    {
        return None;
    }
    let n = 6 * (nb + ni);
    let mut input = &input[..];
    let mut take = |k: usize| input.split_off(..k);
    let mass = take(n * n)?.to_vec();
    let stiffness = take(n * n)?.to_vec();
    let jacobian = take((ncb + nci) * n)?.to_vec();
    let positions = take(7 * (nb + ni))?.to_vec();
    let &[px, py, pz, qw, qx, qy, qz] = take(7)? else {
        return None;
    };
    let model = FullModel {
        boundary_items: nb,
        internal_items: ni,
        boundary_constraints: ncb,
        internal_constraints: nci,
        mass,
        stiffness,
        jacobian,
        positions,
        frame_position: Vec3::new(px, py, pz),
        frame_rotation: Quat::new(qw, qx, qy, qz),
    };
    let herting = flags & 1 != 0;
    let settings = CmsSettings {
        reduction: if herting {
            ReductionType::Herting
        } else {
            ReductionType::CraigBampton
        },
        static_correction: flags & 2 != 0,
        internal_nodes_update: flags & 4 != 0,
        automatic_gravity: flags & 8 != 0,
        modal_solver: Default::default(),
        quirks: CmsQuirks {
            compiled_quirks: flags & 16 != 0,
        },
    };
    let &[kind, alpha, beta, count] = take(4)? else {
        return None;
    };
    if !(count >= 0. && count.fract() == 0. && count <= n as f64) {
        return None;
    }
    let factors = take(count as usize)?.to_vec();
    let nsc = usize::from(settings.static_correction && settings.internal_nodes_update);
    let n_red = 6 * nb + num_modes + nsc;
    let damping = match kind {
        0. => CmsDamping::None,
        1. => CmsDamping::Rayleigh { alpha, beta },
        2. => CmsDamping::FactorRmm { factors },
        3. => CmsDamping::FactorRayleigh {
            factors,
            alpha,
            beta,
        },
        4. => CmsDamping::ReductionR {
            full: take(n * n)?.to_vec(),
        },
        5. => CmsDamping::Custom {
            reduced: take(n_red * n_red)?.to_vec(),
        },
        _ => return None,
    };
    let rows = if herting { n } else { 6 * ni };
    // With flag 64 the modes come from the Krylov-Schur solver, of the given tolerance.
    let solver = if flags & 64 != 0 {
        let &[tolerance] = take(1)? else {
            return None;
        };
        if !(tolerance > 0. && tolerance < 1.) {
            return None;
        }
        Some(KrylovSchurSolver {
            tolerance,
            max_iterations: 500,
        })
    } else {
        None
    };
    let modes = match solver {
        Some(_) => None,
        None => {
            let eigenvalues = take(num_modes)?.to_vec();
            let vectors = (0..num_modes)
                .map(|_| take(rows).map(<[f64]>::to_vec))
                .collect::<Option<_>>()?;
            Some(Modes {
                eigenvalues,
                vectors,
            })
        }
    };
    let &[gx, gy, gz] = take(3)? else {
        return None;
    };
    let gravity = Vec3::new(gx, gy, gz);
    let mut a = match (modes, solver) {
        (Some(modes), _) => CmsAssembly::reduce_with_modes(&model, settings, &damping, modes),
        (None, Some(solver)) => {
            let clock = async || clock.now().await;
            CmsAssembly::reduce_timed(&model, settings, &damping, num_modes, &solver, clock).await?
        }
        (None, None) => return None,
    }
    .ok()?;
    let push = |out: &mut Vec<f64>, m: &Mat| {
        out.extend([m.rows() as f64, m.cols() as f64]);
        out.extend_from_slice(m.data());
    };
    let list = |out: &mut Vec<f64>, v: &[f64]| {
        out.push(v.len() as f64);
        out.extend_from_slice(v);
    };
    let mut out = Vec::with_capacity(output_length(nb, ni, nci, n_red - 6 * nb, states));
    list(&mut out, a.frequencies());
    out.push(a.constraint_scale());
    push(&mut out, a.reduction_matrix());
    let (m_red, k_red, r_red) = a.reduced_matrices();
    for m in [m_red, k_red, r_red] {
        push(&mut out, m);
    }
    let (q0, p_perp) = a.projections();
    push(&mut out, q0);
    push(&mut out, p_perp);
    let (n_red_m, c_red) = a.inertia_invariants_matrices();
    for m in n_red_m.iter().chain([c_red]) {
        push(&mut out, m);
    }
    let t = a.modal_matrices();
    for m in [&t.mass, &t.stiffness, &t.damping] {
        push(&mut out, m);
    }
    list(&mut out, a.eigenvalues());
    out.extend([a.eigenvectors().len() as f64, rows as f64]);
    out.extend(a.eigenvectors().iter().flatten());
    let ratios: Vec<f64> = a
        .damping_ratios()
        .iter()
        .map(|z| z.unwrap_or(f64::NAN))
        .collect();
    list(&mut out, &ratios);
    out.extend([
        f64::from(u8::from(a.uses_static_correction())),
        f64::from(u8::from(a.settings().automatic_gravity)),
    ]);
    list(&mut out, a.initial_state());
    let (x0, v0) = a.state();
    for _ in 0..states {
        let applied = take(6 * ni)?;
        let x = take(x0.len())?;
        let v = take(v0.len())?;
        // As Chrono, update when the state is scattered and once more.
        a.set_state(x, v).ok()?;
        a.update().ok()?;
        let (f, residual) = a.floating_frame();
        let (p, q, u, w) = (f.position, f.rotation, f.velocity, f.angular_velocity);
        out.extend([
            p.x, p.y, p.z, q.w, q.x, q.y, q.z, u.x, u.y, u.z, w.x, w.y, w.z,
        ]);
        out.extend_from_slice(residual);
        let d = a.local_deformations();
        list(&mut out, &d.displacement);
        list(&mut out, &d.elastic);
        list(&mut out, &d.elastic_velocity);
        list(
            &mut out,
            &a.quadratic_velocity_terms(&a.local_velocities()).ok()?,
        );
        list(&mut out, &a.forces(gravity, applied).ok()?);
        list(&mut out, a.internal_forces());
        let t = a.tangent_matrices(1., 1., 1.).ok()?;
        push(&mut out, a.reduction_matrix());
        let (m_red, k_red, _) = a.reduced_matrices();
        push(&mut out, m_red);
        push(&mut out, k_red);
        for m in [&t.mass, &t.stiffness, &t.damping] {
            push(&mut out, m);
        }
        // Without the update of the internal nodes, bring the full state up to date on request.
        if !settings.internal_nodes_update {
            a.update_internal_state();
        }
        let (full_x, full_v) = a.full_state();
        list(&mut out, full_x);
        list(&mut out, full_v);
    }
    if flags & 32 != 0 {
        a.reset(settings.quirks.compiled_quirks);
        let (x, v) = a.state();
        list(&mut out, &x);
        list(&mut out, &v);
        let (full_x, full_v) = a.full_state();
        list(&mut out, full_x);
        list(&mut out, full_v);
    }
    out.extend([
        a.time_matrix_assembly(),
        a.time_modal_solver(),
        a.time_setup(),
    ]);
    a.reset_timers();
    out.push(a.time_matrix_assembly() + a.time_modal_solver() + a.time_setup());
    input.is_empty().then_some(out)
}

/// Reduce the model on DATA and replay its reduced states, with the clock of the caller: go on with
/// [cms_reduce_resume]. `flags`:
/// 1 Herting, 2 static correction, 4 update of the internal nodes, 8 automatic gravity,
/// 16 compiled quirks (damping inputs and the floating frame iteration of Chrono), 32 reset to the
/// initial state after the states (`SetFullStateReset`), 64 modes from the Krylov-Schur solver
/// (`DoModalReduction` with `ChModalAnalysisUndamped<ChGeneralizedEigenSolverKrylovSchur>`): the
/// input then holds the solver tolerance in place of the eigenvalues and shapes, and only these
/// reductions read the clock. False while a reduction is under way.
#[no_mangle]
pub extern "C" fn cms_reduce_begin(
    nb: usize,
    ni: usize,
    ncb: usize,
    nci: usize,
    num_modes: usize,
    states: usize,
    flags: u32,
) -> bool {
    if PENDING.with_borrow(Option::is_some) {
        return false;
    }
    let (input, sizes) = (DATA.take(), [nb, ni, ncb, nci, num_modes, states]);
    PENDING.set(Some(TimedStep::new(|time| async move {
        (
            (),
            reduce_and_replay(input, sizes, flags, Clock::manual(&time)).await,
        )
    })));
    true
}

/// Go on with the reduction at `now`, ns: 0 when it reads its clock again, -1 for invalid input, a failed reduction or
/// none begun, else the number of results, which are in DATA.
#[no_mangle]
pub extern "C" fn cms_reduce_resume(now: u64) -> i32 {
    let Some(mut step) = PENDING.take() else {
        return -1;
    };
    match step.resume(now) {
        None => {
            PENDING.set(Some(step));
            0
        }
        Some(((), Some(out))) => {
            let length = out.len() as i32;
            DATA.set(out);
            length
        }
        Some(((), None)) => -1,
    }
}

/// Drop a reduction before its end. False without one.
#[no_mangle]
pub extern "C" fn cms_reduce_cancel() -> bool {
    PENDING.take().is_some()
}
