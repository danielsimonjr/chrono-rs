//! Projected Jacobi, Chrono PSOR, APGD, ADMM and BB. INPUT holds little-endian f64 values:
//! inverse masses and free velocities (masses and RHS for lumped solves),
//! then each row's flags, lower, upper, bias,
//! compliance, initial impulse, entry count and (index, coefficient) pairs.
//! Contact solves append (slide, roll, spin) triples. The sliding-only
//! Jacobi, ADMM and BB entry points take one coefficient per contact.
//! Warm ADMM calls append the previous velocity vector after the coefficients.

use super::geometry::{index, DATA, INPUT};
use crate::solver::{
    evaluate_descriptor, Admm, AdmmMass, AdmmOptions, AdmmStepPolicy, AdmmSteps, Apgd, Bb,
    BbOptions, ChronoPsor, Constraint, JacobiSolution, LumpedSolver, PJacobi, SolveError,
};

enum Method {
    Descriptor,
    Refine(f64),
    PJacobi(PJacobi),
    ChronoPsor(ChronoPsor),
    PJacobiRecorded(PJacobi),
    ChronoPsorRecorded(ChronoPsor),
    LumpedPsor(ChronoPsor),
    LumpedPsorRecorded(ChronoPsor),
    Apgd(Apgd, bool),
    ArchivedApgd(Apgd),
    Bb(Bb, BbOptions),
    Admm {
        solver: Admm,
        steps: AdmmSteps,
        nesterov: bool,
        precondition: bool,
        rho_bilaterals: f64,
        warm: bool,
        block_words: usize,
        record: bool,
        /// Index of a direct solver of the instance.
        engine: Option<usize>,
    },
}

impl Method {
    fn mass_words(&self, n: usize) -> usize {
        match self {
            Self::Descriptor => 0,
            Self::Admm { block_words, .. } if *block_words != 0 => *block_words,
            _ => n,
        }
    }
}

fn values(input: &[u8]) -> impl Iterator<Item = f64> + '_ {
    input
        .as_chunks::<8>()
        .0
        .iter()
        .map(|v| f64::from_le_bytes(*v))
}

/// INPUT contains velocity and sparse rows including impulses. There is no
/// mass vector or friction array. DATA holds maximum violation, maximum
/// scalar complementarity error, then one physical residual per row.
#[no_mangle]
pub extern "C" fn descriptor_diagnostics(
    n: usize,
    rows: usize,
    entries: usize,
    contacts: usize,
) -> i32 {
    run(n, rows, entries, contacts, 0, 0, Method::Descriptor)
}

/// Active-set correction of [crate::solver::refine] on scalar rows without friction. DATA holds the velocity and one impulse per
/// row; -2 reports rows without a consistent active set (more than REFINE_MAX_ROWS rows, rows that contradict each other).
#[no_mangle]
pub extern "C" fn solve_refine(n: usize, rows: usize, entries: usize, tolerance: f64) -> i32 {
    if !tolerance.is_finite() || tolerance < 0. || rows > crate::solver::REFINE_MAX_ROWS {
        return -1;
    }
    run(n, rows, entries, 0, 0, 0, Method::Refine(tolerance))
}

/// ChSolver flags for ChSolverLumped (0) or ChSolverLumpedPSOR (1).
#[no_mangle]
pub extern "C" fn lumped_solver_info(kind: u32) -> i32 {
    let solver = match kind {
        0 => LumpedSolver::Explicit,
        1 => LumpedSolver::Psor,
        _ => return -1,
    };
    DATA.with_borrow_mut(|data| {
        data.clear();
        data.extend([
            f64::from(solver.is_iterative()),
            f64::from(solver.is_direct()),
            f64::from(solver.solve_requires_matrix()),
        ]);
        data.len() as i32
    })
}

/// Read mass and RHS from INPUT, returning n accelerations in DATA.
#[no_mangle]
pub extern "C" fn solve_lumped(n: usize) -> i32 {
    INPUT.with_borrow(|input| {
        if !(1..=100_000).contains(&n) || input.len() != 16 * n {
            return -1;
        }
        let data: Vec<_> = values(input).collect();
        let (mass, rhs) = data.split_at(n);
        match crate::solver::lumped_acceleration(mass, rhs) {
            Ok(acceleration) => output(&[], acceleration, &[]),
            Err(SolveError::NumericalOverflow) => -3,
            Err(_) => -1,
        }
    })
}

#[no_mangle]
pub extern "C" fn solve_pjacobi(
    n: usize,
    rows: usize,
    entries: usize,
    max_iterations: usize,
    tolerance: f64,
    omega: f64,
    sharpness: f64,
    warm_start: u32,
) -> i32 {
    solve_pjacobi_contacts(
        n,
        rows,
        entries,
        max_iterations,
        tolerance,
        omega,
        sharpness,
        warm_start,
        0,
    )
}

macro_rules! contact_export {
    ($name:ident, $solver:ident, $method:ident, $width:literal) => {
        #[no_mangle]
        pub extern "C" fn $name(
            n: usize,
            rows: usize,
            entries: usize,
            max_iterations: usize,
            tolerance: f64,
            omega: f64,
            sharpness: f64,
            warm_start: u32,
            contacts: usize,
        ) -> i32 {
            let solver = $solver {
                max_iterations,
                tolerance,
                omega,
                sharpness,
                warm_start: warm_start != 0,
            };
            run(
                n,
                rows,
                entries,
                contacts,
                $width,
                warm_start,
                Method::$method(solver),
            )
        }
    };
}

contact_export!(solve_pjacobi_contacts, PJacobi, PJacobi, 1);
contact_export!(solve_pjacobi_resistance, PJacobi, PJacobi, 3);
contact_export!(solve_chrono_psor, ChronoPsor, ChronoPsor, 3);
contact_export!(solve_lumped_psor, ChronoPsor, LumpedPsor, 3);
// Recording entry points take three coefficients per contact and append
// violation and delta-lambda histories padded to max_iterations.
contact_export!(
    solve_lumped_psor_recorded,
    ChronoPsor,
    LumpedPsorRecorded,
    3
);
contact_export!(solve_pjacobi_recorded, PJacobi, PJacobiRecorded, 3);
contact_export!(
    solve_chrono_psor_recorded,
    ChronoPsor,
    ChronoPsorRecorded,
    3
);

/// Returns the number of output doubles: iteration index, residual, convergence
/// flag, velocities and multipliers. Negative values signal a failed solve.
#[no_mangle]
pub extern "C" fn solve_apgd(
    n: usize,
    rows: usize,
    entries: usize,
    max_iterations: usize,
    tolerance: f64,
    warm_start: u32,
    contacts: usize,
) -> i32 {
    solve_apgd_diagnostics(
        n,
        rows,
        entries,
        max_iterations,
        tolerance,
        warm_start,
        contacts,
        0,
    )
}

/// Explicit compatibility entry for historical APGD contact traces at 47d2a9b0d1.
#[no_mangle]
pub extern "C" fn solve_apgd_archived(
    n: usize,
    rows: usize,
    entries: usize,
    max_iterations: usize,
    tolerance: f64,
    warm_start: u32,
    contacts: usize,
) -> i32 {
    let solver = Apgd {
        max_iterations,
        tolerance,
        warm_start: warm_start != 0,
    };
    run(
        n,
        rows,
        entries,
        contacts,
        3,
        warm_start,
        Method::ArchivedApgd(solver),
    )
}

/// Same input and output as solve_apgd. With record=1, append GetError
/// followed by violation and delta-lambda histories of max_iterations each.
#[no_mangle]
pub extern "C" fn solve_apgd_diagnostics(
    n: usize,
    rows: usize,
    entries: usize,
    max_iterations: usize,
    tolerance: f64,
    warm_start: u32,
    contacts: usize,
    record: u32,
) -> i32 {
    if record > 1 {
        return -1;
    }
    let solver = Apgd {
        max_iterations,
        tolerance,
        warm_start: warm_start != 0,
    };
    run(
        n,
        rows,
        entries,
        contacts,
        3,
        warm_start,
        Method::Apgd(solver, record != 0),
    )
}

/// Sliding contacts only. DATA contains iteration count, absolute and relative
/// projected norms, convergence flag, velocities and multipliers.
#[no_mangle]
pub extern "C" fn solve_bb_contacts(
    n: usize,
    rows: usize,
    entries: usize,
    max_iterations: usize,
    tolerance: f64,
    warm_start: u32,
    contacts: usize,
    precondition: u32,
) -> i32 {
    if contacts.checked_mul(3) != Some(rows) {
        return -1;
    }
    let options = BbOptions::default();
    solve_bb_configured(
        n,
        rows,
        entries,
        max_iterations,
        tolerance,
        warm_start,
        contacts,
        precondition,
        options.armijo_window,
        options.armijo_backtrace,
        0,
    )
}

/// Leading scalar rows, then sliding contacts as in solve_bb_contacts. If
/// record is enabled, append violation and delta histories to the result.
#[no_mangle]
pub extern "C" fn solve_bb_configured(
    n: usize,
    rows: usize,
    entries: usize,
    max_iterations: usize,
    tolerance: f64,
    warm_start: u32,
    contacts: usize,
    precondition: u32,
    armijo_window: usize,
    armijo_backtrace: usize,
    record: u32,
) -> i32 {
    // Bound extra retries for custom backtrace limits and scans of past
    // objectives. Keep the original budget for calls with default settings.
    if precondition > 1
        || record > 1
        || armijo_backtrace > 256
        || armijo_window > i32::MAX as usize
        || max_iterations > 100_000
        || (armijo_window.min(max_iterations) as u64 * max_iterations as u64 > 100_000_000)
        || ((n as u64 + rows as u64 + entries as u64)
            * max_iterations as u64
            * (1 + armijo_backtrace.saturating_sub(3)) as u64
            > 100_000_000)
    {
        return -1;
    }
    let options = BbOptions {
        armijo_window,
        armijo_backtrace,
        record_violation: record != 0,
    };
    let solver = Bb {
        max_iterations,
        tolerance,
        warm_start: warm_start != 0,
        precondition: precondition != 0,
    };
    run(
        n,
        rows,
        entries,
        contacts,
        1,
        warm_start,
        Method::Bb(solver, options),
    )
}

macro_rules! admm_export {
    ($name:ident, $mixed:ident, $warm:ident, $fast:literal) => {
        /// Cold-start ADMM, bilateral rows then sliding triples. DATA holds completed solves, primal
        /// and dual infinity norms, convergence flag, velocities and KKT impulses.
        #[no_mangle]
        pub extern "C" fn $name(
            n: usize,
            rows: usize,
            entries: usize,
            contacts: usize,
            max_iterations: usize,
            primal_tolerance: f64,
            dual_tolerance: f64,
            rho: f64,
            sigma: f64,
            adaptive: u32,
        ) -> i32 {
            $mixed(
                n,
                rows,
                entries,
                contacts,
                max_iterations,
                primal_tolerance,
                dual_tolerance,
                rho,
                sigma,
                adaptive,
                Admm::DEFAULT_RHO_BILATERALS,
            )
        }

        /// Same input with a fixed positive penalty for the bilateral rows.
        #[no_mangle]
        pub extern "C" fn $mixed(
            n: usize,
            rows: usize,
            entries: usize,
            contacts: usize,
            max_iterations: usize,
            primal_tolerance: f64,
            dual_tolerance: f64,
            rho: f64,
            sigma: f64,
            adaptive: u32,
            rho_bilaterals: f64,
        ) -> i32 {
            $warm(
                n,
                rows,
                entries,
                contacts,
                max_iterations,
                primal_tolerance,
                dual_tolerance,
                rho,
                sigma,
                adaptive,
                rho_bilaterals,
                0,
            )
        }

        /// When warm_start is 1, read prior impulses from the rows and append
        /// n prior velocities after all friction coefficients in INPUT.
        #[no_mangle]
        pub extern "C" fn $warm(
            n: usize,
            rows: usize,
            entries: usize,
            contacts: usize,
            max_iterations: usize,
            primal_tolerance: f64,
            dual_tolerance: f64,
            rho: f64,
            sigma: f64,
            adaptive: u32,
            rho_bilaterals: f64,
            warm_start: u32,
        ) -> i32 {
            solve_admm_configured(
                n,
                rows,
                entries,
                contacts,
                max_iterations,
                primal_tolerance,
                dual_tolerance,
                rho,
                sigma,
                adaptive,
                rho_bilaterals,
                warm_start,
                u32::from($fast),
                0,
            )
        }
    };
}
admm_export!(
    solve_admm_contacts,
    solve_admm_mixed,
    solve_admm_warm,
    false
);
admm_export!(
    solve_admm_nesterov,
    solve_admm_nesterov_mixed,
    solve_admm_nesterov_warm,
    true
);

/// Same layout as solve_admm_warm, with optional Nesterov acceleration
/// and Schur diagonal preconditioning. All switches must be 0 or 1.
#[no_mangle]
pub extern "C" fn solve_admm_configured(
    n: usize,
    rows: usize,
    entries: usize,
    contacts: usize,
    max_iterations: usize,
    primal_tolerance: f64,
    dual_tolerance: f64,
    rho: f64,
    sigma: f64,
    adaptive: u32,
    rho_bilaterals: f64,
    warm_start: u32,
    nesterov: u32,
    precondition: u32,
) -> i32 {
    solve_admm_packed(
        n,
        rows,
        entries,
        contacts,
        max_iterations,
        primal_tolerance,
        dual_tolerance,
        rho,
        sigma,
        adaptive,
        rho_bilaterals,
        warm_start,
        nesterov,
        precondition,
        0,
    )
}

/// A nonzero block_words replaces the n inverse masses with that many
/// f64 words, repeated (width, width * width row-major inverse mass entries).
/// A zero count retains the diagonal input of solve_admm_configured.
#[no_mangle]
pub extern "C" fn solve_admm_packed(
    n: usize,
    rows: usize,
    entries: usize,
    contacts: usize,
    max_iterations: usize,
    primal_tolerance: f64,
    dual_tolerance: f64,
    rho: f64,
    sigma: f64,
    adaptive: u32,
    rho_bilaterals: f64,
    warm_start: u32,
    nesterov: u32,
    precondition: u32,
    block_words: usize,
) -> i32 {
    if adaptive > 1 {
        return -1;
    }
    let defaults = AdmmSteps::default();
    solve_admm_adjusted(
        n,
        rows,
        entries,
        contacts,
        max_iterations,
        primal_tolerance,
        dual_tolerance,
        rho,
        sigma,
        if adaptive == 1 { 2 } else { 0 },
        rho_bilaterals,
        warm_start,
        nesterov,
        precondition,
        block_words,
        defaults.each,
        defaults.threshold,
        defaults.max_factor,
    )
}

/// Same layout as solve_admm_packed. Policy follows ChSolverADMM::AdmmStepType
/// (0 NONE, 1 BALANCED_UNSCALED, 2 BALANCED_FAST, 3 BALANCED_RANGE).
#[no_mangle]
pub extern "C" fn solve_admm_adjusted(
    n: usize,
    rows: usize,
    entries: usize,
    contacts: usize,
    max_iterations: usize,
    primal_tolerance: f64,
    dual_tolerance: f64,
    rho: f64,
    sigma: f64,
    policy: u32,
    rho_bilaterals: f64,
    warm_start: u32,
    nesterov: u32,
    precondition: u32,
    block_words: usize,
    each: usize,
    threshold: f64,
    max_factor: f64,
) -> i32 {
    solve_admm_diagnostics(
        n,
        rows,
        entries,
        contacts,
        max_iterations,
        primal_tolerance,
        dual_tolerance,
        rho,
        sigma,
        policy,
        rho_bilaterals,
        warm_start,
        nesterov,
        precondition,
        block_words,
        each,
        threshold,
        max_factor,
        0,
        0,
    )
}

pub(super) fn admm_policy(code: u32) -> Option<AdmmStepPolicy> {
    match code {
        0 => Some(AdmmStepPolicy::None),
        1 => Some(AdmmStepPolicy::BalancedUnscaled),
        2 => Some(AdmmStepPolicy::BalancedFast),
        3 => Some(AdmmStepPolicy::BalancedRange),
        _ => None,
    }
}

/// Same input as solve_admm_adjusted. If record=1, DATA appends Chrono's
/// violation and delta-lambda vectors, each padded to max_iterations.
/// A nonzero engine is one more than the index of direct_ls_new whose solver
/// factors the KKT matrix, without a record.
#[no_mangle]
pub extern "C" fn solve_admm_diagnostics(
    n: usize,
    rows: usize,
    entries: usize,
    contacts: usize,
    max_iterations: usize,
    primal_tolerance: f64,
    dual_tolerance: f64,
    rho: f64,
    sigma: f64,
    policy: u32,
    rho_bilaterals: f64,
    warm_start: u32,
    nesterov: u32,
    precondition: u32,
    block_words: usize,
    each: usize,
    threshold: f64,
    max_factor: f64,
    record: u32,
    engine: usize,
) -> i32 {
    let Some(policy) = admm_policy(policy) else {
        return -1;
    };
    let steps = AdmmSteps {
        policy,
        each,
        threshold,
        max_factor,
    };
    if each == 0
        || record > 1
        || (engine != 0 && record != 0)
        || block_words > 1_000_000
        || nesterov > 1
        || precondition > 1
        || contacts > rows / 3
        || rows > crate::dense::MAX_DOF
        || entries > 1_000_000
        || max_iterations > 100_000
    {
        return -1;
    }
    // Bound assembly, triangular solves and worst-case refactorizations.
    let m = rows as u64;
    let it = max_iterations as u64;
    let factors = if policy != AdmmStepPolicy::None && contacts != 0 {
        1 + it.div_ceil(each as u64)
    } else {
        1
    };
    // Each block contributes at most width^3/6 Cholesky terms and
    // three width^2 passes per row (assemble, clear, reconstruct).
    let block_work = block_words as u64 * (3 * m + (crate::dense::MAX_DOF as u64).div_ceil(6));
    if block_work + m * (entries as u64) + it * m * m + factors * m * m * m / 6 > 100_000_000 {
        return -1;
    }
    // The factors of an engine are full in the worst case.
    if engine != 0 {
        let size = (n as u64).saturating_add(m);
        if size > 1000 || (it + factors * size) * size * size > 2_000_000_000 {
            return -1;
        }
    }
    let solver = Admm {
        max_iterations,
        primal_tolerance,
        dual_tolerance,
        rho,
        sigma,
        adaptive: policy != AdmmStepPolicy::None,
    };
    run(
        n,
        rows,
        entries,
        contacts,
        1,
        warm_start,
        Method::Admm {
            solver,
            steps,
            engine: engine.checked_sub(1),
            nesterov: nesterov != 0,
            precondition: precondition != 0,
            rho_bilaterals,
            warm: warm_start != 0,
            block_words,
            record: record != 0,
        },
    )
}

fn run(
    n: usize,
    rows: usize,
    entries: usize,
    contacts: usize,
    width: usize,
    warm_start: u32,
    method: Method,
) -> i32 {
    // APGD and BB matrix-free products also sweep the velocity vector each trial.
    let (iterations, extra) = match &method {
        Method::Descriptor | Method::Refine(_) => (1, 0),
        Method::PJacobi(s) | Method::PJacobiRecorded(s) => (s.max_iterations, 0),
        Method::ChronoPsor(s)
        | Method::ChronoPsorRecorded(s)
        | Method::LumpedPsor(s)
        | Method::LumpedPsorRecorded(s) => (s.max_iterations, 0),
        Method::Apgd(s, _) | Method::ArchivedApgd(s) => (s.max_iterations, n),
        Method::Admm { solver, .. } => (solver.max_iterations, 0),
        Method::Bb(s, _) => (s.max_iterations, n),
    };
    if !(1..=100_000).contains(&n)
        || rows > 100_000
        || contacts > rows / 3
        || entries > 1_000_000
        || !(1..=100_000).contains(&iterations)
        || rows + entries + extra > 100_000_000 / iterations
        || warm_start > 1
    {
        return -1;
    }
    INPUT.with_borrow(|input| {
        let previous = if matches!(&method, Method::Admm { warm: true, .. }) {
            n
        } else {
            0
        };
        if input.len()
            != 8 * (method.mass_words(n) + n + 7 * rows + 2 * entries + width * contacts + previous)
        {
            return -1;
        }
        solve(input, n, rows, entries, contacts, width, method).unwrap_or(-1)
    })
}

fn solve(
    input: &[u8],
    n: usize,
    rows: usize,
    mut entries: usize,
    contacts: usize,
    width: usize,
    method: Method,
) -> Option<i32> {
    let mut values = values(input);
    let mass: Vec<_> = values.by_ref().take(method.mass_words(n)).collect();
    let vector: Vec<_> = values.by_ref().take(n).collect();
    let mut constraints = Vec::with_capacity(rows);
    for _ in 0..rows {
        // Bit 0 selects unilateral. Bits 1 and 2 indicate finite bounds.
        let flags = index(values.next()?)?;
        let lower = values.next()?;
        let upper = values.next()?;
        if !lower.is_finite()
            || !upper.is_finite()
            || (flags & 2 == 0 && lower != 0.)
            || (flags & 4 == 0 && upper != 0.)
        {
            return None;
        }
        let bias = values.next()?;
        let compliance = values.next()?;
        let lambda = values.next()?;
        let count = index(values.next()?)?;
        entries = entries.checked_sub(count)?;
        if count > n || !lambda.is_finite() {
            return None;
        }
        let mut jacobian = Vec::with_capacity(count);
        for _ in 0..count {
            jacobian.push((index(values.next()?)?, values.next()?));
        }
        let mut row = match flags {
            0 => Constraint::bilateral(jacobian, bias),
            1 => Constraint::unilateral(jacobian, bias),
            2 => Constraint::bounded(jacobian, bias, lower, f64::INFINITY),
            4 => Constraint::bounded(jacobian, bias, f64::NEG_INFINITY, upper),
            6 => Constraint::bounded(jacobian, bias, lower, upper),
            _ => return None,
        };
        row.compliance = compliance;
        row.lambda = lambda;
        constraints.push(row);
    }
    if entries != 0 {
        return None;
    }
    let mut joint_rows = rows;
    let mut friction = Vec::with_capacity(contacts);
    for _ in 0..contacts {
        let mu = if width == 0 {
            [0.; 3]
        } else if width == 3 {
            [values.next()?, values.next()?, values.next()?]
        } else {
            [values.next()?, 0., 0.]
        };
        joint_rows = joint_rows.checked_sub(if mu[1] > 0. || mu[2] > 0. { 6 } else { 3 })?;
        friction.push(mu);
    }
    let result = match method {
        Method::Descriptor => evaluate_descriptor(&vector, &constraints, contacts)
            .map(|d| output(&[d.max_violation, d.max_feasibility], d.residuals, &[])),
        Method::Refine(tolerance) => {
            return Some(
                match crate::solver::refine(&mass, &vector, &mut constraints, tolerance) {
                    Some(velocity) => output(&[], velocity, &constraints),
                    None => -2,
                },
            );
        }
        Method::PJacobi(solver) => solver
            .solve_resistance(&mass, &vector, &mut constraints, joint_rows, &friction)
            .map(|s| sweep_output(s, &constraints)),
        Method::ChronoPsor(solver) => solver
            .solve_resistance(&mass, &vector, &mut constraints, joint_rows, &friction)
            .map(|s| sweep_output(s, &constraints)),
        Method::PJacobiRecorded(solver) => solver
            .solve_recorded(&mass, &vector, &mut constraints, joint_rows, &friction)
            .map(|(s, h)| {
                sweep_output(s, &constraints);
                append_history(None, h.violation, h.delta_lambda)
            }),
        Method::ChronoPsorRecorded(solver) => solver
            .solve_recorded(&mass, &vector, &mut constraints, joint_rows, &friction)
            .map(|(s, h)| {
                sweep_output(s, &constraints);
                append_history(None, h.violation, h.delta_lambda)
            }),
        Method::LumpedPsorRecorded(solver) => solver
            .solve_lumped_recorded(&mass, &vector, &mut constraints, joint_rows, &friction)
            .map(|(s, h)| {
                sweep_output(s, &constraints);
                append_history(None, h.violation, h.delta_lambda)
            }),
        Method::LumpedPsor(solver) => solver
            .solve_lumped_resistance(&mass, &vector, &mut constraints, joint_rows, &friction)
            .map(|s| sweep_output(s, &constraints)),
        Method::Admm {
            solver,
            steps,
            nesterov,
            precondition,
            rho_bilaterals,
            warm,
            block_words,
            record,
            engine,
        } => {
            let mu: Vec<_> = friction.iter().map(|v| v[0]).collect();
            let previous = warm.then(|| values.collect::<Vec<_>>());
            let options = AdmmOptions {
                nesterov,
                precondition,
                rho_bilaterals,
                warm_velocity: previous.as_deref(),
            };
            let mut blocks = Vec::new();
            let inverse = if block_words == 0 {
                AdmmMass::Diagonal(&mass)
            } else {
                let mut packed = mass.as_slice();
                while let Some((&width, remaining)) = packed.split_first() {
                    let width = index(width)?;
                    if !(1..=crate::dense::MAX_DOF).contains(&width) || blocks.len() >= n {
                        return None;
                    }
                    let (block, rest) = remaining.split_at_checked(width * width)?;
                    blocks.push(block);
                    packed = rest;
                }
                AdmmMass::Blocks(&blocks)
            };
            if let Some(id) = engine {
                super::descriptor::direct::with_direct_solver(id, |engine| {
                    solver.solve_with_engine(
                        engine,
                        inverse,
                        &vector,
                        &mut constraints,
                        &mu,
                        options,
                        steps,
                    )
                })?
                .map(|s| (s, None))
            } else if record {
                solver
                    .solve_recorded(inverse, &vector, &mut constraints, &mu, options, steps)
                    .map(|(s, history)| (s, Some(history)))
            } else {
                match inverse {
                    AdmmMass::Diagonal(diag) => solver.solve_with_steps(
                        diag,
                        &vector,
                        &mut constraints,
                        &mu,
                        options,
                        steps,
                    ),
                    AdmmMass::Blocks(blocks) => solver.solve_blocks_with_steps(
                        blocks,
                        &vector,
                        &mut constraints,
                        &mu,
                        options,
                        steps,
                    ),
                }
                .map(|s| (s, None))
            }
            .map(|(s, history)| {
                let header = [
                    s.iterations as f64,
                    s.primal,
                    s.dual,
                    f64::from(s.converged),
                ];
                let count = output(&header, s.velocity, &constraints);
                history.map_or(count, |h| append_history(None, h.violation, h.delta_lambda))
            })
        }
        Method::Bb(solver, options) => {
            let mu: Vec<_> = friction.iter().map(|v| v[0]).collect();
            solver
                .solve_chrono(&mass, &vector, &mut constraints, &mu, options)
                .map(|(s, history)| {
                    let header = [
                        s.iterations as f64,
                        s.residual,
                        s.relative_residual,
                        f64::from(s.converged),
                    ];
                    let count = output(&header, s.velocity, &constraints);
                    history.map_or(count, |h| append_history(None, h.violation, h.delta_lambda))
                })
        }
        Method::ArchivedApgd(solver) => solver
            .solve_archived(&mass, &vector, &mut constraints, joint_rows, &friction)
            .map(|s| {
                let header = [s.iterations as f64, s.residual, f64::from(s.converged)];
                output(&header, s.velocity, &constraints)
            }),
        Method::Apgd(solver, record) => if record {
            solver
                .solve_recorded(&mass, &vector, &mut constraints, joint_rows, &friction)
                .map(|(s, h)| (s, Some(h)))
        } else {
            solver
                .solve_resistance(&mass, &vector, &mut constraints, joint_rows, &friction)
                .map(|s| (s, None))
        }
        .map(|(s, history)| {
            let header = [s.iterations as f64, s.residual, f64::from(s.converged)];
            let count = output(&header, s.velocity, &constraints);
            history.map_or(count, |h| {
                append_history(Some(h.error), h.violation, h.delta_lambda)
            })
        }),
    };
    match result {
        Ok(count) => Some(count),
        Err(SolveError::SingularConstraint(_)) => Some(-2),
        Err(SolveError::NumericalOverflow) => Some(-3),
        Err(_) => None,
    }
}

fn append_history(error: Option<f64>, violation: Vec<f64>, delta_lambda: Vec<f64>) -> i32 {
    DATA.with_borrow_mut(|out| {
        out.extend(error);
        out.extend(violation);
        out.extend(delta_lambda);
        out.len() as i32
    })
}

fn sweep_output(solution: JacobiSolution, constraints: &[Constraint]) -> i32 {
    let header = [
        solution.iterations as f64,
        solution.max_violation,
        solution.max_delta,
        f64::from(solution.converged),
    ];
    output(&header, solution.velocity, constraints)
}

fn output(header: &[f64], velocity: Vec<f64>, constraints: &[Constraint]) -> i32 {
    DATA.with_borrow_mut(|out| {
        out.clear();
        out.extend_from_slice(header);
        out.extend(velocity);
        out.extend(constraints.iter().map(|row| row.lambda));
        out.len() as i32
    })
}
