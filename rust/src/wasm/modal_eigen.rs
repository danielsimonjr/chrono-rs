//! Modal eigenvalue solvers. DATA input holds the (row, column, value)
//! triplets of M, K, R and Cq, then values that depend on the kind.
//! Kind 0: rigid-body modes. Kind 1: scaled problem, shifted solve and multipliers.
//! Kind 2: undamped modes by Krylov-Schur. Kind 3: damped modes by Krylov-Schur. Kind 4: undamped modes by the Lanczos method.
//! Kind 5: generic problem A x = λ B x with A in the place of K and B in that of M.
use super::any_geometry::output;
use super::geometry::DATA;
use super::WORLD;
use crate::modal_eigen::{
    KrylovSchurSolver, LanczosSolver, ModalAnalysis, ModalError, ModalInput, ModalMatrices,
    ModalProblem, ModeRequest, RigidBodyModes, SparseMatrix, SystemModes, C64,
};

use crate::timer::TimedStep;
use std::cell::RefCell;

const MAX_SIZE: usize = 5000;

type Analysis = TimedStep<(ModalAnalysis, ModalInput), Result<SystemModes, ModalError>>;

thread_local! {
    static PENDING: RefCell<Option<Analysis>> = const { RefCell::new(None) };
}

// The world of a timed analysis goes back to its place.
fn give_back(input: ModalInput) {
    if let ModalInput::System(system) = input {
        WORLD.set(*system);
    }
}

/// Begin the Solve of a ChModalAnalysisUndamped or ChModalAnalysisDamped with the clock of the caller: go on with
/// [modal_analysis_resume] until it returns another value than 0. DATA holds the triplets as [modal_eigen] with `n` rows
/// and `m` constraints, or none with `n` = 0 for the matrices of the world, which no other call may use until the end. Then
/// 0 or 1 each for damped, the scaling of the constraints, the position clipping and the verbose text, the tolerance, the
/// maximum number of iterations and the spans as pairs of mode count and frequency (Hz), in the limits of the kinds 2 and
/// 3 of [modal_eigen]. False, with nothing changed, for invalid input and while an analysis is under way.
#[no_mangle]
pub extern "C" fn modal_analysis_begin(
    n: usize,
    m: usize,
    nm: usize,
    nk: usize,
    nr: usize,
    nc: usize,
) -> bool {
    if PENDING.with_borrow(Option::is_some) {
        return false;
    }
    let step = DATA.with_borrow(|data| {
        let given;
        let (matrices, rest) = if n == 0 {
            ([m, nm, nk, nr, nc] == [0; 5]).then_some((None, &data[..]))?
        } else {
            given = system(data, n, m, [nm, nk, nr, nc])?;
            let matrices = ModalMatrices {
                k: given.stiffness,
                r: given.damping,
                m: given.mass,
                cq: given.jacobian,
            };
            (Some(matrices), given.rest)
        };
        let (head, spans) = rest.split_first_chunk::<6>()?;
        let flag = |v: f64| (v == 0. || v == 1.).then_some(v == 1.);
        let [damped, scale, clip, verbose] = [head[0], head[1], head[2], head[3]].map(flag);
        let (damped, [tolerance, max_iterations]) = (damped?, [head[4], head[5]]);
        let (pairs, []) = spans.as_chunks::<2>() else {
            return None;
        };
        let (n, m) = match &matrices {
            Some(matrices) => (n, matrices.cq.rows()),
            // A body has six coordinates, and the joints are fewer rows than an analysis takes.
            None => (6 * WORLD.with_borrow(|w| w.bodies().len()), 0),
        };
        if !(iterations_ok(max_iterations) && tolerance.is_finite() && tolerance > 0.)
            || if damped { 2 * n + m } else { n + m } > MAX_KRYLOV_SIZE
        {
            return None;
        }
        let spans = pairs
            .iter()
            .map(|&[c, frequency]| {
                Some(ModeRequest {
                    count: flag_count(c)?,
                    frequency,
                })
            })
            .collect::<Option<Vec<_>>>()?;
        let mut analysis = ModalAnalysis::with_spans(spans, scale?)?;
        if analysis.num_requested_modes() > MAX_GENERIC_MODES {
            return None;
        }
        analysis.set_clip_position_coords(clip?);
        analysis.set_verbose(verbose?);
        let solver = KrylovSchurSolver {
            tolerance,
            max_iterations: max_iterations as usize,
        };
        let input = match matrices {
            Some(matrices) => ModalInput::Matrices(matrices),
            None => ModalInput::System(Box::new(WORLD.take())),
        };
        Some(analysis.timed_solve(input, solver, damped))
    });
    let begun = step.is_some();
    PENDING.set(step);
    begun
}

/// Go on with the analysis at `now`, ns: 0 when it reads its clock again, -1 for a failed solve or none begun, else the
/// length of DATA with the number of modes, the length of a vector, GetTimeMatrixAssembly, GetTimeEigenSolver and
/// GetTimeSolutionPostProcessing (s), the length of the verbose text, which is in the text output, the eigenvalues as (re,
/// im), the natural frequencies (Hz) and the vectors as (re, im).
#[no_mangle]
pub extern "C" fn modal_analysis_resume(now: u64) -> i32 {
    let Some(mut step) = PENDING.take() else {
        return -1;
    };
    let Some(((analysis, input), end)) = step.resume(now) else {
        PENDING.set(Some(step));
        return 0;
    };
    give_back(input);
    let Some(Ok(solution)) = end else {
        return -1;
    };
    let modes = &solution.modes;
    let mut out = vec![
        modes.eigenvalues.len() as f64,
        modes.eigenvectors.first().map_or(0, Vec::len) as f64,
        analysis.time_matrix_assembly(),
        analysis.time_eigen_solver(),
        analysis.time_solution_post_processing(),
        output(Some(analysis.report().to_owned())) as f64,
    ];
    out.extend(modes.eigenvalues.iter().flat_map(|z| [z.re, z.im]));
    out.extend(&solution.frequencies);
    out.extend(
        modes
            .eigenvectors
            .iter()
            .flatten()
            .flat_map(|z| [z.re, z.im]),
    );
    DATA.with_borrow_mut(|data| publish(data, out) as i32)
}

/// End an analysis before its end and give the world back. False without one.
#[no_mangle]
pub extern "C" fn modal_analysis_cancel() -> bool {
    let end = PENDING.take().and_then(TimedStep::cancel);
    let cancelled = end.is_some();
    if let Some((_, input)) = end {
        give_back(input);
    }
    cancelled
}

fn triplets(input: &mut &[f64], count: usize, rows: usize, cols: usize) -> Option<SparseMatrix> {
    let part = input.split_off(..count.checked_mul(3)?)?;
    let index = |v: f64, limit: usize| {
        (v >= 0. && v.fract() == 0. && v < limit as f64).then_some(v as usize)
    };
    let mut entries = Vec::with_capacity(count);
    for &[i, j, v] in part.as_chunks::<3>().0 {
        entries.push((index(i, rows)?, index(j, cols)?, v));
    }
    SparseMatrix::from_triplets(rows, cols, entries).ok()
}

struct System<'a> {
    mass: SparseMatrix,
    damping: SparseMatrix,
    stiffness: SparseMatrix,
    jacobian: SparseMatrix,
    rest: &'a [f64],
}

fn system(data: &[f64], n: usize, m: usize, counts: [usize; 4]) -> Option<System<'_>> {
    if n == 0 || n.checked_add(m)? > MAX_SIZE {
        return None;
    }
    let mut input = data;
    let mass = triplets(&mut input, counts[0], n, n)?;
    let stiffness = triplets(&mut input, counts[1], n, n)?;
    let damping = triplets(&mut input, counts[2], n, n)?;
    let jacobian = triplets(&mut input, counts[3], m, n)?;
    Some(System {
        mass,
        damping,
        stiffness,
        jacobian,
        rest: input,
    })
}

fn publish(data: &mut Vec<f64>, out: Vec<f64>) -> usize {
    data.clear();
    data.extend(out);
    data.len()
}

/// Run one modal computation on DATA and replace it by the result. Returns the
/// number of results, or zero for invalid input or a failed computation.
#[no_mangle]
pub extern "C" fn modal_eigen(
    kind: i32,
    n: usize,
    m: usize,
    nm: usize,
    nk: usize,
    nr: usize,
    nc: usize,
) -> usize {
    DATA.with_borrow_mut(|data| {
        let Some(sys) = system(data, n, m, [nm, nk, nr, nc]) else {
            return 0;
        };
        let out = match kind {
            0 => rigid_modes(&sys),
            1 => problem(&sys),
            2 => krylov(&sys, Solver::KrylovSchur),
            3 => krylov(&sys, Solver::Damped),
            4 => krylov(&sys, Solver::Lanczos),
            5 => generic(&sys),
            _ => None,
        };
        out.map_or(0, |out| publish(data, out))
    })
}

fn rigid_modes(sys: &System) -> Option<Vec<f64>> {
    let r = RigidBodyModes::find_system(&sys.mass, &sys.stiffness, &sys.jacobian).ok()?;
    let mut out = vec![
        r.num_modes() as f64,
        r.rounding_error(),
        r.frequencies().len() as f64,
    ];
    out.extend(r.frequencies());
    out.extend(r.scaled_modes().iter().flatten());
    out.extend(r.modes().iter().flatten());
    Some(out)
}

// Input after the matrices: shift w², eigenvalue lambda, force f and shape u of n values each.
fn problem(sys: &System) -> Option<Vec<f64>> {
    let n = sys.mass.rows();
    let (&[shift, lambda], rest) = sys.rest.split_first_chunk::<2>()?;
    if rest.len() != 2 * n {
        return None;
    }
    let mut p = ModalProblem::new(&sys.mass, &sys.stiffness, &sys.jacobian, true).ok()?;
    p.factorize(shift).ok()?;
    let mut out = vec![p.num_masses() as f64, p.mean_stiffness()];
    out.extend(p.coordinate_scales());
    out.extend(p.constraint_scales());
    out.extend(p.solve(&rest[..n]).ok()?);
    out.extend(p.multipliers(lambda, &rest[n..]).ok()?);
    Some(out)
}

// Input after the matrices: scale constraints, positions only, tolerance, maximum iterations (at most
// 10^6), request count and (count, frequency in Hz) pairs, with at most 100 modes in all and an eigenproblem
// size of at most 400. Output: mode count, eigenvalues as (re, im), for a
// damped system the natural frequency, damped frequency and damping ratio of each mode, then each
// eigenvector as (re, im) pairs.
fn krylov(sys: &System, which: Solver) -> Option<Vec<f64>> {
    let damped = which == Solver::Damped;
    let (&[scale, positions, tolerance, max_iterations, count], rest) =
        sys.rest.split_first_chunk::<5>()?;
    let count = flag_count(count)?;
    if rest.len() != 2 * count || !iterations_ok(max_iterations) {
        return None;
    }
    // The size of the eigenproblem: [u; mu] undamped, [u; lambda u; mu] damped.
    let (n, m) = (sys.mass.rows(), sys.jacobian.rows());
    if if damped { 2 * n + m } else { n + m } > MAX_KRYLOV_SIZE {
        return None;
    }
    let requests: Vec<ModeRequest> = rest
        .as_chunks::<2>()
        .0
        .iter()
        .map(|&[c, f]| (flag_count(c), f))
        .map(|(c, f)| {
            c.map(|count| ModeRequest {
                count,
                frequency: f,
            })
        })
        .collect::<Option<_>>()?;
    if requests.iter().any(|r| !r.angular_frequency().is_finite()) {
        return None;
    }
    if requests.iter().map(|r| r.count).sum::<usize>() > MAX_GENERIC_MODES {
        return None;
    }
    let solver = KrylovSchurSolver {
        tolerance,
        max_iterations: max_iterations as usize,
    };
    let solution = if which == Solver::Lanczos {
        LanczosSolver {
            tolerance,
            max_iterations: max_iterations as usize,
        }
        .solve_undamped(
            &sys.mass,
            &sys.stiffness,
            &sys.jacobian,
            &requests,
            scale != 0.,
            positions != 0.,
        )
    } else if damped {
        solver.solve_quadratic(
            &sys.mass,
            &sys.damping,
            &sys.stiffness,
            &sys.jacobian,
            &requests,
            scale != 0.,
            positions != 0.,
        )
    } else {
        solver.solve_undamped(
            &sys.mass,
            &sys.stiffness,
            &sys.jacobian,
            &requests,
            scale != 0.,
            positions != 0.,
        )
    }
    .ok()?;
    let mut out = vec![solution.eigenvalues.len() as f64];
    out.extend(solution.eigenvalues.iter().flat_map(|z| [z.re, z.im]));
    if damped {
        let values = &solution.eigenvalues;
        let natural = KrylovSchurSolver::natural_frequencies(values);
        let damped = KrylovSchurSolver::damped_frequencies(values);
        let ratios = KrylovSchurSolver::damping_ratios(values);
        for i in 0..values.len() {
            out.extend([natural[i], damped[i], ratios[i]]);
        }
    }
    out.extend(
        solution
            .eigenvectors
            .iter()
            .flatten()
            .flat_map(|z| [z.re, z.im]),
    );
    Some(out)
}

// Bounds of the generic problem: the Krylov basis holds up to 2 x 100 vectors of the size, and the
// complex factors of a size of 1000 stay below 64 MiB with any fill-in. Larger problems took
// minutes and hundreds of MiB from inputs of a few thousand triplets. The modes of all requests of
// kinds 2 to 4 together have the same bound.
const MAX_GENERIC_SIZE: usize = 1000;
const MAX_GENERIC_MODES: usize = 100;
// Bound of the eigenproblem size of kinds 2 to 4 (positions and multipliers, and the velocities of a
// damped system). Their shift-invert operator works on the augmented matrix, whose factors fill in:
// an arrow stiffness of size 1000 took 55 s undamped and more than 2 minutes damped, size 400 takes a
// few seconds.
const MAX_KRYLOV_SIZE: usize = 400;

fn iterations_ok(max_iterations: f64) -> bool {
    max_iterations >= 1. && max_iterations.fract() == 0. && max_iterations <= 1e6
}

// Input after the matrices: solver (0 Krylov-Schur, 1 Lanczos), sort flag, number of modes, shift
// (re, im), tolerance and maximum iterations. Output: mode count, eigenvalues as (re, im), then each
// eigenvector as (re, im) pairs.
fn generic(sys: &System) -> Option<Vec<f64>> {
    let &[solver, sort, num_modes, re, im, tolerance, max_iterations] = sys.rest else {
        return None;
    };
    let num_modes = flag_count(num_modes)?;
    if num_modes > MAX_GENERIC_MODES || sys.stiffness.rows() > MAX_GENERIC_SIZE {
        return None;
    }
    if !iterations_ok(max_iterations) {
        return None;
    }
    let max_iterations = max_iterations as usize;
    let (a, b, sort) = (&sys.stiffness, &sys.mass, sort != 0.);
    let solution = match solver {
        0. => KrylovSchurSolver {
            tolerance,
            max_iterations,
        }
        .solve(a, b, num_modes, C64::new(re, im), sort),
        1. if im == 0. => LanczosSolver {
            tolerance,
            max_iterations,
        }
        .solve(a, b, num_modes, re, sort),
        _ => return None,
    }
    .ok()?;
    let mut out = vec![solution.eigenvalues.len() as f64];
    out.extend(solution.eigenvalues.iter().flat_map(|z| [z.re, z.im]));
    out.extend(
        solution
            .eigenvectors
            .iter()
            .flatten()
            .flat_map(|z| [z.re, z.im]),
    );
    Some(out)
}

#[derive(Clone, Copy, PartialEq)]
enum Solver {
    KrylovSchur,
    Damped,
    Lanczos,
}

fn flag_count(v: f64) -> Option<usize> {
    (v >= 0. && v.fract() == 0. && v <= 100_000.).then_some(v as usize)
}

/// `ChModalAnalysis(freq_spans, scaleCq, verbose)` with the `n` spans of DATA as pairs of mode count and base
/// frequency (Hz): write GetNumRequestedModes, the position clipping (1, as the C++ starts) and the spans back, and
/// return `2 + 2 n`; 0 for another count, a count that is not a whole number, no span or more than
/// [crate::modal_eigen::MAX_FREQUENCY_SPANS], or a frequency that is not finite.
#[no_mangle]
pub extern "C" fn modal_analysis_spans(n: usize, scale_cq: bool) -> usize {
    DATA.with_borrow_mut(|data| {
        if n.checked_mul(2) != Some(data.len()) {
            return 0;
        }
        let mut spans = Vec::with_capacity(n);
        for pair in data.as_chunks::<2>().0 {
            if !(pair[0] >= 0. && pair[0].fract() == 0. && pair[0] <= 1e6) {
                return 0;
            }
            spans.push(crate::modal_eigen::ModeRequest {
                count: pair[0] as usize,
                frequency: pair[1],
            });
        }
        let Some(analysis) = crate::modal_eigen::ModalAnalysis::with_spans(spans, scale_cq) else {
            return 0;
        };
        let mut out = vec![
            analysis.num_requested_modes() as f64,
            f64::from(u8::from(analysis.clip_position_coords())),
        ];
        out.extend(
            analysis
                .frequency_spans()
                .iter()
                .flat_map(|s| [s.count as f64, s.frequency]),
        );
        *data = out;
        data.len()
    })
}
