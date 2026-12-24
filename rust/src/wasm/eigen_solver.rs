//! ChGeneralizedEigenSolverBase, the operators of ChKrylovSchurEig, ChModalProblem and ChRigidBodyModes: one of each per
//! Wasm instance. The input holds the (row, column, value) triplets of M, K, R and Cq, as in modal_eigen.rs, then the values
//! named by each export. Complex values are (real, imaginary) pairs.
use super::geometry::{index, DATA, INPUT};
use crate::modal_eigen::{
    ConstrainedShiftInvertOperator, ConstrainedSystem, KrylovSchur, ModalProblem, ModalSolution,
    ModeRequest, Operator, QuadraticShiftInvertOperator, RigidBodyModes, SparseMatrix, C64,
};
use crate::solver::{
    max_residual_damped, max_residual_undamped, EigenMethod, EigenPencil, EigenSearch, EigenSolver,
    EigenTask, EigenTimer, ShiftInvertOperator,
};
use std::cell::RefCell;

// The bounds of modal_eigen.rs: the factors of a full matrix of this size and the Krylov bases stay small.
const MAX_SIZE: usize = 400;
const MAX_ASSEMBLY: usize = 5000;
const MAX_MODES: usize = 100;
const MAX_ITERATIONS: usize = 1_000_000;

struct Input<'a>(&'a [f64]);

impl<'a> Input<'a> {
    fn take(&mut self, n: usize) -> Option<&'a [f64]> {
        let (head, tail) = self.0.split_at_checked(n)?;
        self.0 = tail;
        Some(head)
    }
    fn next(&mut self) -> Option<f64> {
        Some(self.take(1)?[0])
    }
    fn index(&mut self) -> Option<usize> {
        index(self.next()?)
    }
    fn flag(&mut self) -> Option<bool> {
        match self.next()? {
            0. => Some(false),
            1. => Some(true),
            _ => None,
        }
    }
    fn complex(&mut self) -> Option<C64> {
        let z = self.take(2)?;
        Some(C64::new(z[0], z[1]))
    }
    fn vector(&mut self, n: usize) -> Option<Vec<C64>> {
        let values = self.take(n.checked_mul(2)?)?;
        Some(
            values
                .as_chunks::<2>()
                .0
                .iter()
                .map(|z| C64::new(z[0], z[1]))
                .collect(),
        )
    }
    fn matrix(&mut self, count: usize, rows: usize, cols: usize) -> Option<SparseMatrix> {
        let entries = self.take(count.checked_mul(3)?)?.as_chunks::<3>().0;
        let entries: Option<Vec<_>> = entries
            .iter()
            .map(|e| Some((index(e[0])?, index(e[1])?, e[2])))
            .collect();
        SparseMatrix::from_triplets(rows, cols, entries?).ok()
    }
    fn end(&self) -> Option<()> {
        self.0.is_empty().then_some(())
    }
}

/// M, K, R and Cq of `n` coordinates and `m` constraints.
struct Matrices {
    m: SparseMatrix,
    k: SparseMatrix,
    r: SparseMatrix,
    cq: SparseMatrix,
}

fn read<'a>(data: &'a [f64], sizes: [usize; 6], limit: usize) -> Option<(Matrices, Input<'a>)> {
    let [n, m, counts @ ..] = sizes;
    if n == 0 || n.checked_add(m)? > limit {
        return None;
    }
    let mut input = Input(data);
    let matrices = Matrices {
        m: input.matrix(counts[0], n, n)?,
        k: input.matrix(counts[1], n, n)?,
        r: input.matrix(counts[2], n, n)?,
        cq: input.matrix(counts[3], m, n)?,
    };
    Some((matrices, input))
}

fn output(values: Option<Vec<f64>>) -> usize {
    values.map_or(0, |v| {
        let n = v.len();
        DATA.set(v);
        n
    })
}

fn flat(x: &[C64]) -> impl Iterator<Item = f64> + '_ {
    x.iter().flat_map(|z| [z.re, z.im])
}

#[derive(Default)]
struct Solver {
    solver: Option<EigenSolver>,
    task: Option<EigenTask>,
    found: Option<EigenSearch>,
    modes: Option<ModalSolution>,
}

thread_local! {
    static SOLVER: RefCell<Solver> = RefCell::default();
    static OPERATOR: RefCell<Option<Linear>> = const { RefCell::new(None) };
    static PROBLEM: RefCell<Option<(ModalProblem, SparseMatrix, Option<RigidBodyModes>)>> = const { RefCell::new(None) };
}

/// Method 0 is Krylov-Schur, 1 Lanczos.
#[no_mangle]
pub extern "C" fn eigen_new(method: u32) -> bool {
    let method = match method {
        0 => EigenMethod::KrylovSchur,
        1 => EigenMethod::Lanczos,
        _ => return false,
    };
    SOLVER.set(Solver {
        solver: Some(EigenSolver::new(method)),
        ..Default::default()
    });
    true
}

/// Settings: 0 tolerance, 1 maximum iterations (at most 10^6), 2 sorted modes, 3 verbose.
#[no_mangle]
pub extern "C" fn eigen_set(field: u32, value: f64) -> bool {
    SOLVER
        .with_borrow_mut(|s| {
            let s = s.solver.as_mut()?;
            match field {
                0 => s.set_tolerance(value).ok()?,
                1 => s
                    .set_max_iterations(index(value).filter(|&n| n <= MAX_ITERATIONS)?)
                    .ok()?,
                2 => s.set_sort_ritz_pairs(value != 0.),
                3 => s.set_verbose(value != 0.),
                _ => return None,
            }
            Some(())
        })
        .is_some()
}

const TIMERS: [EigenTimer; 4] = [
    EigenTimer::MatrixAssembly,
    EigenTimer::Setup,
    EigenTimer::Solver,
    EigenTimer::PostProcessing,
];

/// Start or stop a timer (assembly, set-up, solver, post-processing) at a clock reading of the host.
#[no_mangle]
pub extern "C" fn eigen_time(timer: usize, ns: u64, start: bool) -> bool {
    SOLVER
        .with_borrow_mut(|s| {
            let t = s.solver.as_mut()?.timer_mut(*TIMERS.get(timer)?);
            if start {
                t.start_at(ns, false);
                Some(())
            } else {
                t.stop_at(ns)
            }
        })
        .is_some()
}

/// Writes the tolerance, the maximum iterations, the verbose flag, the four times in seconds, and the count of rigid-body modes
/// and the first elastic frequency (rad/s) of the last system, or -1 twice.
#[no_mangle]
pub extern "C" fn eigen_get() -> usize {
    output(SOLVER.with_borrow(|s| {
        let s = s.solver.as_ref()?;
        let mut v = vec![
            s.tolerance(),
            s.max_iterations() as f64,
            f64::from(s.is_verbose()),
        ];
        v.extend(TIMERS.map(|t| s.time(t)));
        let rigid = s.rigid_body_modes();
        v.push(rigid.map_or(-1., |r| r.modes.len() as f64));
        v.push(rigid.map_or(-1., |r| r.first_elastic_frequency));
        Some(v)
    }))
}

/// Load a problem of at most 400 unknowns and 100 modes. Kinds 0 (undamped), 1 (damped) and 2 (undamped pencil) read: scale
/// constraints, positions only, count of requests, then (count, frequency in Hz). Kind 3 is `K x = λ M x` and reads: uniquify,
/// rows of the vectors to keep or 0, count of requests, then (count, shift).
#[no_mangle]
pub extern "C" fn eigen_task(
    kind: u32,
    n: usize,
    m: usize,
    nm: usize,
    nk: usize,
    nr: usize,
    nc: usize,
) -> bool {
    let task = DATA.with_borrow(|data| {
        let (Matrices { m, k, r, cq }, mut input) = read(data, [n, m, nm, nk, nr, nc], MAX_SIZE)?;
        if kind == 1 && 2 * n + cq.rows() > MAX_SIZE {
            return None;
        }
        let first = input.flag()?;
        let second = input.index()?;
        let count = input.index()?;
        let width = if kind == 3 { 3 } else { 2 };
        if input.0.len() != count.checked_mul(width)? {
            return None;
        }
        let mut modes = 0usize;
        let mut request = |input: &mut Input| {
            let count = input.index()?;
            modes = modes.checked_add(count).filter(|&n| n <= MAX_MODES)?;
            Some(count)
        };
        if kind == 3 {
            let requests: Option<Vec<_>> = (0..count)
                .map(|_| Some((request(&mut input)?, input.complex()?)))
                .collect();
            return Some(EigenTask::Pencil {
                a: k,
                b: m,
                requests: requests?,
                uniquify: first,
                clip: (second > 0).then_some(second),
                multipliers: None,
            });
        }
        let requests: Option<Vec<ModeRequest>> = (0..count)
            .map(|_| {
                let r = ModeRequest {
                    count: request(&mut input)?,
                    frequency: input.next()?,
                };
                r.angular_frequency().is_finite().then_some(r)
            })
            .collect();
        let requests = requests?;
        let positions_only = second != 0;
        match kind {
            0 | 1 => Some(EigenTask::System {
                system: [m, k, cq],
                damping: (kind == 1).then_some(r),
                requests,
                scale_constraints: first,
                positions_only,
            }),
            2 => EigenTask::undamped_pencil(&m, &k, &cq, &requests, first, positions_only).ok(),
            _ => None,
        }
    });
    SOLVER.with_borrow_mut(|s| {
        s.found = None;
        s.modes = None;
        s.task = task;
        s.task.is_some() && s.solver.is_some()
    })
}

/// Run phase 0 (set-up), 1 (iterations) or 2 (merge and sort) of the loaded problem. False when refused or not converged.
#[no_mangle]
pub extern "C" fn eigen_phase(phase: u32) -> bool {
    SOLVER
        .with_borrow_mut(|s| {
            let solver = s.solver.as_mut()?;
            let task = s.task.as_ref()?;
            match phase {
                0 => solver.begin(task).ok()?,
                1 => s.found = Some(solver.search(task).ok()?),
                2 => s.modes = Some(solver.conclude(task, s.found.take()?).ok()?),
                _ => return None,
            }
            Some(())
        })
        .is_some()
}

fn write_modes(modes: &ModalSolution) -> Vec<f64> {
    let mut v = vec![
        modes.eigenvalues.len() as f64,
        modes.eigenvectors.first().map_or(0, Vec::len) as f64,
    ];
    v.extend(flat(&modes.eigenvalues));
    modes.eigenvectors.iter().for_each(|x| v.extend(flat(x)));
    v
}

/// The modes of the last solve: count, size of the vectors, eigenvalues, vectors.
#[no_mangle]
pub extern "C" fn eigen_modes() -> usize {
    output(SOLVER.with_borrow(|s| s.modes.as_ref().map(write_modes)))
}

/// GetNaturalFrequencies in Hz of the eigenvalues in the input.
#[no_mangle]
pub extern "C" fn eigen_frequencies() -> usize {
    output(SOLVER.with_borrow(|s| {
        let s = s.solver.as_ref()?;
        let values = DATA.with_borrow(|data| Input(data).vector(data.len() / 2))?;
        Some(s.natural_frequencies(&values))
    }))
}

/// The text of the last solve. Returns its length, or -1.
#[no_mangle]
pub extern "C" fn eigen_log() -> i32 {
    SOLVER.with_borrow(|s| {
        let Some(s) = &s.solver else { return -1 };
        INPUT.set(s.log().as_bytes().to_vec());
        i32::try_from(s.log().len()).unwrap_or(-1)
    })
}

/// Kinds 0 and 1: the undamped and the damped pencil, reading the scale flag and writing the scaling, then A and B as counted
/// triplets. Kinds 2 to 4: the largest residual of modes of the pencil `K x = λ M x`, of the undamped and of the damped system,
/// reading the count, the size of the vectors, the eigenvalues and the vectors.
#[no_mangle]
pub extern "C" fn eigen_compute(
    kind: u32,
    n: usize,
    m: usize,
    nm: usize,
    nk: usize,
    nr: usize,
    nc: usize,
) -> usize {
    output(DATA.with_borrow(|data| {
        let (Matrices { m, k, r, cq }, mut input) =
            read(data, [n, m, nm, nk, nr, nc], MAX_ASSEMBLY)?;
        if kind < 2 {
            let scale = input.flag()?;
            input.end()?;
            let pencil = if kind == 0 {
                EigenPencil::undamped(&m, &k, &cq, scale)
            } else {
                EigenPencil::damped(&m, &r, &k, &cq, scale)
            }
            .ok()?;
            let mut v = vec![pencil.scaling];
            for matrix in [&pencil.a, &pencil.b] {
                v.push(matrix.entries().count() as f64);
                v.extend(
                    matrix
                        .entries()
                        .flat_map(|(i, j, x)| [i as f64, j as f64, x]),
                );
            }
            return Some(v);
        }
        let (count, size) = (input.index()?, input.index()?);
        if input.0.len() != count.checked_mul(size.checked_add(1)?)?.checked_mul(2)? {
            return None;
        }
        let modes = ModalSolution {
            eigenvalues: input.vector(count)?,
            eigenvectors: (0..count)
                .map(|_| input.vector(size))
                .collect::<Option<_>>()?,
        };
        let residual = match kind {
            2 => EigenPencil {
                a: k,
                b: m,
                scaling: 1.,
            }
            .max_residual(&modes),
            3 => max_residual_undamped(&m, &k, &cq, &modes),
            4 => max_residual_damped(&m, &r, &k, &cq, &modes),
            _ => return None,
        };
        Some(vec![residual.ok()?])
    }))
}

fn sparse(input: &mut Input) -> Option<SparseMatrix> {
    let (rows, cols, count) = (input.index()?, input.index()?, input.index()?);
    if rows > MAX_ASSEMBLY || cols > MAX_ASSEMBLY {
        return None;
    }
    input.matrix(count, rows, cols)
}

/// The static helpers of ChGeneralizedEigenSolverBase. A matrix is its row count, column count, entry count and triplets.
/// Kind 0 (CountNonZerosForEachRow) and 1 (CountNonZerosForEachRowTransposed) read a matrix, the offset and the counts, and
/// write the counts. Kind 2 (PlaceMatrix) reads the target, the block, the row and column of its corner and the scale, and
/// writes the entry count and triplets of the result. Kind 3 (GetPermutationMatrix) reads keys and writes the indices that sort
/// them in increasing order.
#[no_mangle]
pub extern "C" fn eigen_assembly(kind: u32) -> usize {
    output(DATA.with_borrow(|data| {
        let mut input = Input(data);
        match kind {
            0 | 1 => {
                let q = sparse(&mut input)?;
                let offset = input.index()?;
                let mut counts: Vec<usize> =
                    input.0.iter().map(|&c| index(c)).collect::<Option<_>>()?;
                if kind == 0 {
                    crate::solver::count_nonzeros_per_row(&q, &mut counts, offset).ok()?;
                } else {
                    crate::solver::count_nonzeros_per_row_transposed(&q, &mut counts, offset)
                        .ok()?;
                }
                Some(counts.into_iter().map(|c| c as f64).collect())
            }
            2 => {
                let mut target = sparse(&mut input)?;
                let h = sparse(&mut input)?;
                let (row, col, scale) = (input.index()?, input.index()?, input.next()?);
                input.end()?;
                crate::solver::place_matrix(&mut target, &h, row, col, scale).ok()?;
                let mut v = vec![target.entries().count() as f64];
                v.extend(
                    target
                        .entries()
                        .flat_map(|(i, j, x)| [i as f64, j as f64, x]),
                );
                Some(v)
            }
            3 => {
                let keys = input.0;
                let order = crate::solver::permutation_order(keys.len(), |a, b| keys[a] < keys[b]);
                Some(order.into_iter().map(|k| k as f64).collect())
            }
            _ => None,
        }
    }))
}

enum Linear {
    ShiftInvert(ShiftInvertOperator, usize),
    Constrained(ConstrainedShiftInvertOperator, usize),
    Quadratic(QuadraticShiftInvertOperator, usize),
    System(ConstrainedSystem, usize),
}

/// Factor an operator of at most 400 unknowns. Kind 0: ShiftInvertOperator of `K x = λ M x`, reading the shift; 1:
/// ConstrainedShiftInvertOperator, reading the shift; 2: QuadraticShiftInvertOperator, reading the shift and the scale g; 3:
/// ConstrainedSystem, reading the complex factors of M, R and K.
#[no_mangle]
pub extern "C" fn eigen_operator(
    kind: u32,
    n: usize,
    m: usize,
    nm: usize,
    nk: usize,
    nr: usize,
    nc: usize,
) -> bool {
    let operator = DATA.with_borrow(|data| {
        let (Matrices { m, k, r, cq }, mut input) = read(data, [n, m, nm, nk, nr, nc], MAX_SIZE)?;
        let sigma = input.complex()?;
        let operator = match kind {
            0 => Linear::ShiftInvert(ShiftInvertOperator::new(&k, &m, sigma).ok()?, n),
            1 => Linear::Constrained(
                ConstrainedShiftInvertOperator::new(&m, &k, &cq, sigma).ok()?,
                n,
            ),
            2 => {
                let g = input.next().filter(|&g| g > 0. && g.is_finite())?;
                if 2 * n + cq.rows() > MAX_SIZE {
                    return None;
                }
                Linear::Quadratic(
                    QuadraticShiftInvertOperator::new(&m, &r, &k, &cq, sigma, g).ok()?,
                    n,
                )
            }
            3 => {
                let terms = [(sigma, &m), (input.complex()?, &r), (input.complex()?, &k)];
                Linear::System(ConstrainedSystem::new(&terms, &cq).ok()?, n)
            }
            _ => return None,
        };
        input.end()?;
        Some(operator)
    });
    OPERATOR.set(operator);
    OPERATOR.with_borrow(Option::is_some)
}

impl Linear {
    fn size(&self) -> usize {
        match self {
            Self::Quadratic(_, n) => 2 * n,
            Self::ShiftInvert(_, n) | Self::Constrained(_, n) | Self::System(_, n) => *n,
        }
    }
    fn operator(&mut self) -> Option<&mut dyn Operator> {
        match self {
            Self::ShiftInvert(op, _) => Some(op),
            Self::Constrained(op, _) => Some(op),
            Self::Quadratic(op, _) => Some(op),
            Self::System(..) => None,
        }
    }
}

/// The product with the vector of the input. A ConstrainedSystem writes the positions, then the multipliers.
#[no_mangle]
pub extern "C" fn eigen_apply() -> usize {
    output(OPERATOR.with_borrow_mut(|o| {
        let o = o.as_mut()?;
        let x = DATA.with_borrow(|data| {
            let mut input = Input(data);
            let x = input.vector(o.size())?;
            input.end().map(|()| x)
        })?;
        let y = if let Linear::System(system, _) = o {
            let y = system.solve(&x).ok()?;
            [system.positions(&y), system.multipliers(&y)].concat()
        } else {
            o.operator()?.apply(&x).ok()?
        };
        Some(flat(&y).collect())
    }))
}

/// GetMultipliers of operator 1 or 2 for the eigenvalue and the positions of the input. Writes their count first.
#[no_mangle]
pub extern "C" fn eigen_multipliers() -> usize {
    output(OPERATOR.with_borrow(|o| {
        DATA.with_borrow(|data| {
            let mut input = Input(data);
            let lambda = input.complex()?;
            let mut u = |n: &usize| {
                let u = input.vector(*n)?;
                input.end().map(|()| u)
            };
            let mu = match o.as_ref()? {
                Linear::Constrained(op, n) => op.multipliers(lambda, &u(n)?),
                Linear::Quadratic(op, n) => op.multipliers(lambda, &u(n)?),
                _ => return None,
            }
            .ok()?;
            Some(std::iter::once(mu.len() as f64).chain(flat(&mu)).collect())
        })
    }))
}

/// ChKrylovSchurEig::Solve on the operator, reading the start vector and orthonormal vectors to leave out. Writes converged,
/// iterations, missed eigenvalues, the magnitude above which all were found (-1 without an iteration), then the modes as
/// [eigen_modes].
#[no_mangle]
pub extern "C" fn eigen_krylov(
    count: usize,
    subspace: usize,
    max_iterations: usize,
    tolerance: f64,
) -> usize {
    if !(1..=MAX_MODES).contains(&count)
        || !(1..=MAX_ITERATIONS).contains(&max_iterations)
        || !tolerance.is_finite()
        || tolerance <= 0.
    {
        return 0;
    }
    output(OPERATOR.with_borrow_mut(|o| {
        let o = o.as_mut()?;
        let size = o.size();
        let mut vectors = DATA.with_borrow(|data| {
            let mut input = Input(data);
            if data.len() % (2 * size) != 0 || data.len() / (2 * size) > MAX_MODES + 1 {
                return None;
            }
            (0..data.len() / (2 * size))
                .map(|_| input.vector(size))
                .collect::<Option<Vec<_>>>()
        })?;
        if vectors.is_empty() {
            return None;
        }
        let start = vectors.remove(0);
        let mut eig = KrylovSchur::default();
        eig.max_iterations = max_iterations;
        eig.tolerance = tolerance;
        eig.invariant_subspace = vectors;
        let found = eig.solve(o.operator()?, &start, count, subspace).ok()?;
        let complete = eig.complete_magnitude();
        let mut v = vec![
            f64::from(found.converged),
            eig.num_iterations() as f64,
            eig.num_missed() as f64,
            if complete.is_finite() { complete } else { -1. },
        ];
        v.extend(write_modes(&ModalSolution {
            eigenvalues: found.eigenvalues,
            eigenvectors: found.eigenvectors,
        }));
        Some(v)
    }))
}

/// ChModalProblem of at most 400 unknowns.
#[no_mangle]
pub extern "C" fn modal_problem_new(
    scale: bool,
    n: usize,
    m: usize,
    nm: usize,
    nk: usize,
    nr: usize,
    nc: usize,
) -> bool {
    PROBLEM.set(DATA.with_borrow(|data| {
        let (Matrices { m, k, r, cq }, input) = read(data, [n, m, nm, nk, nr, nc], MAX_SIZE)?;
        input.end()?;
        Some((ModalProblem::new(&m, &k, &cq, scale).ok()?, r, None))
    }));
    PROBLEM.with_borrow(Option::is_some)
}

/// Actions: 0 Factorize(value), 1 ClearFactorization, 2 ChRigidBodyModes::Find.
#[no_mangle]
pub extern "C" fn modal_problem_run(action: u32, value: f64) -> bool {
    PROBLEM
        .with_borrow_mut(|p| {
            let (p, _, rigid) = p.as_mut()?;
            match action {
                0 if value.is_finite() => p.factorize(value).ok()?,
                1 => p.clear_factorization(),
                2 => *rigid = Some(RigidBodyModes::find(p).ok()?),
                _ => return None,
            }
            Some(())
        })
        .is_some()
}

/// Queries: 0 [coordinates, constraints, masses, frequency limit, shift, IsFactorized(value)], 1 to 4 the scaled M, K, Cq and R as
/// their count and triplets; after ChRigidBodyModes::Find, 5 [modes, first elastic frequency, rounding error,
/// GetShiftDistance(value), GetShift(value)].
#[no_mangle]
pub extern "C" fn modal_problem_get(field: u32, value: f64) -> usize {
    output(PROBLEM.with_borrow(|p| {
        let (p, damping, rigid) = p.as_ref()?;
        let triplets = |m: &SparseMatrix| {
            let mut v = vec![m.entries().count() as f64];
            v.extend(m.entries().flat_map(|(i, j, x)| [i as f64, j as f64, x]));
            v
        };
        Some(match field {
            0 => vec![
                p.num_coordinates() as f64,
                p.num_constraints() as f64,
                p.num_masses() as f64,
                p.frequency_limit(),
                p.shift(),
                f64::from(p.is_factorized(value)),
            ],
            1 => triplets(p.mass()),
            2 => triplets(p.stiffness()),
            3 => triplets(p.jacobian()),
            4 => triplets(&p.scale(damping)),
            5 => {
                let r = rigid.as_ref()?;
                vec![
                    r.num_modes() as f64,
                    r.first_elastic_frequency(),
                    r.rounding_error(),
                    r.shift_distance(value),
                    r.shift(value),
                ]
            }
            _ => return None,
        })
    }))
}
