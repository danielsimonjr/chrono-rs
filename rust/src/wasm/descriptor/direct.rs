//! Direct solvers (ChDirectSolverLS) of the stored descriptor, and the debugging checks of ChIterativeSolver. The host reads
//! its clock around each phase of a call.
use super::DESCRIPTOR;
use crate::solver::{
    check_solution, write_matrices, DirectKind, DirectLs, DirectTimer, MatrixSymmetry, SolverType,
};
use crate::sparsity::SparseMatrix;
use crate::wasm::geometry::{index, DATA, INPUT};
use std::cell::RefCell;

struct Slot {
    solver: DirectLs,
    prepared: Option<crate::solver::PreparedSetup>,
}

thread_local! {
    static SOLVERS: RefCell<Vec<Slot>> = const { RefCell::new(vec![]) };
}

const MAX_SOLVERS: usize = 4;

fn with<T>(id: usize, f: impl FnOnce(&mut Slot) -> Option<T>) -> Option<T> {
    SOLVERS.with_borrow_mut(|s| f(s.get_mut(id)?))
}

/// Lend a solver to another export. A set-up in progress is dropped.
pub(in crate::wasm) fn with_direct_solver<T>(
    id: usize,
    f: impl FnOnce(&mut DirectLs) -> T,
) -> Option<T> {
    with(id, |slot| {
        slot.prepared = None;
        Some(f(&mut slot.solver))
    })
}

fn output(values: impl IntoIterator<Item = f64>) -> usize {
    DATA.with_borrow_mut(|data| {
        data.clear();
        data.extend(values);
        data.len()
    })
}

fn text(value: String) -> i32 {
    let Ok(n) = i32::try_from(value.len()) else {
        return -1;
    };
    INPUT.set(value.into_bytes());
    n
}

/// A solver of kind 0 (sparse LU) or 1 (sparse QR). Returns its index, or -1 for another kind or a fifth solver.
#[no_mangle]
pub extern "C" fn direct_ls_new(kind: u32) -> i32 {
    let kind = match kind {
        0 => DirectKind::SparseLu,
        1 => DirectKind::SparseQr,
        _ => return -1,
    };
    SOLVERS.with_borrow_mut(|s| {
        if s.len() >= MAX_SOLVERS {
            return -1;
        }
        // Bound the factors below the memory of one call.
        let mut solver = DirectLs::new(kind);
        if solver.set_max_entries(1_000_000).is_err() {
            return -1;
        }
        s.push(Slot {
            solver,
            prepared: None,
        });
        s.len() as i32 - 1
    })
}

/// Settings: 0 pattern lock, 1 pattern learner, 2 force a pattern update, 3 sparsity estimate, 4 symmetry type, 5 permutation
/// vector, 6 right-hand side sparsity, 7 null pivot detection with the threshold `b`, 8 conditioning factor, 9 verbose,
/// 10 compiled quirks, 11 reset the timers, 12 the matrix of `a` rows from the triplets of the input, 13 the right-hand side.
#[no_mangle]
pub extern "C" fn direct_ls_set(id: usize, field: u32, a: f64, b: f64) -> bool {
    with(id, |slot| {
        let s = &mut slot.solver;
        let flag = a != 0.;
        match field {
            0 => s.lock_sparsity_pattern(flag),
            1 => s.use_sparsity_pattern_learner(flag),
            2 => s.force_sparsity_pattern_update(),
            3 => s.set_sparsity_estimate(a).ok()?,
            4 => s.set_matrix_symmetry_type(match index(a)? {
                0 => MatrixSymmetry::General,
                1 => MatrixSymmetry::SymmetricPosDef,
                2 => MatrixSymmetry::SymmetricIndef,
                3 => MatrixSymmetry::StructuralSymmetric,
                _ => return None,
            }),
            5 => s.use_permutation_vector(flag),
            6 => s.leverage_rhs_sparsity(flag),
            7 => s.enable_null_pivot_detection(flag, b).ok()?,
            8 => s.set_conditioning_factor(a).ok()?,
            9 => s.set_verbose(flag),
            10 => s.compiled_quirks = flag,
            11 => s.reset_timers(),
            12 => {
                let n = index(a)?;
                let mut matrix = if n == 0 {
                    SparseMatrix::default()
                } else {
                    SparseMatrix::new(n, n, false).ok()?
                };
                DATA.with_borrow(|data| {
                    if data.len() % 3 != 0 {
                        return None;
                    }
                    for e in data.as_chunks::<3>().0 {
                        matrix
                            .set_element(index(e[0])?, index(e[1])?, e[2], 0., false)
                            .ok()?;
                    }
                    Some(())
                })?;
                s.set_matrix(matrix).ok()?;
                slot.prepared = None;
            }
            13 => DATA.with_borrow(|data| s.set_rhs(data)).ok()?,
            _ => return None,
        }
        Some(())
    })
    .is_some()
}

/// EnableWrite with the input `frame\0directory`.
#[no_mangle]
pub extern "C" fn direct_ls_enable_write(id: usize, enable: bool) -> bool {
    INPUT
        .with_borrow(|bytes| {
            let (frame, directory) = std::str::from_utf8(bytes).ok()?.split_once('\0')?;
            with(id, |slot| {
                slot.solver.enable_write(enable, frame, directory);
                Some(())
            })
        })
        .is_some()
}

/// Start or stop timer 0 to 3 (set-up assembly, set-up solver call, solve assembly, solve solver call) at a clock reading.
#[no_mangle]
pub extern "C" fn direct_ls_time(id: usize, timer: u32, ns: u64, start: bool) -> bool {
    let timer = match timer {
        0 => DirectTimer::SetupAssembly,
        1 => DirectTimer::SetupSolverCall,
        2 => DirectTimer::SolveAssembly,
        3 => DirectTimer::SolveSolverCall,
        _ => return false,
    };
    with(id, |slot| {
        let t = slot.solver.timer_mut(timer);
        if start {
            t.start_at(ns, false);
            Some(())
        } else {
            t.stop_at(ns)
        }
    })
    .is_some()
}

/// First phase of a set-up: assemble the descriptor, or take the matrix of the solver with `current`. False when refused.
#[no_mangle]
pub extern "C" fn direct_ls_prepare(id: usize, analyze: bool, current: bool) -> bool {
    with(id, |slot| {
        slot.prepared = None;
        slot.prepared = Some(if current {
            slot.solver.prepare_current(analyze).ok()?
        } else {
            DESCRIPTOR.with_borrow(|d| slot.solver.assemble(d.as_ref()?, analyze).ok())?
        });
        Some(())
    })
    .is_some()
}

/// Second phase of a set-up: factor. Returns 1, or 2 when the factorization failed; 0 without a first phase.
#[no_mangle]
pub extern "C" fn direct_ls_factorize(id: usize) -> u32 {
    with(id, |slot| {
        let prepared = slot.prepared?;
        Some(1 + u32::from(slot.solver.factorize(prepared).is_err()))
    })
    .unwrap_or(0)
}

/// Last phase of a set-up: count and describe the call. `failed` is the result of the second phase. Writes the size, the stored
/// entries, whether the pattern was analyzed and learned, and the reserved entries per row or -1.
#[no_mangle]
pub extern "C" fn direct_ls_report(id: usize, failed: bool) -> usize {
    with(id, |slot| {
        let prepared = slot.prepared.take()?;
        let result = if failed {
            Err(crate::linear::LinearError::RankDeficient)
        } else {
            Ok(())
        };
        let r = prepared.report();
        let _ = slot.solver.report_setup(prepared, result);
        Some(output([
            r.size as f64,
            r.nonzeros as f64,
            f64::from(r.analyzed),
            f64::from(r.learned),
            r.reserved.map_or(-1., |n| n as f64),
        ]))
    })
    .unwrap_or(0)
}

/// Phases of a solve: 0 assemble the right-hand side of the descriptor, 1 substitute, 2 write the unknowns into the
/// descriptor and describe the call, 3 describe a solve of the current matrix.
#[no_mangle]
pub extern "C" fn direct_ls_solve(id: usize, phase: u32) -> bool {
    with(id, |slot| {
        let s = &mut slot.solver;
        DESCRIPTOR.with_borrow_mut(|d| match phase {
            0 => s.load_rhs(d.as_ref()?).ok(),
            1 => s.substitute().ok(),
            2 => s.scatter(d.as_mut()?).ok(),
            3 => {
                s.report_solve(true);
                Some(())
            }
            _ => None,
        })
    })
    .is_some()
}

/// State: 0 [set-up calls, solve calls, four times in seconds, rank deficient, status, residual norm or NaN], 1 x, 2 b, 3 the
/// matrix as its size and triplets, 4 null pivots, 5 the settings in the order of [direct_ls_set]. The first value is the count.
#[no_mangle]
pub extern "C" fn direct_ls_get(id: usize, field: u32) -> usize {
    let values = with(id, |slot| {
        let s = &slot.solver;
        Some(match field {
            0 => {
                let mut v = vec![s.setup_calls().into(), s.solve_calls().into()];
                v.extend(
                    [
                        DirectTimer::SetupAssembly,
                        DirectTimer::SetupSolverCall,
                        DirectTimer::SolveAssembly,
                        DirectTimer::SolveSolverCall,
                    ]
                    .map(|t| s.time(t)),
                );
                v.extend([
                    f64::from(s.is_rank_deficient()),
                    f64::from(s.computation_info() as u8),
                    s.residual_norm().unwrap_or(f64::NAN),
                ]);
                v
            }
            1 => s.solution().to_vec(),
            2 => s.rhs().to_vec(),
            3 => {
                let m = s.matrix()?;
                let mut v = vec![m.rows() as f64];
                v.extend(m.entries().flat_map(|(i, j, x, _)| [i as f64, j as f64, x]));
                v
            }
            4 => s.null_pivots().iter().map(|&i| i as f64).collect(),
            5 => vec![
                f64::from(s.is_sparsity_pattern_locked()),
                f64::from(s.uses_sparsity_pattern_learner()),
                s.sparsity_estimate(),
                f64::from(s.matrix_symmetry_type() as u8),
                f64::from(s.uses_permutation_vector()),
                f64::from(s.leverages_rhs_sparsity()),
                s.null_pivot_detection().unwrap_or(-1.),
                s.conditioning_factor(),
                f64::from(s.is_verbose()),
            ],
            _ => return None,
        })
    });
    let Some(v) = values else { return 0 };
    output(std::iter::once(v.len() as f64).chain(v))
}

/// Text: 0 the log of the last call, 1 the error message, 2 the archive, 3 + 2k and 4 + 2k the path and the contents of file k.
/// Returns its length, or -1.
#[no_mangle]
pub extern "C" fn direct_ls_text(id: usize, field: usize) -> i32 {
    let value = with(id, |slot| {
        let s = &slot.solver;
        Some(match field {
            0 => s.log().to_owned(),
            1 => s.error_message().to_owned(),
            2 => s.archive_json()?,
            _ => {
                let (path, contents) = s.files().iter().nth((field - 3) / 2)?;
                if field % 2 == 1 { path } else { contents }.clone()
            }
        })
    });
    value.map_or(-1, text)
}

/// ArchiveIn from the text input.
#[no_mangle]
pub extern "C" fn direct_ls_read(id: usize) -> bool {
    INPUT
        .with_borrow(|bytes| {
            let json = std::str::from_utf8(bytes).ok()?;
            with(id, |slot| slot.solver.read_archive(json))
        })
        .is_some()
}

/// ChIterativeSolver::CheckSolution of the descriptor for the unknowns in the input: the two residual norms.
#[no_mangle]
pub extern "C" fn descriptor_check_solution() -> usize {
    let norms =
        DESCRIPTOR.with_borrow(|d| DATA.with_borrow(|x| check_solution(d.as_ref()?, x).ok()));
    norms.map_or(0, output)
}

/// ChIterativeSolver::WriteMatrices of the descriptor: file 0 to 3 is Z1, Z2, rhs1 or rhs2. Returns the length, or -1.
#[no_mangle]
pub extern "C" fn descriptor_write_matrices(file: u32, one_indexed: bool) -> i32 {
    DESCRIPTOR
        .with_borrow(|d| {
            let dump = write_matrices(d.as_ref()?, one_indexed).ok()?;
            Some(match file {
                0 => dump.z1,
                1 => dump.z2,
                2 => dump.rhs1,
                3 => dump.rhs2,
                _ => return None,
            })
        })
        .map_or(-1, text)
}

/// The queries of ChSolver::Type `kind`: bit 0 iterative, bit 1 direct, bit 2 the solve needs the matrix. The name is the text
/// output. Returns the bits times 256 plus the length of the name, or -1.
#[no_mangle]
pub extern "C" fn solver_type_info(kind: usize) -> i32 {
    let Some(&t) = SolverType::ALL.get(kind) else {
        return -1;
    };
    let bits = i32::from(t.is_iterative())
        + 2 * i32::from(t.is_direct())
        + 4 * i32::from(t.solve_requires_matrix());
    256 * bits + text(t.as_str().to_owned())
}
