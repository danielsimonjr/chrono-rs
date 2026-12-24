//! Stateful bindings for a pool of solver blocks and the ChConstraint rows over them
//! (ChConstraintNgeneric, the two- and three-block classes, the tuple pairs and the
//! contact and rolling rows). Inputs arrive in DATA (numbers) or INPUT (text);
//! results leave in DATA or INPUT.
use super::geometry::{DATA, INPUT};
use crate::{
    descriptor::ConstraintMode,
    solver::{project_rows, ConstraintClass, ConstraintRow},
    sparsity::SparseMatrix,
    variables::Variables,
};
use std::cell::RefCell;

/// Most blocks in the pool.
const MAX_BLOCKS: usize = 256;
/// Most mass entries over the pool (dense blocks store the matrix and its inverse).
const MAX_MASS_ENTRIES: usize = 1 << 21;
/// Most rows.
const MAX_ROWS: usize = 4096;
/// Most Jacobian entries over the rows (each also has an `Eq` copy).
const MAX_JACOBIAN_ENTRIES: usize = 1 << 20;
/// Largest sparse matrix side of a paste.
const MAX_PASTE_SIDE: usize = 1 << 20;

thread_local! {
    static POOL: RefCell<Vec<Variables>> = const { RefCell::new(Vec::new()) };
    static ROWS: RefCell<Vec<ConstraintRow>> = const { RefCell::new(Vec::new()) };
}

fn output(values: Vec<f64>) -> usize {
    DATA.with_borrow_mut(|out| {
        *out = values;
        out.len()
    })
}

fn input() -> Vec<f64> {
    DATA.with_borrow(|v| v.clone())
}

fn mass_entries(pool: &[Variables]) -> usize {
    pool.iter()
        .map(|v| {
            if v.is_diagonal() {
                v.dof()
            } else {
                2 * v.dof() * v.dof()
            }
        })
        .sum()
}

fn jacobian_entries(rows: &[ConstraintRow]) -> usize {
    rows.iter()
        .map(|r| {
            (0..r.variables().len())
                .map(|n| r.jacobian(n).map_or(0, <[f64]>::len))
                .sum::<usize>()
        })
        .sum()
}

/// Empty the pool and the rows.
#[no_mangle]
pub extern "C" fn crow_reset() {
    POOL.set(vec![]);
    ROWS.set(vec![]);
}

/// Add a block: 0 ChVariablesGeneric(dof), 1 ChVariablesGenericDiagonalMass(dof),
/// 2 ChVariablesBodyOwnMass, 3 ChVariablesShaft, 4 ChVariablesNode. Returns its
/// index, or -1 past the limits.
#[no_mangle]
pub extern "C" fn crow_add_block(kind: u32, dof: usize) -> i32 {
    let block = match kind {
        0 => Variables::dense(dof),
        1 => Variables::diagonal(dof),
        2 => Ok(Variables::body()),
        3 => Ok(Variables::shaft()),
        4 => Ok(Variables::node()),
        _ => return -1,
    };
    let Ok(block) = block else { return -1 };
    POOL.with_borrow_mut(|pool| {
        if pool.len() >= MAX_BLOCKS
            || mass_entries(pool) + mass_entries(std::slice::from_ref(&block)) > MAX_MASS_ENTRIES
        {
            return -1;
        }
        pool.push(block);
        pool.len() as i32 - 1
    })
}

/// Write a field of block `index` from DATA: 0 state, 1 mass (dense matrix or
/// diagonal), 2 inverse mass (dense), 3 body mass and inertia (10 values), 4
/// shaft inertia, 5 node mass, 6 offset, 7 disabled (0 or 1).
#[no_mangle]
pub extern "C" fn crow_block_set(index: usize, field: u32) -> bool {
    let v = input();
    POOL.with_borrow_mut(|pool| {
        let Some(b) = pool.get_mut(index) else {
            return false;
        };
        let one = || (v.len() == 1).then(|| v[0]);
        match field {
            0 => b.set_state(&v).is_ok(),
            1 => b.set_mass(&v).is_ok(),
            2 => b.set_inverse_mass(&v).is_ok(),
            3 if v.len() == 10 && b.body_mass().is_some() => {
                let m = [[v[1], v[2], v[3]], [v[4], v[5], v[6]], [v[7], v[8], v[9]]];
                let mut next = b.clone();
                let ok = next.set_body_mass(v[0]).is_ok() && next.set_body_inertia(m).is_ok();
                if ok {
                    *b = next;
                }
                ok
            }
            4 => one().is_some_and(|x| b.set_shaft_inertia(x).is_ok()),
            5 => one().is_some_and(|x| b.set_node_mass(x).is_ok()),
            6 => match one() {
                Some(x) if x.fract() == 0. && (0. ..=u32::MAX as f64).contains(&x) => {
                    b.set_offset(x as u32);
                    true
                }
                _ => false,
            },
            7 => match one() {
                Some(x) if x == 0. || x == 1. => {
                    b.set_disabled(x == 1.);
                    true
                }
                _ => false,
            },
            _ => false,
        }
    })
}

/// Read a field of block `index` into DATA: 0 state, 1 mass matrix, 2 inverse
/// mass matrix, 6 offset, 7 disabled, 8 degree count. Returns the count, 0 if refused.
#[no_mangle]
pub extern "C" fn crow_block_get(index: usize, field: u32) -> usize {
    let values = POOL.with_borrow(|pool| {
        let b = pool.get(index)?;
        Some(match field {
            0 => b.state().to_vec(),
            1 => b.mass_matrix().into_owned(),
            2 => b.inverse_mass_matrix()?.into_owned(),
            6 => vec![b.offset() as f64],
            7 => vec![b.is_disabled() as u8 as f64],
            8 => vec![b.dof() as f64],
            _ => return None,
        })
    });
    values.map_or(0, output)
}

/// Add a row of a class (0 Ngeneric to 10 RollingTangential, [ConstraintClass::code]).
/// Returns its index, or -1.
#[no_mangle]
pub extern "C" fn crow_row_new(class: u32) -> i32 {
    let Some(class) = ConstraintClass::from_code(class) else {
        return -1;
    };
    ROWS.with_borrow_mut(|rows| {
        if rows.len() >= MAX_ROWS {
            return -1;
        }
        rows.push(ConstraintRow::new(class));
        rows.len() as i32 - 1
    })
}

fn with_row<T>(
    index: usize,
    f: impl FnOnce(&mut ConstraintRow, &mut Vec<Variables>) -> Option<T>,
) -> Option<T> {
    POOL.with_borrow_mut(|pool| ROWS.with_borrow_mut(|rows| f(rows.get_mut(index)?, pool)))
}

/// Check the Jacobian budget after a change, undoing it if exceeded.
fn budgeted(index: usize, change: impl FnOnce(&mut ConstraintRow, &[Variables]) -> bool) -> bool {
    POOL.with_borrow(|pool| {
        ROWS.with_borrow_mut(|rows| {
            let Some(row) = rows.get(index) else {
                return false;
            };
            let mut next = row.clone();
            if !change(&mut next, pool) {
                return false;
            }
            let before = rows[index].clone();
            rows[index] = next;
            if jacobian_entries(rows) > MAX_JACOBIAN_ENTRIES {
                rows[index] = before;
                return false;
            }
            true
        })
    })
}

/// `SetVariables` with the pool indices in DATA, -1 for a null block.
#[no_mangle]
pub extern "C" fn crow_row_set_variables(row: usize) -> bool {
    let v = input();
    let Some(blocks) = v
        .iter()
        .map(|&x| match x {
            -1. => Some(None),
            x if x.fract() == 0. && (0. ..MAX_BLOCKS as f64).contains(&x) => Some(Some(x as usize)),
            _ => None,
        })
        .collect::<Option<Vec<_>>>()
    else {
        return false;
    };
    budgeted(row, |r, pool| r.set_variables(&blocks, pool).is_ok())
}

/// `SetTuples`: DATA holds the `na` blocks of tuple a then those of tuple b.
#[no_mangle]
pub extern "C" fn crow_row_set_tuples(row: usize, na: usize) -> bool {
    let v = input();
    if na > v.len()
        || v.iter()
            .any(|&x| x.fract() != 0. || !(0. ..MAX_BLOCKS as f64).contains(&x))
    {
        return false;
    }
    let blocks: Vec<usize> = v.iter().map(|&x| x as usize).collect();
    let (a, b) = blocks.split_at(na);
    budgeted(row, |r, pool| r.set_tuples(a, b, pool).is_ok())
}

/// Write the Jacobian of side `side` from DATA.
#[no_mangle]
pub extern "C" fn crow_row_set_jacobian(row: usize, side: usize) -> bool {
    let v = input();
    with_row(row, |r, _| r.set_jacobian(side, &v).ok()).is_some()
}

/// Read a field of a row into DATA: 0 Jacobian of `side`, 1 Eq of `side`, 2 the
/// block indices, 3 the scalars [g_i, c_i, b_i, l_i, cfm_i, offset, valid,
/// disabled, redundant, broken, active, mode, linear, class], 4 the box, 5
/// friction and cohesion, 6 rolling and spinning, 7 the links (-1 for none), 8
/// the tuple sizes. Returns the count; 0 if refused or empty.
#[no_mangle]
pub extern "C" fn crow_row_get(row: usize, field: u32, side: usize) -> usize {
    let values = ROWS.with_borrow(|rows| {
        let r = rows.get(row)?;
        let f = r.flags();
        Some(match field {
            0 => r.jacobian(side)?.to_vec(),
            1 => r.eq(side)?.to_vec(),
            2 => r.variables().iter().map(|&i| i as f64).collect(),
            3 => {
                let bit = |b: bool| b as u8 as f64;
                vec![
                    r.schur_complement(),
                    r.residual(),
                    r.right_hand_side(),
                    r.lagrange_multiplier(),
                    f.compliance(),
                    r.offset() as f64,
                    bit(f.is_valid()),
                    bit(f.is_disabled()),
                    bit(f.is_redundant()),
                    bit(f.is_broken()),
                    bit(f.is_active()),
                    f.mode().code() as f64,
                    bit(r.is_linear()),
                    r.class().code() as f64,
                ]
            }
            4 => r.boxed_min_max()?.to_vec(),
            5 => r.friction_cohesion()?.to_vec(),
            6 => r.rolling_spinning()?.to_vec(),
            7 => r
                .links()
                .iter()
                .map(|l| l.map_or(-1., |i| i as f64))
                .collect(),
            8 => r.tuple_sizes()?.iter().map(|&n| n as f64).collect(),
            _ => return None,
        })
    });
    values.map_or(0, output)
}

/// Write a field of a row from DATA: 0 b_i, 1 l_i, 2 cfm_i, 3 g_i, 4 offset, 5
/// valid, 6 disabled, 7 redundant, 8 broken, 9 active, 10 mode code, 11 the box
/// [min, max], 12 friction and cohesion, 13 rolling and spinning, 14 three
/// links (-1 for none).
#[no_mangle]
pub extern "C" fn crow_row_set(row: usize, field: u32) -> bool {
    let v = input();
    with_row(row, |r, _| {
        let one = (v.len() == 1).then(|| v[0]);
        let flag = one.filter(|&x| x == 0. || x == 1.).map(|x| x == 1.);
        let f = r.flags_mut();
        match field {
            0 => r.set_right_hand_side(one?).ok()?,
            1 => r.set_lagrange_multiplier(one?).ok()?,
            2 => f.set_compliance(one?).then_some(())?,
            3 => r.set_schur_complement(one?).ok()?,
            4 => {
                let x = one.filter(|x| x.fract() == 0. && (0. ..=u32::MAX as f64).contains(x))?;
                r.set_offset(x as u32);
            }
            5 => f.set_valid(flag?),
            6 => f.set_disabled(flag?),
            7 => f.set_redundant(flag?),
            8 => f.set_broken(flag?),
            9 => f.set_active(flag?),
            10 => f.set_mode(ConstraintMode::from_code(
                one.filter(|x| x.fract() == 0. && *x >= 0.)? as u32,
            )?),
            11 if v.len() == 2 => r.set_boxed_min_max(v[0], v[1]).ok()?,
            12 if v.len() == 2 => r.set_friction_cohesion(v[0], v[1]).ok()?,
            13 if v.len() == 2 => r.set_rolling_spinning(v[0], v[1]).ok()?,
            14 if v.len() == 3 => {
                let links = v
                    .iter()
                    .map(|&x| match x {
                        -1. => Some(None),
                        x if x.fract() == 0. && (0. ..MAX_ROWS as f64).contains(&x) => {
                            Some(Some(x as usize))
                        }
                        _ => None,
                    })
                    .collect::<Option<Vec<_>>>()?;
                r.set_links([links[0], links[1], links[2]]).ok()?
            }
            _ => return None,
        }
        Some(())
    })
    .is_some()
}

/// Run an operation on a row. DATA holds its input and receives its output;
/// returns the output count, 1 for an operation without output, or -1 if
/// refused. 0 UpdateAuxiliary, 1 ComputeJacobianTimesState, 2 ComputeResidual,
/// 3 IncrementState([deltal]), 4 AddJacobianTimesVectorInto([result, vect...]),
/// 5 AddJacobianTransposedTimesScalarInto([l, result...]), 6 PasteJacobianInto
/// and 7 PasteJacobianTransposedInto ([rows, columns, start_row, start_col],
/// giving the count and the (row, column, value) triples in row-major order),
/// 8 Project, 9 the cone Project over the row list, 10 Violation([mc]).
#[no_mangle]
pub extern "C" fn crow_row_op(row: usize, op: u32) -> i32 {
    let v = input();
    let index = |x: f64| {
        (x.fract() == 0. && (0. ..=MAX_PASTE_SIDE as f64).contains(&x)).then_some(x as usize)
    };
    if op == 9 {
        return ROWS.with_borrow_mut(|rows| {
            if project_rows(rows, row).is_ok() {
                1
            } else {
                -1
            }
        });
    }
    let result = with_row(row, |r, pool| {
        Some(match op {
            0 => r.update_auxiliary(pool).map(|_| vec![]).ok()?,
            1 => vec![r.jacobian_times_state(pool).ok()?],
            2 => vec![r.compute_residual(pool).ok()?],
            3 if v.len() == 1 => r.increment_state(pool, v[0]).map(|_| vec![]).ok()?,
            4 if !v.is_empty() => {
                vec![r.add_jacobian_times_vector_into(v[0], &v[1..], pool).ok()?]
            }
            5 if !v.is_empty() => {
                let mut result = v[1..].to_vec();
                r.add_jacobian_transposed_times_scalar_into(&mut result, v[0], pool)
                    .ok()?;
                result
            }
            6 | 7 if v.len() == 4 => {
                let [rows, columns, start_row, start_col] =
                    [index(v[0])?, index(v[1])?, index(v[2])?, index(v[3])?];
                let mut m = SparseMatrix::new(rows, columns, false).ok()?;
                if op == 6 {
                    r.paste_jacobian_into(&mut m, start_row, start_col, pool)
                        .ok()?;
                } else {
                    r.paste_jacobian_transposed_into(&mut m, start_row, start_col, pool)
                        .ok()?;
                }
                let mut entries: Vec<_> = m.entries().map(|(i, j, x, _)| (i, j, x)).collect();
                entries.sort_by_key(|&(i, j, _)| (i, j));
                let mut out = vec![entries.len() as f64];
                for (i, j, x) in entries {
                    out.extend([i as f64, j as f64, x]);
                }
                out
            }
            8 => r.project().map(|_| vec![]).ok()?,
            10 if v.len() == 1 => vec![r.violation(v[0])],
            _ => return None,
        })
    });
    match result {
        Some(values) if values.is_empty() => 1,
        Some(values) => output(values) as i32,
        None => -1,
    }
}

/// `operator=`: copy row `source` into row `target` of the same class.
#[no_mangle]
pub extern "C" fn crow_row_assign(target: usize, source: usize, compiled_quirks: bool) -> bool {
    let Some(other) = ROWS.with_borrow(|rows| rows.get(source).cloned()) else {
        return false;
    };
    budgeted(target, |r, _| {
        r.assign_from(&other, compiled_quirks).is_ok()
    })
}

/// `operator==` of two rows: the compliance, the flags and the mode. -1 for an unknown row.
#[no_mangle]
pub extern "C" fn crow_row_same_flags(a: usize, b: usize) -> i32 {
    ROWS.with_borrow(|rows| match (rows.get(a), rows.get(b)) {
        (Some(x), Some(y)) => x.same_flags(y) as i32,
        _ => -1,
    })
}

/// The JSON archive of a row into INPUT. Returns the byte count, 0 if refused.
#[no_mangle]
pub extern "C" fn crow_row_archive(row: usize) -> usize {
    let Some(json) = ROWS.with_borrow(|rows| rows.get(row)?.archive_json()) else {
        return 0;
    };
    INPUT.with_borrow_mut(|text| {
        *text = json.into_bytes();
        text.len()
    })
}

/// Read a JSON archive in INPUT into a row.
#[no_mangle]
pub extern "C" fn crow_row_read(row: usize) -> bool {
    INPUT.with_borrow(|text| {
        std::str::from_utf8(text)
            .is_ok_and(|s| with_row(row, |r, _| r.read_archive(s).ok()).is_some())
    })
}
