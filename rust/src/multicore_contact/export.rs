// Copyright (c) 2016 projectchrono.org. BSD license, see LICENSE.
//! The text output of ChDataManager.cpp: `OutputEigenVector`,
//! `OutputEigenMatrix`, `PrintMatrix` and `ExportCurrentSystem`, as strings
//! in place of files and the console.

use super::system::SystemNsc;
use crate::cxx_text::{scientific_point, stream};

/// Most values that [`print_matrix`] writes.
pub const MAX_PRINTED_VALUES: usize = 1 << 20;

/// `OutputEigenVector`: one value per line in scientific notation with 16
/// digits after the point.
pub fn output_vector(values: &[f64]) -> String {
    values
        .iter()
        .map(|&v| scientific_point(v, 16) + "\n")
        .collect()
}

/// `OutputEigenMatrix`: the size, then the row, column and value of every
/// stored entry in the order given.
pub fn output_matrix(rows: usize, cols: usize, entries: &[(usize, usize, f64)]) -> String {
    let mut out = format!("{rows} {cols}\n");
    for &(r, c, v) in entries {
        out += &format!("{r} {c} {}\n", scientific_point(v, 16));
    }
    out
}

/// `PrintMatrix`: the size, then every row with its index and all its
/// values, zeros included, with the six digits of a C++ stream. `None` for
/// an entry out of range or more than [`MAX_PRINTED_VALUES`] values.
pub fn print_matrix(rows: usize, cols: usize, entries: &[(usize, usize, f64)]) -> Option<String> {
    let count = rows
        .checked_mul(cols)
        .filter(|&n| n <= MAX_PRINTED_VALUES)?;
    let mut dense = vec![0.; count];
    for &(r, c, v) in entries {
        if r >= rows || c >= cols {
            return None;
        }
        dense[r * cols + c] = v;
    }
    let mut out = format!("{rows} {cols}\n");
    for r in 0..rows {
        out += &format!("{r} ");
        for v in &dense[r * cols..(r + 1) * cols] {
            out += &stream(*v);
            out.push(' ');
        }
        out.push('\n');
    }
    Some(out)
}

/// The files of `ExportCurrentSystem`.
#[derive(Clone, Debug, PartialEq)]
pub struct SystemExport {
    /// `dump_r.dat`: the right-hand side of the last stage, one value per
    /// constraint.
    pub r: String,
    /// `dump_b.dat`: the correction terms.
    pub b: String,
    /// `dump_fric.dat`, one value per constraint: per contact its sliding
    /// friction and -1 for each of its other rows (three rows in SLIDING,
    /// six in SPINNING), contact by contact, then -2 for the other rows.
    pub friction: String,
    /// `dump_D.dat`: D^T.
    pub d_t: String,
    /// `dump_Minv.dat`: M^-1.
    pub m_inv: String,
}

/// `ExportCurrentSystem` after the last step of `system`; `None` before the
/// first. The compiled function never writes a file: `VectorType
/// fric(num_constraints, -2)` (ChDataManager.cpp:85) gives Eigen a size of
/// `num_constraints` by -2, whose allocation throws `std::bad_alloc`, where
/// the comment asks for a vector filled with -2. Here the friction file
/// holds that vector; a system built with `compiled_quirks` refuses the
/// call (`None`), as the compiled one fails.
pub fn export_current_system(system: &SystemNsc) -> Option<SystemExport> {
    if system.compiled_quirks() {
        return None;
    }
    let rows = system.last_rows()?;
    let problem = rows.problem();
    let width = system.last_mode()?.width();
    let mut friction = vec![-2.; problem.size()];
    let contacts = friction.chunks_exact_mut(width);
    for (chunk, m) in contacts.zip(system.contact_materials()) {
        chunk.fill(-1.);
        chunk[0] = m.friction[0];
    }
    let columns = rows.m_inv_rows();
    Some(SystemExport {
        r: output_vector(system.stage_rhs()),
        b: output_vector(rows.bias()),
        friction: output_vector(&friction),
        d_t: output_matrix(problem.size(), columns, &rows.d_t()),
        m_inv: output_matrix(columns, columns, &rows.m_inv()),
    })
}
