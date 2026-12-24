//! Diagnostic text files for ChSystemDescriptor. Native and browser callers
//! choose the filename prefix and where to store the returned strings.
use super::{InvalidInput, MatrixPart, Result, SparseMatrix, SystemDescriptor};
use crate::vehicle_json::Object;
use std::fmt::Write;

/// The file suffix in the corresponding Chrono diagnostic writer.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Diagnostic {
    /// H.dat
    Mass,
    /// Cq.dat
    Jacobian,
    /// E.dat
    Compliance,
    /// f.dat
    Force,
    /// b.dat
    Bias,
    /// Z.dat assembled from sparse blocks.
    System,
    /// Z.dat reconstructed by multiplying each basis column.
    SystemProducts,
    /// rhs.dat for either system writer.
    Rhs,
}

// Classic ostream scientific notation always includes an exponent sign
// and at least two exponent digits, including for signed zero.
pub(crate) fn scientific(out: &mut String, x: f64) {
    let raw = format!("{x:.12e}");
    let (value, exponent) = raw.split_once('e').unwrap();
    write!(out, "{value}e{:+03}", exponent.parse::<i32>().unwrap()).unwrap();
}

pub(crate) fn number(out: &mut String, x: f64) {
    scientific(out, x);
    out.push('\n');
}

fn vector(values: Vec<f64>) -> String {
    let mut out = String::new();
    for x in values {
        number(&mut out, x);
    }
    out
}

fn sparse(matrix: &SparseMatrix, one_indexed: bool) -> String {
    let mut out = String::new();
    let offset = usize::from(one_indexed);
    let last = (matrix.rows() - 1, matrix.columns() - 1);
    let mut seen = (false, false);
    for (i, j, x, _) in matrix.entries() {
        seen.0 |= i == last.0;
        seen.1 |= j == last.1;
        if x != 0. {
            write!(out, "{} {} ", i + offset, j + offset).unwrap();
            number(&mut out, x);
        }
    }
    if !(seen.0 && seen.1) {
        write!(out, "{} {} ", last.0 + offset, last.1 + offset).unwrap();
        number(&mut out, 0.);
    }
    out
}

impl SystemDescriptor {
    /// Contents of one file from WriteMatrixBlocks, WriteMatrix or
    /// WriteMatrixSpmv. Indexing affects coordinates only. The product
    /// diagnostic requires one matrix-free multiply per system column.
    pub fn diagnostic(&self, field: Diagnostic, one_indexed: bool) -> Result<String> {
        use Diagnostic::*;
        let (rows, cols, part) = match field {
            Force => return Ok(vector(self.forces())),
            Bias => return Ok(vector(self.biases())),
            Rhs => return Ok(vector(self.rhs(1.)?)),
            System => return Ok(sparse(&self.matrix(1.)?, one_indexed)),
            SystemProducts => {
                let n = self.n + self.k;
                let mut matrix = SparseMatrix::new(n, n, false)?;
                let mut basis = vec![0.; n];
                for j in 0..n {
                    basis[j] = 1.;
                    for (i, x) in self.product(&basis)?.into_iter().enumerate() {
                        if x != 0. {
                            matrix.set_element(i, j, x, 0., true)?;
                        }
                    }
                    basis[j] = 0.;
                }
                return Ok(sparse(&matrix, one_indexed));
            }
            Mass => (self.n, self.n, MatrixPart::MassKrm),
            Jacobian => (
                self.k,
                self.n,
                MatrixPart::Jacobian {
                    transpose: false,
                    bilateral_only: false,
                },
            ),
            Compliance => (
                self.k,
                self.k,
                MatrixPart::Compliance {
                    bilateral_only: false,
                },
            ),
        };
        if rows == 0 {
            return Ok(String::new());
        }
        let mut matrix = SparseMatrix::new(rows, cols, false)?;
        self.write(&mut matrix, part, [0, 0], 1.)?;
        Ok(sparse(&matrix, one_indexed))
    }

    /// Chrono's by-value descriptor archive contains only a version tag.
    /// No block data, constraints, offsets or state are serialized.
    pub fn metadata_json(&self) -> &'static str {
        "{ \n\t\"descriptor\"\t: \n\t{\n\t\t\"_version_ChSystemDescriptor\"\t: 0\n\t}\n}\n"
    }

    /// Validate version-only metadata. Keep the descriptor's state intact.
    pub fn read_metadata(&self, text: &str) -> Result<()> {
        const KEY: &str = "_version_ChSystemDescriptor";
        if text.len() > 4096 {
            return Err(InvalidInput);
        }
        let root = Object::parse_archive(text).ok_or(InvalidInput)?;
        let obj = root.object("descriptor").ok_or(InvalidInput)?;
        if root.only_keys(&["descriptor"]) && obj.only_keys(&[KEY]) && obj.id(KEY) == Some(0) {
            Ok(())
        } else {
            Err(InvalidInput)
        }
    }
}
