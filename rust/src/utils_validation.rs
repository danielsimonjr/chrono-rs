// Copyright (c) 2014 projectchrono.org. BSD license, see LICENSE.
//! utils::ChValidation: norms of simulation results and of their differences from
//! reference data, column by column.
//!
//! [`Data`] holds the columns of a table. The first column is time; norms cover the
//! other columns. [`Validation::compare`] follows `Process(sim, ref)`: the tables need the
//! same number of columns, the comparison stops at the shorter table, and the L2 norm of
//! the difference of the time columns must not exceed 1e-10. [`Validation::of`] follows
//! `Process(sim)`, the norms of the columns themselves. The L2 norm is `sqrt(Σ d²)`, the
//! RMS norm `sqrt(Σ d² / n)` (`ChMatrixEigenExtensions::rmsNorm`) and the infinity norm
//! `max |d|`. Sums of squares follow the order of Eigen's SSE2 reduction of a dynamic
//! vector (see [`eigen_sum`]), so the norms equal those of the reference build.
//!
//! [`Data::parse`] follows `ReadDataFile`: leading lines that start with `#` are
//! comments, the next line holds the space-separated column headers, and every other
//! line one row of numbers. Text after the last header column is ignored, as in C++.
//!
//! Differences from the C++ class, with the reason:
//! - Invalid input gives `None`: empty tables, tables without rows, ragged columns,
//!   non-finite values, and data lines with missing or malformed numbers. The C++
//!   class reads `data[0]` of an empty table before its size check (`ChValidation.cpp`,
//!   `Process(const Data&)`), `CreateData` reads past a short column, and `ReadDataFile`
//!   writes past its rows when the last line has no line break, or leaves values unset
//!   for a short line.
//! - The validation data path is not a global: it is a prefix of
//!   [`crate::data_path::DataPaths`].
//! - `Process(const Data&)` leaves the headers of an earlier file in the simulation table
//!   (`ChValidation.cpp` clears the reference headers only, below the comment that both
//!   become empty). Tables from columns have empty headers here.

/// Most columns of a data file read by [`Data::parse`].
pub const MAX_COLUMNS: usize = 4096;

/// Most values of one table (columns × rows), 16 MiB of numbers.
pub const MAX_VALUES: usize = 1 << 21;

/// Sum of the terms in the order of Eigen's vectorized reduction of a dynamic `double`
/// vector with two-lane packets (`redux_impl`, linear vectorized traversal): two packet
/// accumulators over blocks of four terms, one more packet, the two lanes, then the
/// remaining term. The order is kept on every target, Wasm included.
pub fn eigen_sum(terms: &[f64]) -> f64 {
    eigen_reduce(terms.len(), |i| terms[i])
}

/// Dot product `a · b` of two dynamic `double` vectors of equal length in the order of
/// [`eigen_sum`], as Eigen reduces `a.cwiseProduct(b)`. The solver and the norms share
/// this one reduction.
pub(crate) fn eigen_dot(a: &[f64], b: &[f64]) -> f64 {
    debug_assert_eq!(a.len(), b.len());
    eigen_reduce(a.len().min(b.len()), |i| a[i] * b[i])
}

fn eigen_reduce(n: usize, term: impl Fn(usize) -> f64) -> f64 {
    if n < 4 {
        // At most one packet: the first term alone, or the two lanes and the rest.
        return match n {
            0 => 0.,
            1 => term(0),
            _ => (2..n).fold(term(0) + term(1), |s, i| s + term(i)),
        };
    }
    let blocks = n / 4;
    let mut lanes = [term(0), term(1), term(2), term(3)];
    for b in 1..blocks {
        for (k, lane) in lanes.iter_mut().enumerate() {
            *lane += term(4 * b + k);
        }
    }
    let (mut even, mut odd) = (lanes[0] + lanes[2], lanes[1] + lanes[3]);
    let mut i = 4 * blocks;
    if n - i >= 2 {
        even += term(i);
        odd += term(i + 1);
        i += 2;
    }
    (i..n).fold(even + odd, |s, k| s + term(k))
}

/// The kind of norm (`ChValidation::NormType`).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum NormType {
    L2,
    Rms,
    Inf,
}

impl NormType {
    /// The kinds in the order of the C++ enumerators.
    pub const ALL: [Self; 3] = [Self::L2, Self::Rms, Self::Inf];

    /// `GetNormTypeAsString`: `L2`, `RMS` or `L-infinity`.
    pub fn name(self) -> &'static str {
        match self {
            Self::L2 => "L2",
            Self::Rms => "RMS",
            Self::Inf => "L-infinity",
        }
    }
}

/// A table of finite values stored by column, with one header per column.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct Data {
    headers: Vec<String>,
    columns: Vec<Vec<f64>>,
}

impl Data {
    /// `ChValidation::CreateData`: columns of equal length with empty headers.
    /// Rejects an empty list, a list without rows, ragged columns, non-finite values and
    /// more than [`MAX_VALUES`] values.
    pub fn from_columns(columns: Vec<Vec<f64>>) -> Option<Self> {
        let rows = columns.first()?.len();
        if rows == 0
            || rows.saturating_mul(columns.len()) > MAX_VALUES
            || columns
                .iter()
                .any(|c| c.len() != rows || c.iter().any(|v| !v.is_finite()))
        {
            return None;
        }
        Some(Self {
            headers: vec![String::new(); columns.len()],
            columns,
        })
    }

    /// `ChValidation::ReadDataFile` on the text of a file. Rejects more than
    /// [`MAX_COLUMNS`] headers.
    pub fn parse(text: &str) -> Option<Self> {
        let mut lines = text.lines().skip_while(|l| l.starts_with('#'));
        let header = lines.next()?;
        if header.split_ascii_whitespace().nth(MAX_COLUMNS).is_some() {
            return None;
        }
        let headers: Vec<String> = header.split_ascii_whitespace().map(str::to_owned).collect();
        let mut columns = vec![Vec::new(); headers.len()];
        for (row, line) in lines.enumerate() {
            if row.saturating_mul(columns.len()) >= MAX_VALUES {
                return None;
            }
            let mut values = line.split_ascii_whitespace();
            for column in &mut columns {
                column.push(values.next()?.parse::<f64>().ok()?);
            }
        }
        let mut data = Self::from_columns(columns)?;
        data.headers = headers;
        Some(data)
    }

    /// Column headers. Tables built from columns have empty headers.
    pub fn headers(&self) -> &[String] {
        &self.headers
    }

    /// The columns; the first is time.
    pub fn columns(&self) -> &[Vec<f64>] {
        &self.columns
    }

    /// Number of rows.
    pub fn rows(&self) -> usize {
        self.columns.first().map_or(0, Vec::len)
    }
}

/// Norms of one table or of the difference of two (`ChValidation` after a successful
/// `Process`). `Validation::default()` is `ChValidation()`: no tables and no norms.
///
/// Each call makes a new value. A `ChValidation` that is used again keeps old state:
/// `ReadDataFile` appends the headers to those of the last file, which doubles the
/// columns, `Process(sim_data, ref_data)` leaves the simulation headers of a file, and
/// `Process(sim_data)` leaves the reference data (`ChValidation.cpp`).
#[derive(Clone, Debug, Default, PartialEq)]
pub struct Validation {
    sim: Data,
    reference: Option<Data>,
    l2: Vec<f64>,
    rms: Vec<f64>,
    inf: Vec<f64>,
}

fn norms(columns: impl Iterator<Item = Vec<f64>>) -> [Vec<f64>; 3] {
    let mut out: [Vec<f64>; 3] = Default::default();
    for d in columns {
        let squares: Vec<f64> = d.iter().map(|x| x * x).collect();
        let sum = eigen_sum(&squares);
        out[0].push(sum.sqrt());
        out[1].push((sum / d.len() as f64).sqrt());
        out[2].push(d.iter().fold(0., |m: f64, x| m.max(x.abs())));
    }
    out
}

impl Validation {
    /// `Process(sim_data, ref_data)`. Returns `None` when the column counts differ or
    /// the time columns differ by more than 1e-10 in the L2 norm over the common rows.
    pub fn compare(sim: Data, reference: Data) -> Option<Self> {
        if sim.columns.len() != reference.columns.len() {
            return None;
        }
        let n = sim.rows().min(reference.rows());
        let difference = |c: usize| -> Vec<f64> {
            sim.columns[c][..n]
                .iter()
                .zip(&reference.columns[c][..n])
                .map(|(a, b)| a - b)
                .collect()
        };
        let [time] = norms(std::iter::once(difference(0)))[0][..] else {
            return None;
        };
        if time > 1e-10 {
            return None;
        }
        let [l2, rms, inf] = norms((1..sim.columns.len()).map(difference));
        Some(Self {
            sim,
            reference: Some(reference),
            l2,
            rms,
            inf,
        })
    }

    /// `Process(sim_data)`: norms of every column but the first.
    pub fn of(sim: Data) -> Self {
        let [l2, rms, inf] = norms(sim.columns[1..].iter().cloned());
        Self {
            sim,
            reference: None,
            l2,
            rms,
            inf,
        }
    }

    /// `GetNumColumns`, time included.
    pub fn num_columns(&self) -> usize {
        self.sim.columns.len()
    }

    /// `GetNumRows`: the rows of the simulation table.
    pub fn num_rows(&self) -> usize {
        self.sim.rows()
    }

    /// `GetSimData` and `GetHeadersSimData`.
    pub fn sim(&self) -> &Data {
        &self.sim
    }

    /// `GetRefData` and `GetHeadersRefData`; `None` after [`Self::of`].
    pub fn reference(&self) -> Option<&Data> {
        self.reference.as_ref()
    }

    /// `GetL2norms`, `GetRMSnorms` or `GetINFnorms`: one norm per column after time.
    /// `GetL2norm(col)` and its siblings are `norms(kind).get(col)`.
    pub fn norms(&self, kind: NormType) -> &[f64] {
        match kind {
            NormType::L2 => &self.l2,
            NormType::Rms => &self.rms,
            NormType::Inf => &self.inf,
        }
    }

    /// `ChValidation::Test` after a successful process: true when no norm of the kind
    /// exceeds the tolerance.
    pub fn passes(&self, kind: NormType, tolerance: f64) -> bool {
        self.norms(kind).iter().all(|&n| n <= tolerance)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn eigen_order_and_names() {
        assert_eq!(eigen_sum(&[]), 0.);
        assert_eq!(eigen_sum(&[1., 2., 3.]), 6.);
        // ((1e16 + 1) + 1) loses both ones; pairwise lanes keep one of them.
        let terms = [1e16, 1., 1., 0., 1., 1., -1e16];
        assert_eq!(eigen_sum(&terms), 2.);
        assert_eq!(terms.iter().sum::<f64>(), 0.);
        // Eigen loads the first packet without adding it to zero: a sum of -0 terms is -0.
        let zeros = [-0.; 6];
        for n in 0..6 {
            let expected = if n == 0 { 0. } else { -0. };
            assert_eq!(
                eigen_sum(&zeros[..n]).to_bits(),
                f64::to_bits(expected),
                "{n}"
            );
            let ones = [1.; 6];
            assert_eq!(
                eigen_dot(&zeros[..n], &ones[..n]).to_bits(),
                f64::to_bits(expected)
            );
        }
        let a: Vec<f64> = (0..11)
            .map(|i| 1e16_f64.powi(i % 3) * (i as f64 - 4.5))
            .collect();
        let b: Vec<f64> = (0..11).map(|i| 0.1 * i as f64 - 0.3).collect();
        let products: Vec<f64> = a.iter().zip(&b).map(|(x, y)| x * y).collect();
        assert_eq!(eigen_dot(&a, &b).to_bits(), eigen_sum(&products).to_bits());
        assert_eq!(NormType::Inf.name(), "L-infinity");
    }

    #[test]
    fn large_tables_are_rejected() {
        // 32 MB of columns grew the Wasm memory by 77 MiB with their copies.
        assert!(Data::from_columns(vec![vec![0.; MAX_VALUES / 2 + 1]; 2]).is_none());
        assert!(Data::from_columns(vec![vec![0.; MAX_VALUES / 2]; 2]).is_some());
        let rows = "0 0\n".repeat(MAX_VALUES / 2 + 1);
        assert!(Data::parse(&format!("t x\n{rows}")).is_none());
    }

    #[test]
    fn wide_headers_are_rejected() {
        // Each header allocates a name and an empty column: about 60 bytes from 2.
        let wide = "a ".repeat(MAX_COLUMNS + 1) + "\n";
        assert!(Data::parse(&wide).is_none());
        let at_limit = "a ".repeat(MAX_COLUMNS) + "\n" + &"0 ".repeat(MAX_COLUMNS);
        assert_eq!(Data::parse(&at_limit).unwrap().columns().len(), MAX_COLUMNS);
    }

    #[test]
    fn invalid_tables_are_rejected() {
        assert!(Data::from_columns(vec![]).is_none());
        assert!(Data::from_columns(vec![vec![]]).is_none());
        assert!(Data::from_columns(vec![vec![0., 1.], vec![2.]]).is_none());
        assert!(Data::from_columns(vec![vec![0., f64::NAN]]).is_none());
        for text in [
            "",
            "# only\n",
            "t x\n0\n",
            "t x\n0 a\n",
            "t x\n",
            "\n0 1\n",
            "t x\n0 1\n\n",
        ] {
            assert!(Data::parse(text).is_none(), "{text:?}");
        }
        let data = Data::parse("# c\n#\nt  x\ty\n0 1 2 extra\n1 3 4").unwrap();
        assert_eq!(data.headers(), ["t", "x", "y"]);
        assert_eq!(data.columns(), [vec![0., 1.], vec![1., 3.], vec![2., 4.]]);
        let a = Data::from_columns(vec![vec![0., 1.], vec![1., 1.]]).unwrap();
        let b = Data::from_columns(vec![vec![0., 1.]]).unwrap();
        let shifted = Data::from_columns(vec![vec![0., 1. + 1e-9], vec![1., 1.]]).unwrap();
        assert!(Validation::compare(a.clone(), b).is_none());
        assert!(Validation::compare(a.clone(), shifted).is_none());
        let v = Validation::compare(a.clone(), a).unwrap();
        assert_eq!(v.norms(NormType::L2), [0.]);
        assert!(v.passes(NormType::Rms, 0.));
    }
}
