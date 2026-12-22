//! Reader of the headerless CSV fixtures that the C++ generators write: one record per line, every
//! field a number. Shared by the replay tests.

/// Parse every non-empty line into its numbers.
pub fn rows(csv: &str) -> Vec<Vec<f64>> {
    csv.lines()
        .filter(|line| !line.is_empty())
        .map(|line| {
            line.split(',')
                .map(|v| v.parse().expect("number"))
                .collect()
        })
        .collect()
}
