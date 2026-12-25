//! Exports for `rust/src/utils_validation.rs` (utils::ChValidation).
use super::any_geometry::output;
use super::geometry::{DATA, INPUT};
use crate::utils_validation::{Data, NormType, Validation};

fn table(values: &[f64], columns: usize, rows: usize) -> Option<Data> {
    Data::from_columns(
        values
            .chunks(rows.max(1))
            .take(columns)
            .map(<[f64]>::to_vec)
            .collect(),
    )
}

/// DATA holds the simulation columns (`columns` × `sim_rows`, column by column, time
/// first), then the reference columns (`columns` × `ref_rows`); `ref_rows` 0 means no
/// reference (`Process(sim)`). On return DATA holds the L2, then the RMS, then the
/// infinity norms of the columns after time. 0 means the input was rejected.
#[no_mangle]
pub extern "C" fn validation_norms(columns: u32, sim_rows: u32, ref_rows: u32) -> usize {
    let (columns, sim_rows, ref_rows) = (columns as usize, sim_rows as usize, ref_rows as usize);
    DATA.with_borrow_mut(|v| {
        let split = columns.checked_mul(sim_rows).filter(|&n| n <= v.len());
        let Some(split) = split else {
            return 0;
        };
        let total = columns
            .checked_mul(ref_rows)
            .and_then(|n| n.checked_add(split));
        if columns < 2 || total != Some(v.len()) {
            return 0;
        }
        let Some(sim) = table(&v[..split], columns, sim_rows) else {
            return 0;
        };
        let result = if ref_rows == 0 {
            Some(Validation::of(sim))
        } else {
            table(&v[split..], columns, ref_rows).and_then(|r| Validation::compare(sim, r))
        };
        let Some(result) = result else {
            return 0;
        };
        *v = NormType::ALL
            .iter()
            .flat_map(|&k| result.norms(k).to_vec())
            .collect();
        v.len()
    })
}

/// INPUT holds the text of a ChValidation data file. On return DATA holds the number of
/// columns, the number of rows, then the columns. 0 means the text was rejected.
#[no_mangle]
pub extern "C" fn validation_parse() -> usize {
    let Some(data) = INPUT.with_borrow(|b| std::str::from_utf8(b).ok().and_then(Data::parse))
    else {
        return 0;
    };
    DATA.with_borrow_mut(|v| {
        v.clear();
        v.extend([data.columns().len() as f64, data.rows() as f64]);
        v.extend(data.columns().iter().flatten());
        v.len()
    })
}

/// Replace the text of a data file in INPUT by its column headers, separated by line
/// breaks (`GetHeadersSimData`, `GetHeadersRefData`). Returns the length in bytes; 0 means
/// the text was rejected.
#[no_mangle]
pub extern "C" fn validation_headers() -> usize {
    output(INPUT.with_borrow(|b| {
        let data = std::str::from_utf8(b).ok().and_then(Data::parse)?;
        Some(data.headers().join("\n"))
    }))
}

/// `GetNormTypeAsString` of 0 L2, 1 RMS or 2 infinity, as text in INPUT. Returns its
/// length, or 0 for another code.
#[no_mangle]
pub extern "C" fn validation_norm_name(kind: u32) -> usize {
    output(
        NormType::ALL
            .get(kind as usize)
            .map(|k| k.name().to_owned()),
    )
}
