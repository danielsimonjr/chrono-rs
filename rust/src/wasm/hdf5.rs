//! HDF5 files without the HDF5 library. The input buffer holds a dataset path, a NUL
//! byte, then the whole file. Results go to the shared `f64` output array; a negative
//! result means the file or path was refused.
use super::geometry::{DATA, INPUT};
use crate::chrono_io::utils_hdf5::{read_double, read_matrix, read_vector, Quirks};
use crate::hdf5::File;

/// `kind` 0 `ReadDouble`, 1 `ReadVector`, 2 `ReadMatrix` (output: rows, columns,
/// values), 3 any numeric dataset (output: rank, dimensions, values). Returns the
/// output length.
#[no_mangle]
pub extern "C" fn hdf5_read(kind: u32, compiled: bool) -> i32 {
    let quirks = Quirks { compiled };
    let out = INPUT.with_borrow(|bytes| {
        let split = bytes.iter().position(|&b| b == 0)?;
        let path = std::str::from_utf8(&bytes[..split]).ok()?;
        let file = File::parse(&bytes[split + 1..]).ok()?;
        let mut out = Vec::new();
        match kind {
            0 => out.extend([1., 1., read_double(&file, path, quirks).ok()?]),
            1 => {
                let v = read_vector(&file, path, quirks).ok()?;
                out.extend([v.len() as f64, 1.]);
                out.extend(v);
            }
            2 => {
                let m = read_matrix(&file, path, quirks).ok()?;
                out.extend([m.rows as f64, m.columns as f64]);
                out.extend(m.values);
            }
            3 => {
                let value = file.read(&file.dataset(path).ok()?).ok()?;
                out.push(value.shape.len() as f64);
                out.extend(value.shape.iter().map(|&d| d as f64));
                out.extend(value.to_f64().ok()?);
            }
            _ => return None,
        }
        Some(out)
    });
    let Some(out) = out else { return -1 };
    let Ok(len) = i32::try_from(out.len()) else {
        return -1;
    };
    DATA.with(|slot| slot.replace(out));
    len
}
