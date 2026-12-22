//! Replay rust/tests/tdpf-bemio.csv: SEA-Stack's real H5FileInfo::ReadH5Data on the
//! 5 m and 0.12 m BEMIO spheres, the OSWEC flap and 14 water depth strings (read with
//! the compiled quirks, as the table holds the compiled results). Scaling multiplies by
//! the same factors in the same order, so every value compares exactly (tolerance 0).
use chrono_rs::hdf5::Error;
use chrono_rs::tdpf::bemio::{Array, BemioData};
use chrono_rs::tdpf::HeaveModel;

fn bytes(name: &str) -> Vec<u8> {
    let root = concat!(env!("CARGO_MANIFEST_DIR"), "/../data/fsi-tdpf/");
    let file = if name == "oswec" { "oswec" } else { "sphere" };
    std::fs::read(format!("{root}{name}/{file}.h5")).unwrap()
}

/// File `k` (3 to 16) of the water depth strings that src/tests/rust/tdpf-bemio.sh
/// writes with h5py.
fn depth(k: usize) -> Vec<u8> {
    let path = concat!(env!("CARGO_MANIFEST_DIR"), "/tests/tdpf-bemio-depth.");
    std::fs::read(format!("{path}{k}.h5")).unwrap()
}

fn strided<const N: usize>(a: &Array<N>, stride: usize) -> Vec<f64> {
    let mut out: Vec<f64> = a.dims.iter().map(|&d| d as f64).collect();
    out.extend(a.values.iter().step_by(stride));
    out
}

#[test]
fn bemio_files_match_seastack() {
    let files = [bytes("sphere_5.0"), bytes("sphere_0.12"), bytes("oswec")];
    let data: Vec<BemioData> = files
        .iter()
        .map(|b| BemioData::read(b, 1).unwrap())
        .collect();
    let mut lines = 0;
    for line in include_str!("tdpf-bemio.csv").lines() {
        let row: Vec<f64> = line.split(',').map(|x| x.parse().unwrap()).collect();
        let (file, field, n) = (row[0] as usize, row[1] as usize, row[2] as usize);
        lines += 1;
        if file >= 3 {
            // A water depth string, read with no body; field 13 is a refusal.
            let read = BemioData::read_with(&depth(file), 0, true);
            if field == 13 {
                assert!(read.is_err(), "file {file}");
                continue;
            }
            let d = read.unwrap();
            let infinite = d.water_depth.is_infinite();
            let finite = if infinite { 0. } else { d.water_depth };
            let actual = [d.rho, d.g, f64::from(u8::from(infinite)), finite];
            assert_eq!(actual[..], row[3..], "file {file}");
            continue;
        }
        let d = &data[file];
        let b = &d.bodies[0];
        let dense = if file < 2 { 1 } else { 7 };
        let actual = match field {
            0 => [vec![d.rho, d.g, d.water_depth], d.wave_directions.clone()].concat(),
            1 => vec![b.disp_vol, b.rirf_timestep],
            2 => b.cg.clone(),
            3 => b.cb.clone(),
            4 => strided(&b.lin_matrix, 1),
            5 => strided(&b.inf_added_mass, 1),
            6 => b.rirf_time.clone(),
            7 => strided(&b.rirf, 7),
            8 => b.frequencies.clone(),
            9 => strided(&b.excitation_mag, dense),
            10 => strided(&b.excitation_phase, dense),
            11 => b.excitation_irf_time.clone(),
            12 => strided(&b.excitation_irf, 7),
            _ => unreachable!(),
        };
        assert_eq!(actual.len(), n, "file {file} field {field}");
        assert_eq!(actual, row[3..], "file {file} field {field}");
    }
    assert_eq!(lines, 3 * 13 + 14);
}

#[test]
fn variable_length_depth_strings_keep_zero_as_compiled() {
    // File 16 holds "250" as a variable-length string: parsed by default, 0 as the
    // compiled C++ reads the bytes of a char pointer.
    assert_eq!(BemioData::read(&depth(16), 0).unwrap().water_depth, 250.);
    assert_eq!(
        BemioData::read_with(&depth(16), 0, true)
            .unwrap()
            .water_depth,
        0.
    );
    // Fixed-length strings are the same in both modes.
    assert_eq!(
        BemioData::read_with(&depth(4), 0, true)
            .unwrap()
            .water_depth,
        16.
    );
}

#[test]
fn heave_model_from_file_equals_generated_tables() {
    let data = BemioData::read(&bytes("sphere_5.0"), 1).unwrap();
    let model = HeaveModel::from_bemio(&data, 0).unwrap();
    let table = HeaveModel::sphere_5m();
    assert_eq!(model.reference_z, table.reference_z);
    assert_eq!(model.buoyancy, table.buoyancy);
    assert_eq!(model.stiffness, table.stiffness);
    assert_eq!(model.added_mass, table.added_mass);
    assert_eq!(model.excitation, table.excitation);
    assert_eq!(model.radiation, table.radiation);
    assert!(HeaveModel::from_bemio(&data, 1).is_none());
}

#[test]
fn malformed_bemio_files_are_refused() {
    let sphere = bytes("sphere_0.12");
    assert!(matches!(
        BemioData::read(&sphere, 2),
        Err(Error::NotFound(_))
    ));
    assert_eq!(
        BemioData::read(&sphere[..4096], 1).err(),
        Some(Error::Truncated)
    );
    let h5py = include_bytes!("hdf5-h5py-earliest.h5");
    assert!(matches!(BemioData::read(h5py, 1), Err(Error::NotFound(_))));
    assert_eq!(BemioData::read(&sphere, 0).unwrap().bodies.len(), 0);
}
