//! Replay rust/tests/tdpf-bemio.csv: SEA-Stack's real H5FileInfo::ReadH5Data on the
//! 5 m and 0.12 m BEMIO spheres. Scaling multiplies by the same factors in the same
//! order, so every value compares exactly (tolerance 0).
use chrono_rs::hdf5::Error;
use chrono_rs::tdpf::bemio::{Array, BemioData};
use chrono_rs::tdpf::HeaveModel;

fn bytes(name: &str) -> Vec<u8> {
    let root = concat!(env!("CARGO_MANIFEST_DIR"), "/../data/fsi-tdpf/");
    std::fs::read(format!("{root}{name}/sphere.h5")).unwrap()
}

fn strided<const N: usize>(a: &Array<N>, stride: usize) -> Vec<f64> {
    let mut out: Vec<f64> = a.dims.iter().map(|&d| d as f64).collect();
    out.extend(a.values.iter().step_by(stride));
    out
}

#[test]
fn bemio_spheres_match_seastack() {
    let files = [bytes("sphere_5.0"), bytes("sphere_0.12")];
    let data: Vec<BemioData> = files
        .iter()
        .map(|b| BemioData::read(b, 1).unwrap())
        .collect();
    let mut lines = 0;
    for line in include_str!("tdpf-bemio.csv").lines() {
        let row: Vec<f64> = line.split(',').map(|x| x.parse().unwrap()).collect();
        let (d, field, n) = (&data[row[0] as usize], row[1] as usize, row[2] as usize);
        let b = &d.bodies[0];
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
            9 => strided(&b.excitation_mag, 1),
            10 => strided(&b.excitation_phase, 1),
            11 => b.excitation_irf_time.clone(),
            12 => strided(&b.excitation_irf, 7),
            _ => unreachable!(),
        };
        assert_eq!(actual.len(), n, "field {field}");
        assert_eq!(actual, row[3..], "field {field}");
        lines += 1;
    }
    assert_eq!(lines, 26);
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
