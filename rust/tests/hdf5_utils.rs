//! Replay rust/tests/hdf5-utils.csv: the real ChUtilsHDF5 functions on the BEMIO
//! sphere and on the three h5py files. Values are stored doubles or exact integer
//! and float32 conversions, so the comparison is exact (tolerance 0).
use chrono_rs::chrono_io::utils_hdf5::{read_double, read_matrix, read_vector, MatrixData, Quirks};
use chrono_rs::hdf5::{Error, File};

#[derive(Clone, Copy)]
enum Kind {
    Double,
    Vector,
    Matrix,
}

const SPHERE: [(Kind, &str); 8] = [
    (Kind::Double, "simulation_parameters/rho"),
    (Kind::Double, "simulation_parameters/g"),
    (Kind::Double, "body1/properties/disp_vol"),
    (Kind::Vector, "body1/properties/cg"),
    (
        Kind::Matrix,
        "body1/hydro_coeffs/linear_restoring_stiffness",
    ),
    (Kind::Matrix, "body1/hydro_coeffs/added_mass/inf_freq"),
    (Kind::Matrix, "simulation_parameters/w"),
    (Kind::Vector, "simulation_parameters/missing"),
];

const H5PY: [(Kind, &str); 10] = [
    (Kind::Double, "mat/one"),
    (Kind::Double, "mat/one_f32"),
    (Kind::Double, "num/scalar"),
    (Kind::Double, "num/f64be"),
    (Kind::Double, "chunk/gz_only"),
    (Kind::Matrix, "mat/m23be"),
    (Kind::Matrix, "mat/m32i"),
    (Kind::Vector, "mat/m32i"),
    (Kind::Matrix, "mat/pair"),
    (Kind::Vector, "mat/missing"),
];

pub fn sphere_bytes() -> Vec<u8> {
    let path = concat!(
        env!("CARGO_MANIFEST_DIR"),
        "/../data/fsi-tdpf/sphere_5.0/sphere.h5"
    );
    std::fs::read(path).unwrap()
}

fn read(f: &File, kind: Kind, name: &str, quirks: Quirks) -> Result<MatrixData, Error> {
    match kind {
        Kind::Double => read_double(f, name, quirks).map(|v| MatrixData {
            rows: 1,
            columns: 1,
            values: vec![v],
        }),
        Kind::Vector => read_vector(f, name, quirks).map(|v| MatrixData {
            rows: v.len(),
            columns: 1,
            values: v,
        }),
        Kind::Matrix => read_matrix(f, name, quirks),
    }
}

#[test]
fn chutils_hdf5_matches_cpp() {
    let files = [
        sphere_bytes(),
        include_bytes!("hdf5-h5py-earliest.h5").to_vec(),
        include_bytes!("hdf5-h5py-v108.h5").to_vec(),
        include_bytes!("hdf5-h5py-v110.h5").to_vec(),
    ];
    let files: Vec<File> = files.iter().map(|b| File::parse(b).unwrap()).collect();
    let mut count = 0;
    for line in include_str!("hdf5-utils.csv").lines() {
        let row: Vec<f64> = line.split(',').map(|x| x.parse().unwrap()).collect();
        let (file, case) = (row[0] as usize, row[1] as usize);
        let (kind, name) = if file == 0 { SPHERE[case] } else { H5PY[case] };
        // Inputs with defined C++ behaviour read the same in both modes.
        for quirks in [Quirks::default(), Quirks { compiled: true }] {
            match read(&files[file], kind, name, quirks) {
                Ok(m) => {
                    assert_eq!(row[2], 1., "{name}");
                    assert_eq!(
                        [m.rows as f64, m.columns as f64],
                        [row[3], row[4]],
                        "{name}"
                    );
                    assert_eq!(m.values, row[5..], "{name}");
                }
                Err(_) => assert_eq!(row[2], 0., "{name}"),
            }
        }
        count += 1;
    }
    assert_eq!(count, 38);
}

#[test]
fn undefined_cpp_inputs_are_documented_or_compiled() {
    let f = File::parse(include_bytes!("hdf5-h5py-v110.h5")).unwrap();
    let compiled = Quirks { compiled: true };
    // Rank 1: a vector or a one-column matrix; compiled, the size is read as zero.
    let ints: Vec<f64> = (-6..6).map(f64::from).collect();
    assert_eq!(
        read_vector(&f, "num/i16be", Quirks::default()).unwrap(),
        ints
    );
    assert_eq!(
        read_vector(&f, "num/i16be", compiled).unwrap(),
        Vec::<f64>::new()
    );
    let m = read_matrix(&f, "num/i16be", Quirks::default()).unwrap();
    assert_eq!((m.rows, m.columns, m.values), (12, 1, ints));
    let m = read_matrix(&f, "num/i16be", compiled).unwrap();
    assert_eq!((m.rows, m.columns, m.values.len()), (12, 0, 0));
    // Scalar: one element; compiled, both dimensions stay zero.
    assert_eq!(
        read_vector(&f, "num/scalar", Quirks::default()).unwrap(),
        [3.25]
    );
    assert_eq!(
        read_vector(&f, "num/scalar", compiled).unwrap(),
        Vec::<f64>::new()
    );
    // ReadDouble of two elements: refused, or the first one as compiled.
    assert!(read_double(&f, "mat/pair", Quirks::default()).is_err());
    assert_eq!(read_double(&f, "mat/pair", compiled).unwrap(), 1.5);
    // Rank 3 writes past dims[2] in C++ and is refused in both modes.
    for q in [Quirks::default(), compiled] {
        assert_eq!(
            read_vector(&f, "num/f64le", q).err(),
            Some(Error::Unsupported("ChUtilsHDF5 dataset of rank above 2"))
        );
        assert!(read_matrix(&f, "text/fixstr", q).is_err());
    }
}
