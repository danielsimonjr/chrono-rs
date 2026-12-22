use chrono_rs::{
    beam::timoshenko::{Damping, Element, Section},
    mbd_matrix::Matrix,
};
use std::array::from_fn;

fn input(row: &[f64]) -> Section {
    let matrix = |offset| {
        Matrix(from_fn(|i: usize| {
            from_fn(|j: usize| row[offset + 6 * i + j])
        }))
    };
    Section {
        stiffness: matrix(0),
        mass: matrix(36),
        rotation: row[72],
        centroid: row[73..75].try_into().unwrap(),
        shear_center: row[75..77].try_into().unwrap(),
        damping: Damping {
            coefficients: row[77..81].try_into().unwrap(),
            alpha: row[81],
            shear_factor: row[82],
        },
    }
}

#[test]
fn chrono_local_matrices_and_recovered_sections() {
    let csv = include_str!("tapered-fpm.csv");
    assert_eq!(csv.lines().count(), 3);
    for (trial, line) in csv.lines().enumerate() {
        let row = line
            .split(',')
            .map(|v| v.parse::<f64>().unwrap())
            .collect::<Vec<_>>();
        assert_eq!(row.len(), 1968);
        assert_eq!(trial as f64, row[0]);
        let element = Element::new(
            row[1],
            [input(&row[3..86]), input(&row[86..169])],
            row[2] as usize,
        )
        .unwrap();
        let local = row[169..181].try_into().unwrap();
        assert_eq!(element.length(), row[1]);
        assert_eq!(element.integration_points() as f64, row[2]);
        let operators = element.matrices().unwrap();
        let mut actual = Vec::new();
        for matrix in [operators.stiffness, operators.damping, operators.mass] {
            actual.extend_from_slice(matrix.0.as_flattened());
        }
        for eta in [-1., -0.625, 0., 0.375, 1.] {
            actual.push(eta);
            let station = element.station(eta, local).unwrap();
            for matrix in [station.stiffness, station.damping, station.mass] {
                actual.extend_from_slice(matrix.0.as_flattened());
            }
            for matrix in [station.shape, station.strain_shape] {
                actual.extend_from_slice(matrix.0.as_flattened());
            }
            actual.extend(station.displacement);
            actual.extend(station.strain);
            actual.extend(station.wrench);
        }
        assert_eq!(actual.len() + 181, row.len());
        for (i, (a, b)) in actual.into_iter().zip(row[181..].iter()).enumerate() {
            assert!((a - b).abs() < 1e-11, "case {trial} field {i}: {a} vs {b}");
        }
    }
}

fn uniform() -> Section {
    let diagonal = |d: [f64; 6]| Matrix(from_fn(|i| from_fn(|j| if i == j { d[i] } else { 0. })));
    Section {
        stiffness: diagonal([4000., 1200., 1050., 10., 15., 20.]),
        mass: diagonal([2., 2., 2., 0.065, 0.025, 0.04]),
        damping: Damping::default(),
        rotation: 0.,
        centroid: [0.; 2],
        shear_center: [0.; 2],
    }
}

#[test]
fn rigid_modes_and_shear_flexibility() {
    let element = Element::new(2., [uniform(); 2], 4).unwrap();
    let matrices = element.matrices().unwrap();
    let k = matrices.stiffness;
    // Rotation about local Z with transverse translation of the right end.
    let rigid = [0., 0., 0., 0., 0., 1., 0., 2., 0., 0., 0., 1.];
    assert!(k.apply(rigid).iter().all(|f| f.abs() < 1e-12));
    let station = element.station(0., rigid).unwrap();
    assert!((station.displacement[1] - 1.).abs() < 1e-14);
    assert!(station.strain.iter().all(|x| x.abs() < 1e-14));
    let l = element.length();
    let phi = 12. * 20. / (1200. * l * l);
    assert!((k.0[1][1] - 12. * 20. / (l * l * l * (1. + phi))).abs() < 1e-12);
    let tx = [1., 0., 0., 0., 0., 0., 1., 0., 0., 0., 0., 0.];
    let mv = matrices.mass.apply(tx);
    assert!((mv[0] + mv[6] - 4.).abs() < 1e-12);
    assert!((matrices.damping.0[0][0] - 0.002).abs() < 1e-14);
    assert_eq!(element.sections()[0].mass, uniform().mass);
}

#[test]
fn invalid_data() {
    let section = uniform();
    for length in [0., -1., f64::NAN, f64::INFINITY] {
        assert!(Element::new(length, [section; 2], 4).is_none());
    }
    for order in [0, 11] {
        assert!(Element::new(1., [section; 2], order).is_none());
    }
    let mut bad = section;
    bad.stiffness.0[4][3] = 0.5;
    assert!(Element::new(1., [section, bad], 4).is_none());
    bad = section;
    bad.mass.0[0][0] = 0.;
    assert!(Element::new(1., [bad, section], 4).is_none());
    bad = section;
    bad.damping.alpha = -0.25;
    assert!(Element::new(1., [bad, section], 4).is_none());
    bad = section;
    bad.centroid = [0.6, 1.];
    assert!(Element::new(1., [section, bad], 4).is_none());
    let beam = Element::new(1., [section; 2], 4).unwrap();
    assert!(beam.station(-1.01, [0.; 12]).is_none());
    assert!(beam.station(0., [f64::INFINITY; 12]).is_none());
}
