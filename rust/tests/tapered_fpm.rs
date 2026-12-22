use chrono_rs::{
    beam::timoshenko::{Binding, Damping, Element, Lumping, MassReference, Section},
    kinematics::MovingFrame,
    math::{Frame, Quat, Vec3},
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

#[test]
fn chrono_lumped_and_geometric_matrices() {
    let data = include_str!("tapered-lumped.csv");
    assert_eq!(data.lines().count(), 3);
    for (base, trial) in include_str!("tapered-fpm.csv").lines().zip(data.lines()) {
        let parse = |line: &str| {
            line.split(',')
                .map(|x| x.parse::<f64>().unwrap())
                .collect::<Vec<_>>()
        };
        let row = parse(base);
        let v = parse(trial);
        assert_eq!(v.len(), 573);
        assert_eq!(row[0], v[0]);
        let mut sections = [input(&row[3..86]), input(&row[86..169])];
        let mut options = [Lumping::default(); 2];
        let check = |a: &[f64], start: usize, scale: f64| {
            for (i, x) in a.iter().enumerate() {
                let expected = v[start + i] * scale;
                assert!(
                    (x - expected).abs() < 1e-11,
                    "case {} field {}: {x} vs {expected}",
                    row[0],
                    start + i
                );
            }
        };
        for i in 0..2 {
            let offset = 1 + 52 * i;
            let p = &v[offset..];
            let r = MassReference {
                mass_per_length: p[0],
                moments: [p[1], p[2], p[3]],
                rotation: p[4],
                first_moments: [p[5], p[6]],
                center: [p[7], p[8]],
            };
            let m = r.matrix().unwrap();
            check(m.0.as_flattened(), offset + 10, 1.);
            let recovered = MassReference::recover(m, r.center).unwrap();
            check(&recovered.moments, offset + 46, 1.);
            check(&[recovered.rotation], offset + 49, 1.);
            check(&recovered.first_moments, offset + 50, 1.);
            check(
                recovered.matrix().unwrap().0.as_flattened(),
                offset + 10,
                1.,
            );
            sections[i].mass = m;
            options[i] = Lumping {
                center: r.center,
                artificial_inertia: p[9],
            };
        }
        let e = Element::new(row[1], sections, row[2] as usize).unwrap();
        let ops = e.lumped_matrices(options).unwrap();
        assert_eq!(ops.stiffness, e.matrices().unwrap().stiffness);
        check(e.average_stiffness().unwrap().0.as_flattened(), 105, 1.);
        check(e.geometric_stiffness().unwrap().0.as_flattened(), 141, 1.);
        check(ops.damping.0.as_flattened(), 285, 1.);
        check(ops.mass.0.as_flattened(), 429, 0.5 * row[1]);
    }
}

#[test]
fn checked_mass_reference_and_lumping() {
    let law = uniform().mass;
    let mass = MassReference::recover(law, [0.; 2]).unwrap();
    assert_eq!(mass.matrix(), Some(law));
    assert!(MassReference::recover(law, [f64::NAN, 0.]).is_none());
    for bad in [
        MassReference {
            rotation: f64::INFINITY,
            ..mass
        },
        MassReference {
            moments: [1., 1., 2.],
            ..mass
        },
        MassReference {
            mass_per_length: -1.,
            ..mass
        },
        MassReference {
            first_moments: [3., 0.],
            ..mass
        },
    ] {
        assert!(bad.matrix().is_none());
    }
    let element = Element::new(2., [uniform(); 2], 4).unwrap();
    for factor in [-1., f64::NAN, f64::INFINITY] {
        assert!(element
            .lumped_matrices(
                [Lumping {
                    artificial_inertia: factor,
                    ..Default::default()
                }; 2]
            )
            .is_none());
    }
    let lumped = element.lumped_matrices([Lumping::default(); 2]).unwrap();
    assert_eq!(lumped.mass.0[0][0], 2.);
    assert_eq!(lumped.mass.0[4][4], 0.025 + 2. / 500.);
}

fn vec3(x: &[f64]) -> Vec3 {
    Vec3::new(x[0], x[1], x[2])
}
fn orientation(x: &[f64]) -> Quat {
    Quat::new(x[0], x[1], x[2], x[3])
}
fn frame(x: &[f64]) -> Frame {
    Frame {
        position: vec3(x),
        rotation: orientation(&x[3..]),
    }
}
fn moving(x: &[f64]) -> MovingFrame {
    MovingFrame {
        frame: frame(x),
        velocity: vec3(&x[7..]),
        angular_velocity: vec3(&x[10..]),
        acceleration: vec3(&x[13..]),
        angular_acceleration: vec3(&x[16..]),
    }
}

#[test]
fn moving_frames_match_chrono() {
    let csv = include_str!("tapered-frames.csv");
    let parse = |s: &str| {
        s.split(',')
            .map(|x| x.parse::<f64>().unwrap())
            .collect::<Vec<_>>()
    };
    let base = include_str!("tapered-fpm.csv")
        .lines()
        .map(parse)
        .collect::<Vec<_>>();
    let lumped = include_str!("tapered-lumped.csv")
        .lines()
        .map(parse)
        .collect::<Vec<_>>();
    assert_eq!(csv.lines().count(), 8);
    for (trial, line) in csv.lines().enumerate() {
        let v = parse(line);
        assert_eq!(v.len(), 125);
        let id = v[0] as usize;
        let row = &base[id];
        let mut sections = [input(&row[3..86]), input(&row[86..169])];
        let mut binding = Binding {
            offsets: [orientation(&v[17..]), orientation(&v[21..])],
            corotate: v[2] == 1.,
            lumped_mass: v[1] == 1.,
            ..Binding::default()
        };
        if binding.lumped_mass {
            for (i, end) in sections.iter_mut().enumerate() {
                let p = &lumped[id][1 + 52 * i..];
                end.mass = Matrix(from_fn(|r| from_fn(|c| p[10 + 6 * r + c])));
                binding.inertia[i] = Lumping {
                    center: [p[7], p[8]],
                    artificial_inertia: p[9],
                };
            }
        }
        let element = Element::new(row[1], sections, row[2] as usize).unwrap();
        let beam = element
            .bind([frame(&v[3..]), frame(&v[10..])], binding)
            .unwrap();
        let out = beam.response([moving(&v[25..]), moving(&v[44..])]).unwrap();
        let mut actual = Vec::new();
        for q in [beam.reference_rotation(), out.rotation] {
            actual.extend([q.w, q.x, q.y, q.z]);
        }
        actual.extend(out.displacement);
        actual.extend(out.velocity);
        actual.extend(out.acceleration);
        for load in out.internal {
            for d in [load.force, load.torque] {
                actual.extend([d.x, d.y, d.z]);
            }
        }
        actual.extend(element.station(0.25, out.displacement).unwrap().wrench);
        assert_eq!(actual.len(), 62);
        for (i, (x, y)) in actual.iter().zip(&v[63..]).enumerate() {
            assert!(
                (x - y).abs() < 1e-10,
                "case {trial} column {}: {x} vs {y}",
                i + 63
            );
        }
    }
}

#[test]
fn rigid_motion_and_axial_force() {
    let e = Element::new(2., [uniform(); 2], 4).unwrap();
    let rest = [Frame::IDENTITY, Frame::new(2. * Vec3::X, Quat::IDENTITY)];
    let beam = e.bind(rest, Binding::default()).unwrap();
    let q = orientation(&[0.8, 0., 0., 0.6]);
    let mut states = rest.map(|r| MovingFrame::from(Frame::new(q.rotate(r.position), q)));
    let still = beam.response(states).unwrap();
    assert!(still.displacement.iter().all(|x| x.abs() < 1e-14));
    states[1].frame.position = 1.125 * states[1].frame.position;
    let pulled = beam.response(states).unwrap();
    assert!((pulled.tension - 500.).abs() < 1e-10);
    assert!((pulled.internal[0].force - q.rotate(500. * Vec3::X)).norm() < 1e-10);
    let mut invalid = states;
    invalid[0].frame.rotation.w = 0.;
    assert!(beam.response(invalid).is_none());
    assert!(beam.response([states[0]; 2]).is_none());
    assert!(e.bind([rest[0]; 2], Binding::default()).is_none());
    assert!(e
        .bind(states.map(|n| n.frame), Binding::default())
        .is_none());
}
