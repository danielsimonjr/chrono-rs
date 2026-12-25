//! ChElementBeamEuler under prescribed rigid spin-up. See beam-spin.sh.
use chrono_rs::{
    beam::{assemble_lumped, Beam, Node, Reaction, Section, SectionMass},
    kinematics::MovingFrame,
    math::{Frame, Quat, Vec3},
    modal,
};

fn properties(id: usize) -> SectionMass {
    let (s, c) = 0.42_f64.sin_cos();
    SectionMass {
        mass_per_length: 3.,
        polar_inertia_per_length: 0.03,
        mass_center: if id == 0 { [0., 0.] } else { [0.05, -0.06] },
        transverse_inertia_per_length: (id == 2).then_some([
            0.01 * c * c + 0.02 * s * s,
            0.02 * c * c + 0.01 * s * s,
            0.01 * s * c,
        ]),
        artificial_inertia: if id == 2 { 0. } else { 1. / 500. },
        quadratic_terms: true,
    }
}

fn parse(line: &str, n: usize) -> Vec<f64> {
    let row: Vec<_> = line.split(',').map(|s| s.parse().unwrap()).collect();
    assert_eq!(row.len(), n);
    row
}

fn triple(row: &[f64], i: usize) -> Vec3 {
    Vec3::new(row[i], row[i + 1], row[i + 2])
}

fn wrench(r: Reaction) -> [f64; 6] {
    [
        r.force.x, r.force.y, r.force.z, r.torque.x, r.torque.y, r.torque.z,
    ]
}

fn near(a: f64, b: f64, tol: f64) {
    assert!((a - b).abs() <= tol, "{a} vs {b}");
}

#[test]
fn original_mass_tangents_wrenches_and_clamped_frequencies() {
    let mut rows = include_str!("beam-inertia.csv").lines();
    for id in 0..3 {
        let nodes = [
            Node {
                fixed: true,
                ..Node::default()
            },
            Node {
                position: Vec3::X * 1.5,
                ..Node::default()
            },
        ];
        let beam = Beam {
            a: 0,
            b: 1,
            up: Vec3::Y,
            ea: 24000.,
            gj: 40.,
            eiy: 75.,
            eiz: 120.,
        };
        let section = if id == 0 {
            Section::default()
        } else {
            Section {
                centroid: [0.02, -0.03],
                shear_center: [-0.025, 0.01],
                rotation: 0.35,
            }
        };
        let mass = properties(id);
        let (k, m) = assemble_lumped(&nodes, &[beam], &[section], &[mass]).unwrap();
        let frequencies = modal::modes(&k, &m, 6).unwrap();
        for step in [0, 32, 64] {
            let r = parse(rows.next().unwrap(), 137);
            assert_eq!(r[..2], [id as f64, step as f64]);
            let response = mass
                .inertia(triple(&r, 2), triple(&r, 5), triple(&r, 8))
                .unwrap();
            let mut values = wrench(response.quadratic).to_vec();
            values.extend(wrench(response.total));
            for matrix in [response.mass, response.damping, response.stiffness] {
                values.extend(matrix.into_iter().flatten());
            }
            for (&actual, &expected) in values.iter().zip(&r[11..131]) {
                near(actual, expected, 1e-13);
            }
            for (mode, &expected) in frequencies.iter().zip(&r[131..]) {
                near(mode.frequency, expected, 1e-11);
            }
        }
    }
    assert_eq!(rows.next(), None);
}

#[test]
fn root_work_matches_mechanical_energy_change() {
    let mut rows = include_str!("beam-spin.csv").lines();
    for id in 0..3 {
        let mut work = 0.;
        let mut energy_change = 0.;
        for i in 0..=64 {
            let row = parse(rows.next().unwrap(), 31);
            assert_eq!(row[..3], [id as f64, i as f64, i as f64 / 128.]);
            let root = MovingFrame {
                frame: Frame::new(triple(&row, 3), Quat::new(row[6], row[7], row[8], row[9])),
                velocity: triple(&row, 10),
                angular_velocity: triple(&row, 13),
                acceleration: triple(&row, 16),
                angular_acceleration: triple(&row, 19),
            };
            let load = properties(id)
                .lumped_support(1.5, root, Vec3::Z * (-9.81))
                .unwrap();
            for (actual, &expected) in wrench(load.reaction).into_iter().zip(&row[22..28]) {
                near(actual, expected, 1e-11);
            }
            near(load.power, row[28], 1e-11);
            near(load.kinetic_energy, row[29], 1e-12);
            near(load.potential_energy, row[30], 1e-12);
            // Composite Simpson integration over 64 intervals of 1/128 s.
            let weight = match i {
                0 | 64 => 1,
                _ if i % 2 == 0 => 2,
                _ => 4,
            };
            work += f64::from(weight) * load.power / 384.;
            if i == 0 {
                energy_change -= load.kinetic_energy + load.potential_energy;
            }
            if i == 64 {
                energy_change += load.kinetic_energy + load.potential_energy;
            }
        }
        near(work, energy_change, 2e-7);
    }
    assert_eq!(rows.next(), None);
}

#[test]
fn stationary_eccentric_support_and_invalid_sections() {
    let mut mass = properties(2);
    let root = MovingFrame::default();
    let result = mass.lumped_support(2., root, Vec3::Z * (-10.)).unwrap();
    for (actual, expected) in wrench(result.reaction)
        .into_iter()
        .zip([0., 0., 60., 3., -60., 0.])
    {
        near(actual, expected, 1e-14);
    }
    assert_eq!(result.power, 0.);
    assert!(mass.lumped_support(0., root, Vec3::ZERO).is_err());
    assert!(mass
        .lumped_support(1., root, Vec3::X * f64::INFINITY)
        .is_err());
    assert!(mass
        .inertia(Vec3::X * f64::MAX, Vec3::ZERO, Vec3::ZERO)
        .is_err());
    let mut bad = root;
    bad.frame.rotation = Quat::new(0., 0., 0., 0.);
    assert!(mass.lumped_support(1., bad, Vec3::ZERO).is_err());
    mass.polar_inertia_per_length = 1.;
    assert!(mass.inertia(Vec3::ZERO, Vec3::ZERO, Vec3::ZERO).is_err());
}
