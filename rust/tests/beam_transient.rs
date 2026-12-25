//! Transient ChElementBeamEuler matrices and ChTimestepperNewmark, from
//! src/tests/rust/beam-transient.sh. Rotations are small world vectors.
use chrono_rs::{
    beam::{assemble_lumped, lumped_reactions, Beam, Error, Node, Section, SectionMass},
    math::Vec3,
    newmark::Newmark,
};

const ELEMENT: Beam = Beam {
    a: 0,
    b: 1,
    up: Vec3::Y,
    ea: 24000.,
    gj: 40.,
    eiy: 75.,
    eiz: 120.,
};
const MASS: SectionMass = SectionMass {
    mass_per_length: 3.,
    polar_inertia_per_length: 0.03,
    mass_center: [0.05, -0.06],
    transverse_inertia_per_length: None,
    artificial_inertia: SectionMass::ARTIFICIAL_INERTIA,
    quadratic_terms: true,
};

fn near(a: f64, b: f64, tolerance: f64) {
    assert!((a - b).abs() <= tolerance, "{a} vs {b}");
}

#[test]
fn pulsed_and_reversed_wrench_then_free_ringdown() {
    let mut csv = include_str!("beam-transient.csv").lines();
    for case in 0..3 {
        let tip = if case == 2 {
            Vec3::new(0.5, 1., 1.)
        } else {
            Vec3::X * 1.5
        };
        let nodes: Vec<_> = (0..4)
            .map(|i| Node {
                position: tip * (i as f64 / 3.),
                fixed: i == 0,
                ..Node::default()
            })
            .collect();
        let beams: Vec<_> = (0..3)
            .map(|a| Beam {
                a,
                b: a + 1,
                ..ELEMENT
            })
            .collect();
        let sections = [if case == 0 {
            Section::default()
        } else {
            Section {
                centroid: [0.02, -0.03],
                shear_center: [-0.025, 0.01],
                rotation: 0.35,
            }
        }; 3];
        let mut mass = MASS;
        if case == 0 {
            mass.mass_center = [0.; 2];
        } else if case == 2 {
            // ChBeamSectionRayleighAdvancedGeneric::SetMainInertiasInMassReference.
            let (s, c) = 0.42_f64.sin_cos();
            mass.transverse_inertia_per_length = Some([
                0.01 * c * c + 0.02 * s * s,
                0.02 * c * c + 0.01 * s * s,
                0.01 * s * c,
            ]);
            mass.artificial_inertia = 0.;
        }
        let (k, m) = assemble_lumped(&nodes, &beams, &sections, &[mass; 3]).unwrap();
        let beta = 0.0005;
        let mut sim = Newmark::new(k, m, 0.12, beta, 1. / 256.).unwrap();
        for step in 1..=64 {
            let row: Vec<f64> = csv
                .next()
                .unwrap()
                .split(',')
                .map(|s| s.parse().unwrap())
                .collect();
            assert_eq!(row.len(), 33);
            assert_eq!(row[..2], [case as f64, step as f64]);
            let mut load = [0.; 18];
            load[12..].copy_from_slice(&row[3..9]);
            sim.step(&load).unwrap();
            assert_eq!(sim.time(), row[2]);
            for (state, offset, tolerance) in [
                (sim.displacement(), 9, 1e-13),
                (sim.velocity(), 15, 2e-12),
                (sim.acceleration(), 21, 2e-10),
            ] {
                for i in 0..6 {
                    near(state[12 + i], row[offset + i], tolerance);
                }
            }
            let r = lumped_reactions(
                &nodes,
                &beams,
                &sections,
                sim.displacement(),
                sim.velocity(),
                beta,
            )
            .unwrap();
            assert_eq!(r.len(), 4);
            assert!(r[1..]
                .iter()
                .all(|v| v.force == Vec3::ZERO && v.torque == Vec3::ZERO));
            for (v, i) in [(r[0].force, 27), (r[0].torque, 30)] {
                near(
                    (v - Vec3::new(row[i], row[i + 1], row[i + 2])).norm(),
                    0.,
                    1e-11,
                );
            }
        }
    }
    assert!(csv.next().is_none());
}

#[test]
fn eccentric_mass_transports_translation_and_spin_to_each_end() {
    let nodes = [
        Node::default(),
        Node {
            position: Vec3::X * 2.,
            ..Node::default()
        },
    ];
    let (_, m) = assemble_lumped(&nodes, &[ELEMENT], &[Section::default()], &[MASS]).unwrap();
    let v = Vec3::new(0.5, -0.25, 1.25);
    let w = Vec3::new(-0.2, 1.5, -1.);
    let q = [v.x, v.y, v.z, w.x, w.y, w.z];
    let center_velocity = v + w.cross(Vec3::new(0., 0.05, -0.06));
    let energy = 3. * center_velocity.norm_squared()
        + 0.03 * w.x * w.x
        + 3. / 500. * (w.y * w.y + w.z * w.z);
    for i in 0..12 {
        for j in 0..12 {
            assert_eq!(m[i * 12 + j], m[j * 12 + i]);
            if i / 6 != j / 6 {
                assert_eq!(m[i * 12 + j], 0.);
            }
        }
    }
    for base in [0, 6] {
        let mut sum = 0.;
        for (i, x) in q.iter().enumerate() {
            for (j, y) in q.iter().enumerate() {
                sum += x * m[(base + i) * 12 + base + j] * y;
            }
        }
        near(sum, energy, 1e-14);
    }
}

#[test]
fn damped_reactions_at_second_end_and_validation() {
    let nodes = [
        Node::default(),
        Node {
            position: Vec3::X,
            fixed: true,
            force: Vec3::Y,
            ..Node::default()
        },
    ];
    let section = [Section::default()];
    let mut v = [0.; 6];
    v[0] = 2.;
    let r = lumped_reactions(&nodes, &[ELEMENT], &section, &[0.; 6], &v, 0.125).unwrap();
    assert_eq!(r[1].force, -Vec3::X * 6000. - Vec3::Y);
    for invalid in [
        SectionMass {
            mass_per_length: -1.,
            ..MASS
        },
        SectionMass {
            polar_inertia_per_length: 0.,
            ..MASS
        },
        SectionMass {
            mass_center: [f64::NAN, 0.],
            ..MASS
        },
        SectionMass {
            mass_center: [0., f64::MAX],
            ..MASS
        },
        SectionMass {
            transverse_inertia_per_length: Some([1., 4., 2.]),
            ..MASS
        },
        SectionMass {
            transverse_inertia_per_length: Some([1., 0., 0.]),
            ..MASS
        },
    ] {
        assert_eq!(
            assemble_lumped(&nodes, &[ELEMENT], &section, &[invalid]).unwrap_err(),
            Error::InvalidMassData
        );
    }
    assert!(assemble_lumped(&nodes, &[ELEMENT], &[], &[MASS]).is_err());
    assert!(assemble_lumped(&nodes, &[ELEMENT], &section, &[]).is_err());
    assert!(lumped_reactions(&nodes, &[ELEMENT], &section, &[], &v, 0.).is_err());
    assert!(lumped_reactions(&nodes, &[ELEMENT], &section, &v, &v, f64::NAN).is_err());
    assert!(lumped_reactions(&nodes, &[Beam { a: 50, ..ELEMENT }], &section, &v, &v, 0.).is_err());
}
