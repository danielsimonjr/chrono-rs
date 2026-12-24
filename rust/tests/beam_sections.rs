//! Chrono_core Euler cantilevers from src/tests/rust/beam-sections.sh.
use chrono_rs::{
    beam::{solve_sections, Beam, Error, Node, Section},
    math::Vec3,
};

fn near(a: Vec3, b: Vec3, tol: f64) {
    assert!((a - b).norm() <= tol, "{a:?} vs {b:?}");
}

#[test]
fn centered_compensated_and_rotated_cantilevers_match_chrono() {
    let mut rows = include_str!("beam-sections.csv").lines();
    for n in 3..=7 {
        for case in 0..3 {
            let row: Vec<f64> = rows
                .next()
                .unwrap()
                .split(',')
                .map(|x| x.parse().unwrap())
                .collect();
            assert_eq!(row.len(), 23 + 6 * (n + 1));
            assert_eq!(row[..2], [case as f64, n as f64]);
            let vector = |i: usize| Vec3::new(row[i], row[i + 1], row[i + 2]);
            let section = Section {
                centroid: [row[6], row[7]],
                shear_center: [row[8], row[9]],
                rotation: row[10],
            };
            let nodes: Vec<_> = (0..=n)
                .map(|j| Node {
                    position: Vec3::X * (0.4 * (j as f64 / n as f64)),
                    fixed: j == 0,
                    force: if j == n { vector(11) } else { Vec3::ZERO },
                    torque: if j == n { vector(14) } else { Vec3::ZERO },
                })
                .collect();
            let beams: Vec<_> = (0..n)
                .map(|a| Beam {
                    a,
                    b: a + 1,
                    up: Vec3::Y,
                    ea: row[2],
                    gj: row[3],
                    eiy: row[4],
                    eiz: row[5],
                })
                .collect();
            let solution = solve_sections(&nodes, &beams, &vec![section; n]).unwrap();
            assert_eq!(solution.displacements.len(), n + 1);
            assert_eq!(solution.reactions.len(), n + 1);
            for (j, d) in solution.displacements.iter().enumerate() {
                near(d.translation, vector(23 + 6 * j), 1e-12);
                near(d.rotation, vector(26 + 6 * j), 1e-12);
                if j > 0 {
                    assert_eq!(solution.reactions[j].force, Vec3::ZERO);
                    assert_eq!(solution.reactions[j].torque, Vec3::ZERO);
                }
            }
            let support = solution.reactions[0];
            // C++ recovers displacement by subtracting the reference position.
            // Roundoff is amplified by the roughly 1e9 N/m axial stiffness.
            near(support.force, vector(17), 1e-7);
            near(support.torque, vector(20), 3e-8);
            let Node {
                position,
                force,
                torque,
                ..
            } = nodes[n];
            near(support.force, -force, 2e-8);
            near(support.torque, -torque - position.cross(force), 2e-8);

            let tip = solution.displacements[n];
            assert_eq!(force.y, -2. * (n - 2) as f64);
            if case != 2 {
                let analytical = force.y * 0.4f64.powi(3) / (3. * beams[0].eiz);
                assert!((tip.translation.y - analytical).abs() < 1e-12);
                assert!(tip.rotation.x.abs() < 1e-12);
            } else {
                // Net torque about the shear center twists the beam.
                let [sy, sz] = section.shear_center;
                let twist = (torque.x - sy * force.z + sz * force.y) * 0.4 / beams[0].gj;
                assert!((tip.rotation.x - twist).abs() < 1e-12);
            }
        }
    }
    assert!(rows.next().is_none());
}

const BEAM: Beam = Beam {
    a: 0,
    b: 1,
    up: Vec3::Y,
    ea: 3000.,
    gj: 200.,
    eiy: 40.,
    eiz: 80.,
};
const SECTION: Section = Section {
    centroid: [0.02, -0.03],
    shear_center: [0.05, 0.08],
    rotation: 0.34,
};

#[test]
fn section_axes_follow_the_beam_and_clamp_loads_include_applied_forces() {
    let mut nodes = [
        Node {
            force: Vec3::new(1., -2., 4.),
            torque: Vec3::new(0., -3., 0.1),
            ..Node::default()
        },
        Node {
            position: Vec3::X,
            fixed: true,
            force: Vec3::Y,
            torque: Vec3::X,
        },
    ];
    let ref_solution = solve_sections(&nodes, &[BEAM], &[SECTION]).unwrap();
    let support = ref_solution.reactions[1];
    near(support.force, -nodes[0].force - nodes[1].force, 1e-12);
    near(
        support.torque,
        -nodes[0].torque - nodes[1].torque + Vec3::X.cross(nodes[0].force),
        1e-12,
    );

    let rotate = |v: Vec3| Vec3::new(v.z, v.x, v.y);
    for node in &mut nodes {
        node.position = rotate(node.position) + Vec3::new(1., -2., -4.);
        node.force = rotate(node.force);
        node.torque = rotate(node.torque);
    }
    let rotated = solve_sections(
        &nodes,
        &[Beam {
            up: rotate(BEAM.up),
            ..BEAM
        }],
        &[SECTION],
    )
    .unwrap();
    let d = ref_solution.displacements[0];
    near(
        rotated.displacements[0].translation,
        rotate(d.translation),
        1e-12,
    );
    near(rotated.displacements[0].rotation, rotate(d.rotation), 1e-12);
    near(rotated.reactions[1].force, rotate(support.force), 1e-12);
    near(rotated.reactions[1].torque, rotate(support.torque), 1e-12);
}

#[test]
fn invalid_offsets_are_rejected_even_with_two_clamps() {
    let mut nodes = [Node {
        fixed: true,
        ..Node::default()
    }; 2];
    nodes[1].position = Vec3::X;
    assert_eq!(
        solve_sections(&nodes, &[BEAM], &[]).unwrap_err(),
        Error::InvalidSectionCount
    );
    for section in [
        Section {
            centroid: [f64::NAN, 0.],
            ..SECTION
        },
        Section {
            shear_center: [0., f64::INFINITY],
            ..SECTION
        },
        Section {
            rotation: f64::INFINITY,
            ..SECTION
        },
        Section {
            centroid: [f64::MAX, 1.],
            ..SECTION
        },
    ] {
        assert_eq!(
            solve_sections(&nodes, &[BEAM], &[section]).unwrap_err(),
            Error::InvalidBeam(0)
        );
    }
}
