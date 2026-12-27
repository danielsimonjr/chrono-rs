//! A ChMesh of 2 x 2 ChElementShellANCF_3423 with a ChContactSurfaceNodeCloud falling on the box of a fixed ChBody in
//! a ChSystemSMC with Bullet collision, stepped by ChTimestepperEulerImplicitLinearized with ChSolverSparseLU
//! (src/tests/rust/fea-mesh-contact.sh), replayed by the mixed mesh of `fea::step` with its contact surfaces.
//!
//! The contact counts of all 100 steps are exact. Tolerances, with the largest errors over the 100 steps in brackets:
//! positions and slopes 5e-14 m (5.8e-15), velocities and slope rates 1e-11 m/s (2.1e-12), witness points 2e-14 m
//! (3.6e-15), normals 2e-15 (2.3e-16), distances 1e-16 m (0), contact forces on the box 1e-12 N (1.2e-13) and its
//! resultant force and torque 2e-12 N and N m (2.5e-13).
use chrono_rs::{
    ancf_core::{ContactMaterial, ContactSettings},
    fea::step::{Element, Mesh},
    physics::{HertzMaterial, Material, Smc},
    shell_ancf,
};

#[path = "common/csv.rs"]
mod csv;

const FIXTURE: &str = include_str!("fea-mesh-contact.csv");
const FREE_FIXTURE: &str = include_str!("fea-mesh-contact-free.csv");
const POSITION_TOL: f64 = 5e-14;
const VELOCITY_TOL: f64 = 1e-11;
const POINT_TOL: f64 = 2e-14;
const NORMAL_TOL: f64 = 2e-15;
const DISTANCE_TOL: f64 = 1e-16;
const FORCE_TOL: f64 = 1e-12;
const RESULTANT_TOL: f64 = 2e-12;
/// Position (m), and velocity (m/s and rad/s) of the free box.
const BOX_TOL: [f64; 2] = [5e-15, 2e-13];

fn material() -> ContactMaterial {
    ContactMaterial {
        material: Material {
            friction: Some(0.3),
            restitution: Some(0.8),
            ..Material::default()
        },
        hertz: HertzMaterial {
            young: 2e5,
            poisson: 0.3,
        },
        ..ContactMaterial::default()
    }
}

/// The mesh of the fixture from its initial-state records, the box on node 9 and the node cloud 0.
fn build(rows: &[Vec<f64>]) -> Mesh {
    build_with(rows, Some(true))
}

/// The mesh with contact turned on when `contact` is set, and the node cloud when it is true.
fn build_with(rows: &[Vec<f64>], contact: Option<bool>) -> Mesh {
    build_box(rows, contact, false)
}

/// The mesh of [`build_with`]; with `free` the box is the free body of `fea-mesh-contact.sh --free`.
fn build_box(rows: &[Vec<f64>], contact: Option<bool>, free: bool) -> Mesh {
    let layer = shell_ancf::Layer {
        thickness: 0.01,
        angle: 0.,
        material: shell_ancf::Material::isotropic(500., 2e6, 0.3).unwrap(),
    };
    let mut mesh = Mesh::new_mixed([0., 0., -9.81]).unwrap();
    mesh.set_compiled_quirks(true);
    for row in rows.iter().filter(|r| r[0] == 1.) {
        mesh.add_node(&row[2..8], &row[8..14], false).unwrap();
    }
    for i in 0..2 {
        for j in 0..2 {
            let ids = [
                3 * i + j,
                3 * (i + 1) + j,
                3 * (i + 1) + j + 1,
                3 * i + j + 1,
            ];
            let reference: [f64; 24] = mesh.gather(&ids).unwrap().try_into().unwrap();
            let shell = shell_ancf::Element::new(&reference, 0.1, 0.1, &[layer], 0.01).unwrap();
            mesh.add_element(&ids, Element::ShellAncf(Box::new(shell)))
                .unwrap();
        }
    }
    let body = if free {
        let body = mesh
            .add_rotation_node(
                [0., 0., -0.05],
                [1., 0., 0., 0.],
                [0., 0., 0.3],
                [0.4, -0.3, 0.2],
                false,
            )
            .unwrap();
        let inertia = [[0.8417, 0., 0.], [0., 0.8417, 0.], [0., 0., 1.6667]];
        mesh.set_node_mass(body, 10., inertia).unwrap();
        body
    } else {
        let body = mesh
            .add_rotation_node([0., 0., -0.05], [1., 0., 0., 0.], [0.; 3], [0.; 3], true)
            .unwrap();
        mesh.set_node_mass(body, 10., [[1., 0., 0.], [0., 1., 0.], [0., 0., 1.]])
            .unwrap();
        body
    };
    let Some(cloud) = contact else {
        return mesh;
    };
    mesh.set_contact(ContactSettings {
        smc: Smc::default(),
        envelope: 0.,
        margin: 0.01,
    })
    .unwrap();
    mesh.add_contact_box(body, [1., 1., 0.1], material())
        .unwrap();
    if cloud {
        mesh.add_node_cloud(&(0..9).collect::<Vec<_>>(), 0.005, material())
            .unwrap();
    }
    mesh
}

fn close(got: &[f64], want: &[f64], tol: f64, what: &str) -> f64 {
    assert_eq!(got.len(), want.len(), "{what}");
    let e = got
        .iter()
        .zip(want)
        .map(|(a, b)| (a - b).abs())
        .fold(0., f64::max);
    assert!(e <= tol, "{what}: {got:?} vs {want:?}");
    e
}

#[test]
fn the_node_cloud_replays_the_falling_shell() {
    let rows = csv::rows(FIXTURE);
    let mut mesh = build(&rows);
    let mut largest = [0f64; 7];
    for step in 1..=100 {
        mesh.step_chrono_implicit(1e-3).unwrap();
        let record = rows
            .iter()
            .find(|r| r[0] == 2. && r[1] == step as f64)
            .unwrap();
        let expected: Vec<&Vec<f64>> = rows
            .iter()
            .filter(|r| r[0] == 3. && r[1] == step as f64)
            .collect();
        assert_eq!(record[3] as usize, expected.len(), "step {step}");
        assert_eq!(mesh.contacts().len(), expected.len(), "step {step}");
        for (n, chunk) in record[4..112].chunks(12).enumerate() {
            let (x, v) = mesh.node(n).unwrap();
            let what = format!("step {step} node {n}");
            largest[0] = largest[0].max(close(x, &chunk[..6], POSITION_TOL, &what));
            largest[1] = largest[1].max(close(v, &chunk[6..], VELOCITY_TOL, &what));
        }
        for e in &expected {
            let found: Vec<_> = mesh
                .contacts()
                .iter()
                .filter(|c| c.node == e[2] as usize)
                .collect();
            assert_eq!(found.len(), 1, "step {step} node {}", e[2]);
            let c = found[0];
            assert_eq!((c.cloud, c.contact_box), (0, 0));
            let what = format!("step {step} contact of node {}", c.node);
            let points: Vec<f64> = c
                .point_surface
                .iter()
                .chain(&c.point_box)
                .copied()
                .collect();
            largest[2] = largest[2].max(close(&points, &e[3..9], POINT_TOL, &what));
            largest[3] = largest[3].max(close(&c.normal, &e[9..12], NORMAL_TOL, &what));
            largest[4] = largest[4].max(close(
                &[c.distance, c.effective_radius],
                &e[12..14],
                DISTANCE_TOL,
                &what,
            ));
            largest[5] = largest[5].max(close(&c.force, &e[14..17], FORCE_TOL, &what));
        }
        let (f, t) = mesh.contact_force(9).unwrap();
        let resultant: Vec<f64> = f.iter().chain(&t).copied().collect();
        largest[6] = largest[6].max(close(
            &resultant,
            &record[112..118],
            RESULTANT_TOL,
            &format!("step {step} box"),
        ));
    }
    println!("largest errors {largest:?}");
}

/// The box on a free body (`fea-mesh-contact.sh --free`, rising at 0.3 m/s and turning) meets the falling shell: it
/// receives the opposite force of each node and its torque about the body, and moves by them. Largest errors: 5.8e-15 m
/// and 2.1e-12 m/s on the nodes, 6.9e-14 on the resultant, 7.4e-16 m and 3.1e-14 m/s on the box.
#[test]
fn a_free_box_takes_the_opposite_force_and_torque() {
    let rows = csv::rows(FREE_FIXTURE);
    let mut mesh = build_box(&rows, Some(true), true);
    let mut largest = [0f64; 5];
    let mut touched = 0;
    for step in 1..=100 {
        mesh.step_chrono_implicit(1e-3).unwrap();
        let record = rows
            .iter()
            .find(|r| r[0] == 2. && r[1] == step as f64)
            .unwrap();
        assert_eq!(record.len(), 131);
        assert_eq!(mesh.contacts().len(), record[3] as usize, "step {step}");
        touched += mesh.contacts().len();
        for (n, chunk) in record[4..112].chunks(12).enumerate() {
            let (x, v) = mesh.node(n).unwrap();
            let what = format!("step {step} node {n}");
            largest[0] = largest[0].max(close(x, &chunk[..6], POSITION_TOL, &what));
            largest[1] = largest[1].max(close(v, &chunk[6..], VELOCITY_TOL, &what));
        }
        let (f, t) = mesh.contact_force(9).unwrap();
        let resultant: Vec<f64> = f.iter().chain(&t).copied().collect();
        let what = format!("step {step} box");
        largest[2] = largest[2].max(close(&resultant, &record[112..118], RESULTANT_TOL, &what));
        let (x, v) = mesh.node(9).unwrap();
        largest[3] = largest[3].max(close(x, &record[118..125], BOX_TOL[0], &what));
        largest[4] = largest[4].max(close(v, &record[125..131], BOX_TOL[1], &what));
    }
    assert!(touched > 100, "{touched} contacts");
    println!("largest errors {largest:?}");
}

/// Invalid settings, surfaces and boxes are refused with the mesh unchanged, and a mesh without contact steps as
/// before.
#[test]
fn contact_input_is_checked() {
    let rows = csv::rows(FIXTURE);
    let mut bare = Mesh::new_mixed([0., 0., -9.81]).unwrap();
    bare.set_compiled_quirks(true);
    assert!(bare.add_node_cloud(&[0], 0.005, material()).is_err());
    assert!(bare.contacts().is_empty());
    let mut mesh = build(&rows);
    let settings = mesh.contact_settings().unwrap();
    for bad in [
        ContactSettings {
            envelope: -1e-3,
            ..settings
        },
        ContactSettings {
            margin: f64::NAN,
            ..settings
        },
        ContactSettings {
            envelope: 1e39,
            ..settings
        },
        ContactSettings {
            smc: Smc {
                slip_threshold: 0.,
                ..Smc::default()
            },
            ..settings
        },
    ] {
        assert!(mesh.set_contact(bad).is_err());
        assert_eq!(mesh.contact_settings(), Some(settings));
    }
    let mut wrong = material();
    wrong.hertz.poisson = 0.5;
    let mut sticky = material();
    sticky.material.restitution = Some(1.5);
    for (ids, radius, m) in [
        (vec![], 0.005, material()),
        (vec![0, 0], 0.005, material()),
        (vec![10], 0.005, material()),
        (vec![0], 0., material()),
        (vec![0], f64::INFINITY, material()),
        (vec![0], 0.005, wrong),
        (vec![0], 0.005, sticky),
    ] {
        assert!(
            mesh.add_node_cloud(&ids, radius, m).is_err(),
            "{ids:?} {radius}"
        );
    }
    for (node, lengths) in [
        (0, [1.; 3]),
        (10, [1.; 3]),
        (9, [0., 1., 1.]),
        (9, [1., -1., 1.]),
        (9, [1., 1., f64::NAN]),
    ] {
        assert!(mesh.add_contact_box(node, lengths, material()).is_err());
    }
    assert!(mesh.add_contact_box(9, [1.; 3], wrong).is_err());
    assert!(mesh.contact_force(0).is_none() && mesh.contact_force(10).is_none());
    // The refusals left one box and one cloud: the replay still holds.
    let mut reference = build(&rows);
    for _ in 0..12 {
        mesh.step_chrono_implicit(1e-3).unwrap();
        reference.step_chrono_implicit(1e-3).unwrap();
    }
    assert_eq!(mesh.contacts(), reference.contacts());
    assert_eq!(mesh.contacts().len(), 3);
    // New settings keep the shapes and clear the history.
    mesh.set_contact(settings).unwrap();
    mesh.step_chrono_implicit(1e-3).unwrap();
    assert_eq!(mesh.contacts().len(), 3);
}

/// A failed step keeps the contact history and reports.
#[test]
fn a_failed_step_keeps_the_contacts() {
    let rows = csv::rows(FIXTURE);
    let mut mesh = build(&rows);
    for _ in 0..12 {
        mesh.step_chrono_implicit(1e-3).unwrap();
    }
    let before = mesh.contacts().to_vec();
    let state = mesh.node(6).unwrap().0.to_vec();
    assert!(mesh.step_chrono_implicit(f64::NAN).is_err());
    assert!(mesh.step_chrono_implicit(-1e-3).is_err());
    assert_eq!(mesh.contacts(), &before[..]);
    assert_eq!(mesh.node(6).unwrap().0, &state[..]);
}

/// With a box and no surface nothing touches: the shell falls through the box exactly as in a mesh without
/// contact, and the box feels no force.
#[test]
fn without_a_surface_nothing_touches() {
    let rows = csv::rows(FIXTURE);
    let mut boxed = build_with(&rows, Some(false));
    let mut plain = build_with(&rows, None);
    for _ in 0..30 {
        boxed.step_chrono_implicit(1e-3).unwrap();
        plain.step_chrono_implicit(1e-3).unwrap();
        assert!(boxed.contacts().is_empty());
        assert_eq!(boxed.contact_force(9), Some(([0.; 3], [0.; 3])));
    }
    for n in 0..9 {
        assert_eq!(boxed.node(n), plain.node(n));
    }
    assert!(plain.contact_force(9) == Some(([0.; 3], [0.; 3])));
}
