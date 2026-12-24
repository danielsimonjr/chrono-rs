//! Explicit Hooke contact forces in an implicit XYZ mesh step.
use chrono_rs::{
    fea::{Mesh, TriangleContact},
    math::Vec3,
    physics::SmcMaterial,
};

const DT: f64 = 0.125;
const MATERIAL: SmcMaterial = SmcMaterial {
    kn: 128.,
    kt: 16.,
    gn: 8.,
    gt: 4.,
    adhesion: 2.,
    adhesion_dmt: 0.,
};
const POINTS: [Vec3; 6] = [
    Vec3::ZERO,
    Vec3::X,
    Vec3::Y,
    Vec3::new(0., 0., 0.125),
    Vec3::new(2., 0., 0.125),
    Vec3::new(0., 1., 0.125),
];
const HIT: TriangleContact = TriangleContact {
    first: [0, 1, 2],
    second: [3, 4, 5],
    point_a: Vec3::new(0.5, 0.25, 3. / 32.),
    point_b: Vec3::new(0.5, 0.25, 1. / 32.),
    normal: Vec3::Z,
    distance: -1. / 16.,
    friction: 1.,
};
// Signed interpolation weights for the two different triangle shapes.
const WEIGHTS: [f64; 6] = [-0.25, -0.5, -0.25, 0.5, 0.25, 0.25];

fn close(actual: Vec3, expected: Vec3) {
    assert!(
        (actual - expected).norm() < 1e-11,
        "{actual:?} vs {expected:?}"
    );
}

fn sliding() -> Mesh {
    let mut mesh = Mesh::new(-Vec3::Y * 2.);
    for (i, p) in POINTS.into_iter().enumerate() {
        mesh.add_node_with_mass(p, false, (i + 1) as f64).unwrap();
        if i >= 3 {
            mesh.set_velocity(i, Vec3::new(0.75, 1., -0.5)).unwrap();
        }
    }
    mesh.set_load(0, -Vec3::Z * 2.).unwrap();
    mesh.set_load(4, Vec3::X * 5.).unwrap();
    mesh
}

fn check_step(before: &Mesh, after: &Mesh, contact: [Vec3; 6]) {
    assert_eq!(after.time(), before.time() + DT);
    for (i, force) in contact.into_iter().enumerate() {
        let old = before.node(i).unwrap();
        let next = after.node(i).unwrap();
        assert_eq!(
            (next.load, next.mass, next.fixed),
            (old.load, old.mass, old.fixed)
        );
        if old.fixed {
            assert_eq!((next.position, next.velocity), (old.position, old.velocity));
        } else {
            let total = force + old.load + before.gravity * old.mass;
            close((next.velocity - old.velocity) * old.mass, total * DT);
            close(next.position, old.position + next.velocity * DT);
        }
    }
}

#[test]
fn simultaneous_contacts_use_incoming_speeds_and_accumulate_without_changing_loads() {
    let mut mesh = sliding();
    let before = mesh.clone();
    let capped = TriangleContact {
        point_a: Vec3::new(0.25, 0.5, HIT.point_a.z),
        point_b: Vec3::new(0.25, 0.5, HIT.point_b.z),
        friction: 0.25,
        ..HIT
    };
    let forces = mesh
        .step_smc_contacts(DT, &[HIT, capped], MATERIAL)
        .unwrap();
    // Each proxy has mass 1 kg regardless of the six nodal masses.
    // The net normal force is 128/16 + (8/2)*0.5 - 2 = 8 N.
    // OneStep slip resistance is (16*dt + 4/2)*1.25 = 5 N, capped at
    // 2 N on the second contact after subtracting adhesion.
    assert_eq!(forces.len(), 2);
    close(forces[0], Vec3::new(-3., -4., 8.));
    close(forces[1], Vec3::new(-1.2, -1.6, 8.));
    let other = [-0.25, -0.25, -0.5, 0.375, 0.125, 0.5];
    let contact = std::array::from_fn(|i| forces[0] * WEIGHTS[i] + forces[1] * other[i]);
    check_step(&before, &mesh, contact);
    let after = mesh.clone();
    assert!(mesh
        .step_smc_contacts(DT, &[], MATERIAL)
        .unwrap()
        .is_empty());
    check_step(&after, &mesh, [Vec3::ZERO; 6]);
}

#[test]
fn fixed_corners_contribute_speed_without_redistributing_their_force() {
    let mut mesh = sliding();
    mesh.set_velocity(1, Vec3::new(1., 0., 1.)).unwrap();
    for id in [1, 3] {
        mesh.set_fixed_preserving_velocity(id, true).unwrap();
    }
    let before = mesh.clone();
    let force = mesh.step_smc_contacts(DT, &[HIT], MATERIAL).unwrap()[0];
    // Both fixed corners have weight 1/2. Their retained velocities give
    // relative speed (0.25, 1, -1), yet each free corner gets only 1/4.
    close(force, Vec3::new(-1., -4., 10.));
    check_step(&before, &mesh, WEIGHTS.map(|w| force * w));
}

#[test]
fn separating_penetration_retains_adhesion_but_no_friction() {
    let mut mesh = sliding();
    for id in 3..6 {
        mesh.set_velocity(id, Vec3::new(1., 0., 3.)).unwrap();
    }
    let mut hits = [HIT; 3];
    for (hit, gap) in hits[1..].iter_mut().zip([0., 0.03125]) {
        hit.distance = gap;
        hit.point_b.z = hit.point_a.z + gap;
    }
    let before = mesh.clone();
    let forces = mesh.step_smc_contacts(DT, &hits, MATERIAL).unwrap();
    // Unclipped repulsion is 8 - 4*3 = -4 N. Only adhesion survives.
    assert_eq!(forces, [-Vec3::Z * 2., Vec3::ZERO, Vec3::ZERO]);
    check_step(&before, &mesh, WEIGHTS.map(|w| forces[0] * w));
}

fn unchanged(before: &Mesh, after: &Mesh) {
    assert_eq!(before.time(), after.time());
    assert_eq!(before.gravity, after.gravity);
    let mut id = 0;
    while let Some(a) = before.node(id) {
        let b = after.node(id).unwrap();
        assert_eq!(
            (a.position, a.velocity, a.load),
            (b.position, b.velocity, b.load)
        );
        assert_eq!(
            (a.mass, a.reference, a.fixed),
            (b.mass, b.reference, b.fixed)
        );
        id += 1;
    }
    assert!(after.node(id).is_none());
}

#[test]
fn implicit_bar_collapse_discards_contact_loads_before_retry() {
    let mut mesh = Mesh::default();
    for (id, p) in POINTS.into_iter().enumerate() {
        mesh.add_node(p, id != 3).unwrap();
    }
    mesh.add_node(POINTS[3] + Vec3::Z, true).unwrap();
    mesh.add_bar(3, 6, 1., 2., 64., 0.).unwrap();
    let hit = TriangleContact {
        point_a: Vec3::Z * HIT.point_a.z,
        point_b: Vec3::Z * HIT.point_b.z,
        ..HIT
    };
    // A 6 N penalty force plus 122 N of persistent load gives exactly
    // 8 m/s with M + dt² K = 2. The moving corner reaches the anchor.
    mesh.set_load(3, Vec3::Z * 122.).unwrap();
    let before = mesh.clone();
    assert!(mesh.step_smc_contacts(DT, &[hit], MATERIAL).is_err());
    unchanged(&before, &mesh);
    mesh.set_load(3, Vec3::Z * 2.).unwrap();
    let forces = mesh.step_smc_contacts(DT, &[hit], MATERIAL).unwrap();
    close(forces[0], Vec3::Z * 6.);
    let tip = mesh.node(3).unwrap();
    close(tip.velocity, Vec3::Z * 0.5);
    close(tip.position, POINTS[3] + Vec3::Z / 16.);
    assert_eq!(tip.load, Vec3::Z * 2.);
}

#[test]
fn malformed_later_contact_or_bad_material_cannot_partially_update_nodes() {
    let mut mesh = sliding();
    let before = mesh.clone();
    for dt in [0., -DT, f64::NAN] {
        assert!(mesh.step_smc_contacts(dt, &[HIT], MATERIAL).is_err());
        unchanged(&before, &mesh);
    }
    for bad in [
        TriangleContact {
            second: [3, 4, 6],
            ..HIT
        },
        TriangleContact {
            second: [3, 4, 1],
            ..HIT
        },
        TriangleContact {
            first: [0, 0, 2],
            ..HIT
        },
        TriangleContact {
            normal: Vec3::Z * 2.,
            ..HIT
        },
        TriangleContact {
            friction: -0.25,
            ..HIT
        },
        TriangleContact {
            distance: f64::NAN,
            ..HIT
        },
    ] {
        assert!(mesh.step_smc_contacts(DT, &[HIT, bad], MATERIAL).is_err());
        unchanged(&before, &mesh);
    }
    for bad in [
        SmcMaterial {
            gn: -1.,
            ..MATERIAL
        },
        SmcMaterial {
            kt: f64::INFINITY,
            ..MATERIAL
        },
        SmcMaterial {
            adhesion: f64::NAN,
            ..MATERIAL
        },
        SmcMaterial {
            adhesion_dmt: 1.,
            ..MATERIAL
        },
    ] {
        assert!(mesh.step_smc_contacts(DT, &[HIT], bad).is_err());
        unchanged(&before, &mesh);
    }
}
