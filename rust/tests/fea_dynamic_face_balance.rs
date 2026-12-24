//! Linearized node-to-face impulses at a signed offset from the triangle.
use chrono_rs::{fea::Mesh, math::Vec3, truss::FaceLink};

const DT: f64 = 0.125;
const LINK: FaceLink = FaceLink {
    node: 3,
    face: [0, 1, 2],
    area: [0.25, 0.25],
    offset: 0.5,
};
const REVERSED: FaceLink = FaceLink {
    face: [0, 2, 1],
    offset: -0.5,
    ..LINK
};

fn close(actual: Vec3, expected: Vec3) {
    assert!(
        (actual - expected).norm() < 1e-11,
        "{actual:?} vs {expected:?}"
    );
}

fn free_face() -> Mesh {
    let mut mesh = Mesh::default();
    for (p, mass) in [
        (Vec3::ZERO, 1.),
        (Vec3::X, 2.),
        (Vec3::Y, 2.),
        (Vec3::new(0.25, 0.25, 0.5), 2.),
    ] {
        mesh.add_node_with_mass(p, false, mass).unwrap();
    }
    mesh.set_velocity(3, (Vec3::X - Vec3::Y) * (15. / 16.))
        .unwrap();
    mesh
}

#[test]
fn offset_generates_a_couple_and_preserves_linear_and_angular_momentum() {
    let initial = free_face();
    // Along X-Y the inverse effective mass is 1/2 at the tip plus
    // 1/4 + 1/16 from interpolation and 1/8 from normal rotation.
    // The opposite Z impulses at B and C balance the offset moment.
    let impulses = [
        Vec3::new(0.5, -0.5, 0.),
        Vec3::new(0.25, -0.25, -0.5),
        Vec3::new(0.25, -0.25, 0.5),
        Vec3::new(-1., 1., 0.),
    ];
    for link in [LINK, REVERSED] {
        let mut mesh = initial.clone();
        let forces = mesh.step_chrono_faces(DT, &[link]).unwrap();
        assert_eq!(mesh.time(), DT);
        assert_eq!(forces.len(), 1);
        close(forces[0] * DT, impulses[3]);
        let mut linear = Vec3::ZERO;
        let mut angular = Vec3::ZERO;
        for (id, expected) in impulses.into_iter().enumerate() {
            let old = initial.node(id).unwrap();
            let next = mesh.node(id).unwrap();
            let impulse = (next.velocity - old.velocity) * old.mass;
            close(impulse, expected);
            close(next.position, old.position + next.velocity * DT);
            linear += impulse;
            angular += next.position.cross(next.velocity * old.mass)
                - old.position.cross(old.velocity * old.mass);
        }
        close(linear, Vec3::ZERO);
        close(angular, Vec3::ZERO);
        let [a, b, c, tip] = [0, 1, 2, 3].map(|i| mesh.node(i).unwrap().velocity);
        let normal_rate = Vec3::new(a.z - b.z, a.z - c.z, 0.);
        close(tip, a * 0.5 + (b + c) * 0.25 + normal_rate * LINK.offset);
    }
}

#[test]
fn fixed_face_clamps_each_gap_and_reports_forces_in_link_order() {
    let mut mesh = Mesh::new(-Vec3::Z * 4.);
    for p in [Vec3::ZERO, Vec3::X, Vec3::Y] {
        mesh.add_node(p, true).unwrap();
    }
    mesh.add_node_with_mass(Vec3::new(0.25, 0.25, 0.5), false, 3.)
        .unwrap();
    mesh.set_load(3, Vec3::Y).unwrap();
    // Signed coordinates place the attachment outside the fixed face.
    let extrapolated = FaceLink {
        node: 4,
        area: [1.25, -0.5],
        offset: -0.125,
        ..LINK
    };
    let start = Vec3::new(1.25, -0.5, -0.125) + Vec3::new(0.25, -0.5, 0.03125);
    let incoming = Vec3::new(1., -2., 0.25);
    mesh.add_node_with_mass(start, false, 2.).unwrap();
    mesh.set_velocity(4, incoming).unwrap();
    let forces = mesh.step_chrono_faces(DT, &[extrapolated, LINK]).unwrap();
    let speed = Vec3::new(-0.6, 0.6, -0.25);
    assert_eq!(forces.len(), 2);
    close(
        forces[0],
        (speed - incoming) * (2. / DT) - mesh.gravity * 2.,
    );
    close(forces[1], -Vec3::Y - mesh.gravity * 3.);
    close(mesh.node(4).unwrap().velocity, speed);
    close(mesh.node(4).unwrap().position, start + speed * DT);
    close(mesh.node(3).unwrap().velocity, Vec3::ZERO);
    for id in LINK.face {
        let fixed = mesh.node(id).unwrap();
        assert_eq!(fixed.position, fixed.reference);
    }
}

#[test]
fn a_fixed_probe_reports_the_force_on_the_probe() {
    let mut mesh = Mesh::default();
    mesh.add_node(Vec3::ZERO, true).unwrap();
    mesh.add_node(Vec3::X, true).unwrap();
    mesh.add_node_with_mass(Vec3::Y, false, 1.).unwrap();
    mesh.add_node(Vec3::new(0.25, 0.5, 0.25), true).unwrap();
    let link = FaceLink {
        area: [0.25, 0.5],
        offset: 0.25,
        ..LINK
    };
    // C receives -F/2 + Fy Z/4 from the probe at the offset point.
    mesh.set_load(2, Vec3::new(1., 3., 0.5)).unwrap();
    let forces = mesh.step_chrono_faces(DT, &[link]).unwrap();
    close(forces[0], Vec3::new(2., 6., 4.));
    close(mesh.node(2).unwrap().velocity, Vec3::ZERO);
    close(mesh.node(2).unwrap().position, Vec3::Y);
}

fn rejected(mesh: &mut Mesh, links: &[FaceLink]) {
    let before = mesh.clone();
    assert!(mesh.step_chrono_faces(DT, links).is_err());
    assert_eq!(mesh.time(), before.time());
    for id in 0..4 {
        let a = mesh.node(id).unwrap();
        let b = before.node(id).unwrap();
        assert_eq!(
            (a.position, a.velocity, a.load),
            (b.position, b.velocity, b.load)
        );
        assert_eq!(
            (a.mass, a.reference, a.fixed),
            (b.mass, b.reference, b.fixed)
        );
    }
}

#[test]
fn a_face_collapsing_at_the_end_of_the_step_rolls_back_before_retry() {
    let mut mesh = Mesh::default();
    mesh.add_node(Vec3::ZERO, true).unwrap();
    mesh.add_node(Vec3::X, true).unwrap();
    mesh.add_node_with_mass(Vec3::Y, false, 1.).unwrap();
    mesh.add_node_with_mass(Vec3::new(0.25, 0.5, 0.), false, 1.)
        .unwrap();
    let link = FaceLink {
        area: [0.25, 0.5],
        offset: 0.,
        ..LINK
    };
    // The link has no initial gap or velocity error. C lands exactly on A.
    mesh.set_velocity(2, -Vec3::Y * 8.).unwrap();
    mesh.set_velocity(3, -Vec3::Y * 4.).unwrap();
    rejected(&mut mesh, &[link]);
    mesh.set_velocity(2, -Vec3::Y * 4.).unwrap();
    mesh.set_velocity(3, -Vec3::Y * 2.).unwrap();
    let forces = mesh.step_chrono_faces(DT, &[link]).unwrap();
    close(forces[0], Vec3::ZERO);
    close(mesh.node(2).unwrap().position, Vec3::Y * 0.5);
    close(mesh.node(3).unwrap().position, Vec3::new(0.25, 0.25, 0.));
}

#[test]
fn redundant_or_invalid_faces_cannot_advance_the_mesh() {
    let mut mesh = free_face();
    rejected(&mut mesh, &[LINK, LINK]);
    rejected(&mut mesh, &[LINK, REVERSED]);
    for face in [[0, 1, 1], [0, 1, 3], [0, 1, 4]] {
        rejected(&mut mesh, &[FaceLink { face, ..LINK }]);
    }
    rejected(
        &mut mesh,
        &[FaceLink {
            offset: f64::NAN,
            ..LINK
        }],
    );
    for id in 0..4 {
        mesh.set_fixed(id, true).unwrap();
    }
    rejected(&mut mesh, &[LINK]);
}
