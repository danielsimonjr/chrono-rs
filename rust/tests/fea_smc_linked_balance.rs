//! Simultaneous Hooke contact, point attachment and node coincidence.
use chrono_rs::{
    fea::{Mesh, TriangleContact},
    math::Vec3,
    physics::{Smc, SmcMaterial, SmcModel},
    truss::{FaceLink, SmcSurface},
};

const DT: f64 = 0.125;
const SPEED: Vec3 = Vec3::new(1., 0., -0.5);
const LOAD: Vec3 = Vec3::new(4., 0., -1.);
const HIT: TriangleContact = TriangleContact {
    first: [0, 1, 2],
    second: [3, 4, 5],
    point_a: Vec3::new(0.25, 0.25, 3. / 32.),
    point_b: Vec3::new(0.25, 0.25, 1. / 32.),
    normal: Vec3::Z,
    distance: -1. / 16.,
    friction: 0.25,
};
const FACE: FaceLink = FaceLink {
    node: 6,
    face: HIT.second,
    area: [0.25, 0.25],
    offset: 0.,
};
const LINK: [usize; 2] = [7, 6];

fn hooke() -> Smc {
    Smc {
        model: SmcModel::Hooke,
        use_material_properties: false,
        ..Smc::default()
    }
}

fn pair() -> [SmcSurface; 2] {
    let surface = SmcSurface {
        coefficients: SmcMaterial {
            kn: 352.,
            kt: 16.,
            gn: 8.,
            gt: 4.,
            ..SmcMaterial::default()
        },
        ..SmcSurface::default()
    };
    [surface; 2]
}

fn scene() -> Mesh {
    let mut mesh = Mesh::default();
    for p in [Vec3::ZERO, Vec3::X, Vec3::Y] {
        mesh.add_node(p, true).unwrap();
    }
    for p in [Vec3::ZERO, Vec3::X, Vec3::Y] {
        mesh.add_node_with_mass(p + Vec3::Z * 0.125, false, 1.)
            .unwrap();
    }
    // Mass 6 attaches to the contact point. Mass 7 is linked to mass 6.
    for mass in [2., 3.] {
        mesh.add_node_with_mass(Vec3::new(0.25, 0.25, 0.125), false, mass)
            .unwrap();
    }
    for id in 3..8 {
        mesh.set_velocity(id, SPEED).unwrap();
    }
    mesh.set_load(7, LOAD).unwrap();
    mesh
}

fn close(actual: Vec3, expected: Vec3) {
    assert!(
        (actual - expected).norm() < 1e-11,
        "{actual:?} vs {expected:?}"
    );
}

fn same_state(mesh: &Mesh, expected: &Mesh) {
    assert_eq!(mesh.time(), expected.time());
    for id in 0..8 {
        let a = mesh.node(id).unwrap();
        let b = expected.node(id).unwrap();
        close(a.position, b.position);
        close(a.velocity, b.velocity);
        assert_eq!((a.load, a.mass, a.fixed), (b.load, b.mass, b.fixed));
    }
}

#[test]
fn pressure_and_attached_load_enter_one_momentum_balance() {
    // The incoming contact produces 352/16 + 4/2 = 24 N normal and
    // -(16*dt + 2) = -4 N tangential. The Coulomb limit is 6 N.
    for (hits, contact) in [(vec![HIT], Vec3::new(-4., 0., 24.)), (vec![], Vec3::ZERO)] {
        // The support point has inverse mass sum(w_i² / m_i) = 3/8.
        // Its effective mass plus the two attached masses is 23/3 kg.
        let acceleration = (contact + LOAD) * (3. / 23.);
        let face = acceleration * 5. - LOAD;
        let link = acceleration * 3. - LOAD;
        for (ends, sign) in [(LINK, 1.), ([6, 7], -1.)] {
            let mut mesh = scene();
            let out = mesh
                .step_smc_linked(DT, &hits, hooke(), pair(), &[ends], &[FACE])
                .unwrap();
            assert_eq!(out.contacts.len(), hits.len());
            if let Some(force) = out.contacts.first() {
                close(*force, contact);
            }
            assert_eq!((out.links.len(), out.faces.len()), (1, 1));
            close(out.links[0], link * sign);
            close(out.faces[0], face);
            let mut impulse = Vec3::ZERO;
            for (id, weight) in [(3, 0.5), (4, 0.25), (5, 0.25), (6, 0.), (7, 0.)] {
                let node = mesh.node(id).unwrap();
                let a = if id < 6 {
                    (contact - face) * weight
                } else {
                    acceleration
                };
                close(node.velocity, SPEED + a * DT);
                close(node.position, node.reference + node.velocity * DT);
                impulse += (node.velocity - SPEED) * node.mass;
                assert_eq!(node.load, if id == 7 { LOAD } else { Vec3::ZERO });
            }
            close(impulse, (contact + LOAD) * DT);
            assert_eq!(mesh.time(), DT);
        }
    }
}

#[test]
fn empty_lists_reproduce_the_individual_solvers() {
    let mut mesh = scene();
    let mut control = mesh.clone();
    let out = mesh
        .step_smc_linked(DT, &[HIT], hooke(), pair(), &[], &[])
        .unwrap();
    let forces = control.step_smc_pair(DT, &[HIT], hooke(), pair()).unwrap();
    assert_eq!(out.contacts, forces);
    assert!(out.links.is_empty() && out.faces.is_empty());
    same_state(&mesh, &control);

    let out = mesh
        .step_smc_linked(DT, &[], hooke(), pair(), &[LINK], &[])
        .unwrap();
    assert_eq!(out.links, control.step_chrono_links(DT, &[LINK]).unwrap());
    assert!(out.contacts.is_empty() && out.faces.is_empty());
    same_state(&mesh, &control);

    let out = mesh
        .step_smc_linked(DT, &[], hooke(), pair(), &[], &[FACE])
        .unwrap();
    assert_eq!(out.faces, control.step_chrono_faces(DT, &[FACE]).unwrap());
    assert!(out.contacts.is_empty() && out.links.is_empty());
    same_state(&mesh, &control);

    let out = mesh
        .step_smc_linked(DT, &[], hooke(), pair(), &[], &[])
        .unwrap();
    control.step_chrono_implicit(DT).unwrap();
    assert!(out.contacts.is_empty() && out.links.is_empty() && out.faces.is_empty());
    same_state(&mesh, &control);
}

#[test]
fn singular_mixed_constraints_roll_back_the_mesh_and_contact_load() {
    // Pinning node 7 to the first vertex of [6,4,5] gives the exact
    // same three rows as the node link. Each is valid in isolation.
    let alias = FaceLink {
        node: 7,
        face: [6, 4, 5],
        area: [0.; 2],
        offset: 0.,
    };
    let mut mesh = scene();
    let mut control = mesh.clone();
    for face in [
        alias,
        FaceLink {
            face: [3, 4, 8],
            ..FACE
        },
    ] {
        assert!(mesh
            .step_smc_linked(DT, &[HIT], hooke(), pair(), &[LINK], &[face])
            .is_err());
        same_state(&mesh, &control);
    }
    let mut valid = scene();
    valid
        .step_smc_linked(DT, &[HIT], hooke(), pair(), &[], &[alias])
        .unwrap();
    let retry = |m: &mut Mesh| {
        m.step_smc_linked(DT, &[HIT], hooke(), pair(), &[LINK], &[FACE])
            .unwrap()
    };
    let out = retry(&mut mesh);
    let expected = retry(&mut control);
    assert_eq!(out.contacts, expected.contacts);
    assert_eq!(out.links, expected.links);
    assert_eq!(out.faces, expected.faces);
    same_state(&mesh, &control);
}
