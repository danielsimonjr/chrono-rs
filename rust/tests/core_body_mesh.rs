//! ChLoadBodyMesh and ChLoadBodyForce as objects: [BodyMeshLoad] and [BodyForceLoad]. Reference:
//! src/tests/rust/core-body-mesh.sh, which writes rust/tests/core-body-mesh.csv (scene, hook, values; listed there).
use chrono_rs::{
    loads::{BodyForceLoad, BodyLoadable, BodyMeshLoad, LoadContainer, LoadCustom, LoadModel},
    math::{Quat, Vec3},
    physics::{Body, System},
};
use std::collections::BTreeMap;

const TABLE: &str = include_str!("core-body-mesh.csv");
/// Closed form. Measured 1.3e-15.
const EXACT: f64 = 1e-14;
/// `K` and `R` by differences of 1e-8. Measured 1.8e-7.
const DIFFERENCES: f64 = 1e-6;

type Scene = BTreeMap<usize, Vec<f64>>;

fn scenes() -> BTreeMap<usize, Scene> {
    let mut out: BTreeMap<usize, Scene> = BTreeMap::new();
    for line in TABLE.lines() {
        let row: Vec<f64> = line.split(',').map(|v| v.parse().unwrap()).collect();
        let hooks = out.entry(row[0] as usize).or_default();
        assert!(hooks.insert(row[1] as usize, row[2..].to_vec()).is_none());
    }
    out
}

fn v3(d: &[f64]) -> Vec3 {
    Vec3::new(d[0], d[1], d[2])
}

fn body(d: &[f64]) -> Body {
    let mut body = Body::new(2., v3(d)).unwrap();
    body.inertia = Vec3::new(0.3, 0.4, 0.5);
    body.orientation = Quat::new(d[3], d[4], d[5], d[6]);
    body.velocity = v3(&d[7..]);
    body.angular_velocity = body.orientation.rotate(v3(&d[10..]));
    body.fixed = d[13] == 1.;
    body
}

fn close(actual: &[f64], expected: &[f64], tol: f64, what: &str) {
    assert_eq!(actual.len(), expected.len(), "{what}");
    let mut worst = 0f64;
    for (i, (a, e)) in actual.iter().zip(expected).enumerate() {
        let error = (a - e).abs() / e.abs().max(1.);
        assert!(error <= tol, "{what} [{i}]: {a} against {e}");
        worst = worst.max(error);
    }
    println!("{what}: {worst:e}");
}

fn q(load: &BodyMeshLoad) -> Vec<f64> {
    load.forces().iter().flat_map(|f| f.q().to_vec()).collect()
}

type Mesh = (Vec<Vec3>, Vec<[usize; 3]>);

/// The world of a mesh scene, its load and the forces.
fn world(d: &[f64]) -> (System, Mesh, Vec<usize>, Vec<Vec3>) {
    let mut system = System::new(Vec3::ZERO);
    system.add_body(body(d));
    system.add_body(body(&d[14..]));
    let vertices = d[28..40].chunks(3).map(v3).collect();
    let index = |d: &f64| *d as usize;
    let triangles = d[40..52]
        .chunks(3)
        .map(|t| [index(&t[0]), index(&t[1]), index(&t[2])]);
    let at = d[52..55].iter().map(index).collect();
    let forces = d[55..64].chunks(3).map(v3).collect();
    assert_eq!(d.len(), 64);
    (system, (vertices, triangles.collect()), at, forces)
}

#[test]
fn the_mesh_load_matches_chrono() {
    for (id, s) in scenes().iter().filter(|(id, _)| **id < 10) {
        let name = |hook: usize| format!("scene {id} hook {hook}");
        let (mut system, (vertices, triangles), at, forces) = world(&s[&0]);
        let mesh = system
            .add_body_mesh(1, vertices.clone(), triangles.clone())
            .unwrap();
        // The same load by way of the world, and with the forces of the object.
        let mut load = system.body_mesh_load(mesh).unwrap();
        assert!(load.forces().is_empty());
        assert_eq!(load.contact_mesh(), (&vertices[..], &triangles[..]));
        load.set_compiled_quirks(true).unwrap();
        load.input_simple_forces(&forces, &at).unwrap();
        let applied: Vec<_> = at.iter().copied().zip(forces.iter().copied()).collect();
        assert_eq!(load.applied(), applied);
        assert!(system.set_mesh_forces(mesh, &forces, &at));
        let world_load = system.body_mesh_load(mesh).unwrap();
        assert_eq!(world_load.applied(), applied);
        close(&q(&world_load), &s[&5], EXACT, &name(5));
        close(&q(&load), &s[&5], EXACT, &name(5));

        let counts = [
            load.forces().len(),
            load.num_coords_pos_level(),
            load.num_coords_vel_level(),
            load.num_field_coords(),
            load.is_stiff().into(),
            load.supports_checkpoint().into(),
        ];
        assert_eq!(counts.map(|n| n as f64).as_slice(), s[&1]);
        let (x, w) = (load.state_block_x(), load.state_block_w());
        close(&x, &s[&2], EXACT, &name(2));
        close(&w, &s[&3], EXACT, &name(3));
        let dw: Vec<f64> = (1..=w.len()).map(|i| 0.01 * i as f64).collect();
        let moved = load.state_increment(&x, &dw).unwrap();
        close(&moved, &s[&4], EXACT, &name(4));

        let start: Vec<f64> = (0..12).map(|i| 0.05 * i as f64).collect();
        let mut r = start.clone();
        load.load_residual_f(&mut r, 0.7).unwrap();
        close(&r, &s[&8], EXACT, &name(8));
        let (mut other, mut lumped) = (start.clone(), start);
        load.load_residual_mv(&mut other, &r, 3.);
        let error = load.load_lumped_mass(&mut lumped, 3.);
        assert_eq!([other, lumped, vec![error]].concat(), s[&9]);

        let w2: Vec<f64> = (0..w.len()).map(|i| 0.1 * i as f64).collect();
        load.compute_q(&moved, &w2).unwrap();
        close(&q(&load), &s[&6], EXACT, &name(6));
        assert!(load.krm_blocks(1., 1., 1.).is_empty());
        if let Some(blocks) = s.get(&7) {
            load.create_jacobian_matrices();
            load.compute_jacobian(&x, &w).unwrap();
            let j = load.forces().iter().map(|f| f.jacobians().unwrap());
            let all: Vec<f64> = j.flat_map(|j| [&j.k[..], &j.r, &j.m].concat()).collect();
            close(&all, blocks, DIFFERENCES, &name(7));
            close(
                &load.krm_blocks(1.3, 0.4, 0.2).concat(),
                &s[&10],
                DIFFERENCES,
                &name(10),
            );
        }

        let first = vec![vertices[0], vertices[2], vertices[1]];
        load.set_contact_mesh(first.clone(), vec![[0, 1, 2]])
            .unwrap();
        system.set_body_mesh(mesh, first, vec![[0, 1, 2]]).unwrap();
        for load in [&load, &system.body_mesh_load(mesh).unwrap()] {
            let (v, t) = load.contact_mesh();
            let mut row = vec![load.forces().len() as f64, v.len() as f64, t.len() as f64];
            row.extend(v.iter().flat_map(|v| [v.x, v.y, v.z]));
            assert_eq!(row, s[&11]);
        }
        assert!(system.set_mesh_forces(mesh, &[Vec3::new(1., 2., 3.)], &[2]));
        system.step(0.01).unwrap();
        let b = &system.bodies()[1];
        let (p, r, v) = (b.position, b.orientation, b.velocity);
        let w = r.conjugate().rotate(b.angular_velocity);
        let state = [
            p.x, p.y, p.z, r.w, r.x, r.y, r.z, v.x, v.y, v.z, w.x, w.y, w.z,
        ];
        close(&state, &s[&12][..13], EXACT, &name(12));
    }
}

fn force_load(d: &[f64], id: usize, quirks: bool) -> LoadCustom {
    let model = BodyForceLoad {
        force: v3(&d[14..]),
        local_force: (id - 10) & 1 != 0,
        point: v3(&d[17..]),
        local_point: (id - 10) & 2 != 0,
        scale: d[20],
        compiled_quirks: quirks,
    };
    assert!(model.supports_checkpoint());
    let body = BodyLoadable::from_body(&body(d), 0).unwrap();
    let mut load = LoadCustom::new(vec![body], Box::new(model)).unwrap();
    load.set_compiled_quirks(quirks);
    load.update().unwrap();
    load
}

#[test]
fn a_body_force_matches_chrono() {
    for (id, s) in scenes().iter().filter(|(id, _)| **id >= 10) {
        let name = |hook: usize| format!("scene {id} hook {hook}");
        let d = &s[&0];
        let mut load = force_load(d, *id, true);
        let f = BodyForceLoad {
            scale: d[20],
            ..BodyForceLoad::at_vertex(v3(&d[14..]), Vec3::ZERO)
        }
        .scaled_force();
        close(&[f.x, f.y, f.z], &s[&1][..3], EXACT, &name(1));
        close(load.q(), &s[&1][3..], EXACT, &name(1));
        let (x, w) = (load.state_block_x(), load.state_block_w());
        let dw: Vec<f64> = (1..=6).map(|i| 0.1 * i as f64).collect();
        let moved = load.state_increment(&x, &dw).unwrap();
        close(&moved, &s[&2][..7], EXACT, &name(2));
        load.compute_q(&moved, &w).unwrap();
        close(load.q(), &s[&2][7..], EXACT, &name(2));
        load.create_jacobian_matrices();
        load.compute_jacobian(&x, &w).unwrap();
        let j = load.jacobians().unwrap();
        close(&[&j.k[..], &j.r].concat(), &s[&3], DIFFERENCES, &name(3));
    }
}

// C++ defect, ChLoadsBody.cpp:39-68: a local force and point stay at the state of the body, and not at that of the
// evaluation. By default, Q at a state is the Q of the same load on a body that is there.
#[test]
fn a_body_force_follows_the_state_by_default() {
    let s = scenes();
    for id in 10..18 {
        let d = &s[&id][&0];
        let mut load = force_load(d, id, false);
        close(load.q(), &s[&id][&1][3..], EXACT, "at the body");
        let mut there = d.clone();
        there[..7].copy_from_slice(&s[&id][&2][..7]);
        let expected = force_load(&there, id, false).q().to_vec();
        load.compute_q(&there[..7], &d[7..13]).unwrap();
        close(load.q(), &expected, EXACT, "at another state");
        // The compiled load differs as soon as the force or the point is local.
        let compiled = &s[&id][&2][7..];
        let far = expected
            .iter()
            .zip(compiled)
            .any(|(a, b)| (a - b).abs() > 1e-2);
        assert_eq!(far, id % 4 != 2, "scene {id}");
    }
}

#[test]
fn refused_meshes_and_forces_leave_the_load_unchanged() {
    let s = scenes();
    let (mut system, (vertices, triangles), at, forces) = world(&s[&0][&0]);
    let mesh = system
        .add_body_mesh(1, vertices.clone(), triangles.clone())
        .unwrap();
    assert!(system.set_mesh_forces(mesh, &forces, &at));
    let mut load = system.body_mesh_load(mesh).unwrap();
    let before = format!("{load:?}");
    let nan = Vec3::new(f64::NAN, 0., 0.);
    assert!(load.input_simple_forces(&forces, &at[..2]).is_none());
    assert!(load.input_simple_forces(&forces, &[0, 1, 4]).is_none());
    assert!(load.input_simple_forces(&[nan], &[0]).is_none());
    let many = LoadContainer::MAX_LOADS + 1;
    assert!(load
        .input_simple_forces(&vec![Vec3::ZERO; many], &vec![0; many])
        .is_none());
    assert!(load.set_contact_mesh(vec![nan], vec![]).is_none());
    assert!(load
        .set_contact_mesh(vertices.clone(), vec![[0, 1, 4]])
        .is_none());
    let large = vec![Vec3::ZERO; BodyMeshLoad::MAX_MESH + 1];
    assert!(load.set_contact_mesh(large.clone(), vec![]).is_none());
    let (x, w) = (load.state_block_x(), load.state_block_w());
    assert!(load.state_increment(&x, &w[1..]).is_none());
    assert!(load.compute_q(&x[1..], &w).is_none() && load.compute_jacobian(&x, &w[1..]).is_none());
    assert!(load.compute_q(&vec![f64::NAN; x.len()], &w).is_none());
    assert!(load.load_residual_f(&mut [0.; 11], 1.).is_none());
    assert_eq!(format!("{load:?}"), before);

    let saved = system.checkpoint().unwrap();
    assert!(system
        .set_body_mesh(mesh + 1, vertices.clone(), vec![])
        .is_none());
    assert!(system
        .set_body_mesh(mesh, vertices.clone(), vec![[0, 1, 4]])
        .is_none());
    assert!(system.set_body_mesh(mesh, vec![nan], vec![]).is_none());
    assert!(system.set_body_mesh(mesh, large, vec![]).is_none());
    assert!(system.body_mesh_load(mesh + 1).is_none());
    assert_eq!(system.checkpoint().unwrap(), saved);
}

/// ChLoadBodyMesh::OutputSimpleMesh gives the speed of each vertex on the body, also for the stored speed of a fixed
/// body, as ChBody::PointSpeedLocalToParent.
#[test]
fn the_mesh_state_has_the_stored_speed_of_a_fixed_body() {
    let mut system = System::new(Vec3::ZERO);
    let mut b = Body::new(1., Vec3::ZERO).unwrap();
    b.fixed = true;
    b.velocity = Vec3::new(0.5, 0., 0.);
    b.angular_velocity = Vec3::new(0., 0., 2.);
    system.add_body(b);
    let id = system
        .add_body_mesh(0, vec![Vec3::ZERO, Vec3::X, Vec3::Y], vec![[0, 1, 2]])
        .unwrap();
    let (_, speeds) = system.mesh_state(id).unwrap();
    let expected = [
        Vec3::new(0.5, 0., 0.),
        Vec3::new(0.5, 2., 0.),
        Vec3::new(-1.5, 0., 0.),
    ];
    assert_eq!(speeds, expected);
}

/// CreateJacobianMatrices gives every force zero matrices, and the compiled Jacobian leaves `Q` at its last difference.
#[test]
fn every_force_has_its_matrices_and_the_compiled_option() {
    let s = scenes();
    let (mut system, (vertices, triangles), at, forces) = world(&s[&0][&0]);
    let mesh = system.add_body_mesh(1, vertices, triangles).unwrap();
    assert!(system.set_mesh_forces(mesh, &forces, &at));
    let mut load = system.body_mesh_load(mesh).unwrap();
    assert!(load.forces().iter().all(|f| f.jacobians().is_none()));
    load.create_jacobian_matrices();
    assert!(!load.forces().is_empty());
    for force in load.forces() {
        assert_eq!(force.jacobians().unwrap().k, vec![0.; 36]);
    }
    load.set_compiled_quirks(true).unwrap();
    assert!(load.forces().iter().all(LoadCustom::compiled_quirks));
    load.set_compiled_quirks(false).unwrap();
    assert!(!load.forces().iter().any(LoadCustom::compiled_quirks));
}
