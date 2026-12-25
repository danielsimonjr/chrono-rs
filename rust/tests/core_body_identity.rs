//! The ChObj identity of bodies in a system, replayed from core-body-identity.csv
//! (src/tests/rust/core-body-identity.sh): identifiers relative to the first body, default names,
//! tags, the ChBody copy constructor, a step, and ChAssembly::SearchBody and SearchBodyID.
//! Integers only: exact comparison.
use chrono_rs::{
    math::Vec3,
    physics::{Body, System},
};

fn code(body: &Body) -> f64 {
    match body.name().as_ref() {
        n if n == format!("_obj_{}", body.identifier()) => 1.,
        "arm" => 2.,
        "" => 3.,
        "wheel" => 4.,
        _ => 0.,
    }
}

/// The rows of one step: one per body, then the five searches.
fn rows(world: &System, step: usize) -> Vec<Vec<f64>> {
    let base = i64::from(world.body(0).unwrap().identifier());
    let mut out: Vec<Vec<f64>> = world
        .bodies()
        .iter()
        .enumerate()
        .map(|(i, b)| {
            let id = (i64::from(b.identifier()) - base) as f64;
            vec![step as f64, 0., i as f64, id, code(b), f64::from(b.tag())]
        })
        .collect();
    let largest = world.bodies().iter().map(Body::identifier).max().unwrap();
    let found = [
        world.search_body("arm"),
        world.search_body("wheel"),
        world.search_body("none"),
        world.search_body_id(world.body(1).unwrap().identifier()),
        world.search_body_id(largest + 1000),
    ];
    for (q, f) in found.iter().enumerate() {
        let index = f.map_or(-1., |i| i as f64);
        out.push(vec![step as f64, 1., q as f64, index, 0., 0.]);
    }
    out
}

#[test]
fn body_identity_matches_cpp() {
    let table: Vec<Vec<f64>> = include_str!("core-body-identity.csv")
        .lines()
        .map(|l| l.split(',').map(|x| x.parse().unwrap()).collect())
        .collect();
    let mut world = System::new(Vec3::new(0., 0., -9.81));
    world.add_body(Body::new(1., Vec3::ZERO).unwrap());
    world.add_body(Body::new(1., Vec3::ZERO).unwrap());
    let mut actual = rows(&world, 0);
    let a = world.body_mut(0).unwrap();
    a.set_tag(7);
    assert!(a.set_name("arm"));
    actual.extend(rows(&world, 1));
    let copy = world.body(0).unwrap().clone();
    world.add_body(copy);
    actual.extend(rows(&world, 2));
    world.step(0.01).unwrap();
    actual.extend(rows(&world, 3));
    let b = world.body_mut(1).unwrap();
    assert!(b.set_name(""));
    b.set_tag(-5);
    let c = world.body_mut(2).unwrap();
    assert!(c.set_name("wheel"));
    c.set_tag(3);
    actual.extend(rows(&world, 4));
    assert_eq!(actual, table);
    rejected_names_and_snapshots();
}

/// Part of the single test of this binary: no other thread takes an identifier while the table replays,
/// so they are consecutive, as in the C++ program.
fn rejected_names_and_snapshots() {
    let mut world = System::new(Vec3::ZERO);
    world.add_body(Body::new(1., Vec3::ZERO).unwrap());
    let body = world.body_mut(0).unwrap();
    assert!(body.set_name("arm"));
    assert!(!body.set_name(&"x".repeat(4097)));
    assert_eq!(body.name(), "arm");
    body.set_tag(4);
    let id = body.identifier();
    for _ in 0..3 {
        world.step(0.01).unwrap();
    }
    let body = world.body(0).unwrap();
    assert_eq!(
        (body.identifier(), body.tag(), body.name().as_ref()),
        (id, 4, "arm")
    );
    assert_eq!(world.search_body_id(id), Some(0));
    // A clone of the whole system keeps the identities, as a state snapshot.
    let snapshot = world.clone();
    assert_eq!(snapshot.body(0).unwrap().identifier(), id);
    // A removed body leaves both searches, as ChAssembly::RemoveBody takes it off the list.
    assert_eq!(world.search_body("arm"), Some(0));
    assert!(world.remove_body(0));
    assert_eq!(
        (world.search_body("arm"), world.search_body_id(id)),
        (None, None)
    );
}
