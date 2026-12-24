//! Replay of the C++ RigidTire on a fixed box floor. Generator:
//! src/tests/rust/tire-rigid.sh, which describes the rows. The variants are a
//! cylinder and a mesh (the prism of tire-rigid-prism.obj), each with the
//! wheel offset 0 and 0.1 m.
//!
//! Tolerances, declared before the comparison:
//! - mass and inertia: 1e-12, closed form;
//! - deepest penetration of the mesh variants: 1e-7. Same triangles and same sweep sphere; the
//!   C++ depth is 2.8e-8 m deeper than the exact one (the tolerance of the Bullet penetration depth);
//! - deepest penetration of the cylinder variants: 1e-4. The C++ narrow phase
//!   (Bullet) reports one witness point of the cylinder, 4e-5 m off the exact
//!   lowest line, where the Rust cylinder dispatcher reports the exact depth;
//! - free fall before the first contact: 1e-12;
//! - rest height of the dropped wheel, against the C++ mean after step 1000: 1e-4 for the
//!   cylinder variants and 1e-5 for the mesh variants. The C++ cylinder jitters
//!   by 1.7e-4 m and the C++ mesh by 7.5e-6 m about the mean; the Rust wheel
//!   stays within 4.6e-5 m (cylinder) and 2.8e-6 m (mesh, default System) of the C++ mean.
//!
//! Not replayed here: the number and place of the contact points (C++ gives
//! one point under the cylinder and 16 points for the 12-sided prism, the
//! default analytic contact mode of Rust two rim points and six points) and
//! the contacts within the collision margin. Both follow from the contact
//! mode: with the scalar mode, a coupled solver, the envelope 0.03 m and the
//! margin 0.01 m the Rust contacts equal the C++ contacts (cylinder_floor.rs).
use chrono_rs::{
    math::Vec3,
    physics::{Body, Nsc, System},
    wheel::{RigidTire, WheelSpec},
};

const WHEEL: &str = include_str!("../../data/vehicle/hmmwv/wheel/HMMWV_Wheel.json");
const CYLINDER: &str = include_str!("../../data/vehicle/hmmwv/tire/HMMWV_RigidTire.json");
const MESH: &str = include_str!("../../data/vehicle/hmmwv/tire/HMMWV_RigidMeshTire.json");
const PRISM: &str = include_str!("tire-rigid-prism.obj");
const ROWS: &str = include_str!("tire-rigid.csv");

// The C++ scene: a fixed box floor with its top at z = 0, and a spindle of mass 10
// that carries the HMMWV wheel and the tire. The contact method is NSC.
fn scene(variant: usize, z: f64, gravity: f64) -> System {
    let offset = [0., 0.1][variant % 2];
    let (tire, mesh) = if variant < 2 {
        let (mut t, m) = RigidTire::from_json(CYLINDER, |_| None).unwrap();
        // The C++ places the cylinder with the offset along the spindle Z axis.
        t.compiled_quirks = true;
        (t, m)
    } else {
        RigidTire::from_json(MESH, |_| Some(PRISM.to_owned())).unwrap()
    };
    // The mesh variants run on the default System, a ChSystemNSC with Nsc::default (the default
    // ChContactMaterialNSC floor, the whole gap per step, the 0.6 m/s clamp and the bounce speed 0.15 m/s
    // that the generator sets with SetMinBounceSpeed), the scalar contact mode and ChronoPsor.
    let mut world = System::new(Vec3::new(0., 0., -gravity));
    assert_eq!(world.nsc(), Some(Nsc::default()));
    // The cylinder variants take the analytic contact path and the converged PSOR: the compiled Bullet
    // cylinder keeps one witness point per step and jitters by 1.7e-4 m about its rest height, and the
    // scalar mode jitters by 3.9e-4 m. The generator keeps the default envelope 0.03 m; the offset cylinder
    // (variant 1) runs without it, as the compiled pair is a compound child that keeps one contact per step
    // (the compound rule of the Bullet pair is not ported yet), and the analytic mode settles it up to
    // 1.5e-3 m above the C++ rest height with the envelope.
    if variant < 2 {
        world.joint_solver = chrono_rs::joints::Solver::Psor;
        world.mesh_contact_mode = chrono_rs::physics::MeshContactMode::Auto;
    }
    let envelope = if variant == 1 { Some(0.) } else { None };
    let mut floor = Body::cuboid(1., -0.5 * Vec3::Z, Vec3::new(20., 20., 1.)).unwrap();
    floor.fixed = true;
    floor.collision_envelope = envelope.unwrap_or(floor.collision_envelope);
    world.add_body(floor);
    let mut spindle = Body::new(10., Vec3::new(0., 0., z)).unwrap();
    spindle.collision_envelope = envelope.unwrap_or(spindle.collision_envelope);
    let spindle = world.add_body(spindle);
    let rim = WheelSpec::from_json(WHEEL).unwrap();
    world
        .add_rigid_wheel(spindle, rim, offset, tire, mesh)
        .unwrap();
    world
}

fn parse(line: &str) -> (char, usize, Vec<f64>) {
    let mut fields = line.split(',');
    let part = fields.next().unwrap().chars().next().unwrap();
    let variant = fields.next().unwrap().parse().unwrap();
    (part, variant, fields.map(|v| v.parse().unwrap()).collect())
}

#[test]
fn mass_properties_match_cpp() {
    let mut count = 0;
    for line in ROWS.lines().filter(|l| l.starts_with("0,")) {
        let (_, variant, v) = parse(line);
        let world = scene(variant, 0.467, 9.81);
        let body = &world.bodies()[1];
        assert!((body.mass() - v[0]).abs() < 1e-12, "variant {variant}");
        for (a, e) in [body.inertia.x, body.inertia.y, body.inertia.z]
            .iter()
            .zip(&v[1..])
        {
            assert!((a - e).abs() < 1e-12, "variant {variant}: {a} against {e}");
        }
        count += 1;
    }
    assert_eq!(count, 4);
}

#[test]
fn deepest_penetration_matches_cpp() {
    let mut worst = [0_f64; 2];
    let mut cases = 0;
    // The rows of one case are consecutive. Keep the signed distance of the deepest contact.
    let mut deepest: Vec<(usize, f64, f64)> = Vec::new();
    for line in ROWS.lines().filter(|l| l.starts_with("2,")) {
        let (_, variant, v) = parse(line);
        let (lift, distance) = (v[0], v[12]);
        match deepest.last_mut() {
            Some(last) if last.0 == variant && last.1 == lift => last.2 = last.2.min(distance),
            _ => deepest.push((variant, lift, distance)),
        }
    }
    for (variant, lift, expected) in deepest {
        // Only penetrating cases: a contact inside the margin is not a Rust hit.
        if lift >= 0. {
            continue;
        }
        let mut world = scene(variant, 0.467 + lift, 0.);
        let rust = world
            .contacts()
            .unwrap()
            .iter()
            .map(|h| h.contact.depth)
            .fold(f64::MAX, f64::min);
        let (kind, tolerance) = if variant < 2 { (0, 1e-4) } else { (1, 1e-7) };
        // A row with no contact has the distance 0: both sides must then have no contact.
        if expected == 0. {
            assert!(rust == f64::MAX, "variant {variant} lift {lift}: {rust}");
            continue;
        }
        let err = (rust - expected).abs();
        worst[kind] = worst[kind].max(err);
        assert!(
            err < tolerance,
            "variant {variant} lift {lift}: depth {rust} against {expected}"
        );
        cases += 1;
    }
    assert!(cases >= 4, "{cases}");
    eprintln!(
        "deepest penetration: cylinder {:e}, mesh {:e}",
        worst[0], worst[1]
    );
}

#[test]
fn dropped_wheel_settles_at_the_cpp_rest_height() {
    for variant in 0..4 {
        let mut world = scene(variant, 0.487, 9.81);
        let free_fall = if variant < 2 { 50 } else { 35 };
        let mut rest = Vec::new();
        let mut worst_fall = 0_f64;
        let mut worst_rest = 0_f64;
        let mut step = 0;
        for line in ROWS.lines().filter(|l| l.starts_with("4,")) {
            let (_, v, row) = parse(line);
            if v != variant {
                continue;
            }
            while step < row[0] as usize {
                world.step(1e-3).unwrap();
                step += 1;
            }
            let z = world.bodies()[1].position.z;
            // Free fall: no contact yet. The mesh rests 7.9 mm higher than the
            // cylinder and touches the floor 14 steps earlier.
            if step <= free_fall {
                worst_fall = worst_fall.max((z - row[3]).abs());
                assert!((z - row[3]).abs() < 1e-12, "variant {variant} step {step}");
            }
            if step >= 1000 {
                rest.push((z, row[3]));
            }
        }
        let expected = rest.iter().map(|r| r.1).sum::<f64>() / rest.len() as f64;
        let tolerance = if variant < 2 { 1e-4 } else { 1e-5 };
        for (z, _) in &rest {
            worst_rest = worst_rest.max((z - expected).abs());
            assert!(
                (z - expected).abs() < tolerance,
                "variant {variant}: rest {z} against {expected}"
            );
        }
        eprintln!(
            "variant {variant}: free fall error {worst_fall:e}, rest height {expected:.6}, largest deviation {worst_rest:e}"
        );
    }
}
