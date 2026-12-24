//! Replay rolling-mesh.mjs. A cylinder and a capsule descend a four-panel
//! ramp from rest. Both have mass 1 kg, radius 90 mm and width 300 mm.
use chrono_rs::{
    geometry::CollisionMesh,
    math::{Quat, Vec3},
    physics::{Body, System},
    surface::TriangleMesh,
};
use std::{env, fs};

const RAMP: &str = "
v 0 -0.5 0
v 0 0.5 0
v 0.25 -0.5 0
v 0.25 0.5 0
v 0.5 -0.5 0
v 0.5 0.5 0
v 0.75 -0.5 0
v 0.75 0.5 0
v 1 -0.5 0
v 1 0.5 0
f 1 3 4 2
f 3 5 6 4
f 5 7 8 6
f 7 9 10 8";

const DT: f64 = 0.0005;
const G: f64 = 9.81;
const R: f64 = 0.09;
const DOWN: Vec3 = Vec3::new(99. / 101., 0., -20. / 101.);
const UP: Vec3 = Vec3::new(20. / 101., 0., 99. / 101.);

fn scene() -> System {
    let mut world = System::new(-G * Vec3::Z);
    world.set_spring_damper();
    // The closed form is the swept-layer contact of the analytic path.
    world.mesh_contact_mode = chrono_rs::physics::MeshContactMode::Auto;
    assert!(world.set_friction(0.3, 0.01));
    let mut ramp = Body::new(1., Vec3::ZERO).unwrap();
    ramp.mesh = Some(CollisionMesh::new(TriangleMesh::from_obj(RAMP).unwrap()).unwrap());
    ramp.orientation = Quat::new(10., 0., 1., 0.).normalized();
    ramp.fixed = true;
    world.add_body(ramp);
    // Two equally compressed springs support each roller. Align the
    // local Z axes with world Y so gravity acts across both axes.
    let height = R - G * UP.z / (2. * world.contact_stiffness);
    let start = 0.125 * DOWN + height * UP;
    for mut body in [
        Body::cylinder(1., start - 0.25 * Vec3::Y, R, 0.30).unwrap(),
        Body::capsule(1., start + 0.25 * Vec3::Y, R, 0.12).unwrap(),
    ] {
        body.orientation = Quat::new(1., -1., 0., 0.).normalized();
        world.add_body(body);
    }
    world
}

fn sample(world: &mut System) -> [f64; 15] {
    let hits = world.contacts().unwrap();
    let counts = [1, 2].map(|id| hits.iter().filter(|h| h.a == 0 && h.b == id).count());
    assert_eq!(counts, [2, 2]);
    let mut row = [0.; 15];
    row[0] = world.time();
    // The two hemispheres carry half the capsule mass. The dimensionless
    // axial inertia I/(m R²) is therefore (0.5 + 0.4) / 2.
    for (i, ratio) in [0.5, 0.45].into_iter().enumerate() {
        let body = world.body(i + 1).unwrap();
        let speed = body.velocity.dot(DOWN);
        let spin = body.angular_velocity.y;
        let force = world.contact_load(i + 1).unwrap().force;
        assert!((body.inertia.z / R.powi(2) - ratio).abs() < 1e-12);
        assert!((speed + ratio * R * spin + G * DOWN.z * world.time()).abs() < 1e-8);
        let j = 1 + 7 * i;
        row[j..j + 7].copy_from_slice(&[
            body.position.dot(DOWN),
            speed,
            spin,
            speed - R * spin,
            force.dot(UP),
            force.dot(DOWN),
            counts[i] as f64,
        ]);
    }
    row
}

fn main() {
    let mut args = env::args_os().skip(1);
    let bytes = fs::read(args.next().expect("expected rolling-mesh.bin")).unwrap();
    let csv = fs::read_to_string(args.next().expect("expected rolling-mesh.csv")).unwrap();
    let mut rows = csv.lines().skip(1);
    let mut native = scene();
    let mut replay = System::from_checkpoint(&bytes).unwrap();
    assert_eq!(replay.checkpoint().unwrap(), bytes);
    let mut worst = 0_f64;
    for step in 0..=2000 {
        if step > 0 {
            native.step(DT).unwrap();
        }
        if step > 1000 {
            replay.step(DT).unwrap();
        }
        if step % 50 != 0 {
            continue;
        }
        // The first step after restart updates the contact loads.
        let resumed = (step > 1000).then(|| sample(&mut replay));
        let mut fields = rows.next().expect("missing rolling sample").split(',');
        for (j, value) in sample(&mut native).into_iter().enumerate() {
            let measured: f64 = fields.next().unwrap().parse().unwrap();
            for actual in [Some(value), resumed.map(|s| s[j])].into_iter().flatten() {
                let error = (actual - measured).abs();
                assert!(
                    error < 1e-7,
                    "step {step}, column {j}, {actual} vs {measured}"
                );
                worst = worst.max(error);
            }
        }
        assert!(fields.next().is_none());
    }
    assert!(rows.next().is_none());
    println!("41 rolling mesh samples, maximum absolute difference {worst:e}");
}
