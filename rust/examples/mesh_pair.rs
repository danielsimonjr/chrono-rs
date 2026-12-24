//! Compare the mesh-pair.mjs trace with an independent native simulation
//! and restart the second half from the Wasm checkpoint.
use chrono_rs::{
    geometry::CollisionMesh,
    math::Vec3,
    physics::{Body, System},
    surface::TriangleMesh,
};
use std::{env, fs};

fn scene() -> System {
    let mut world = System::new(-10. * Vec3::Z);
    world.set_spring_damper();
    // The closed form is the compression of the swept layers, which the analytic path reports.
    world.mesh_contact_mode = chrono_rs::physics::MeshContactMode::Auto;
    // Floor faces up, plate faces down. The plate centroid is over the
    // support triangle, so all three contact forces balance in rotation.
    for (obj, sweep, z, mass, fixed) in [
        ("v -2 -2 0\nv 2 -2 0\nv 0 2 0\nf 1 2 3", 0.015, 0., 1., true),
        (
            "v -0.1 -0.1 0\nv 0 0.2 0\nv 0.1 -0.1 0\nf 1 2 3",
            0.025,
            0.03925,
            3.,
            false,
        ),
    ] {
        let mut body = Body::new(mass, Vec3::new(0., 0., z)).unwrap();
        body.fixed = fixed;
        body.mesh = Some(CollisionMesh::new(TriangleMesh::from_obj(obj).unwrap()).unwrap());
        body.mesh_sweep_radius = sweep;
        world.add_body(body);
    }
    world
}

fn sample(world: &mut System) -> [f64; 6] {
    let plate = world.body(1).unwrap();
    let gap = plate.position.z;
    let speed = plate.velocity.z;
    let compression = 0.04 - gap;
    assert!(gap > 0. && compression > 0.);
    let hits = world.contacts().unwrap();
    assert_eq!(hits.len(), 3);
    for hit in hits {
        assert!((hit.contact.depth + compression).abs() < 1e-10);
    }
    let load = world.contact_load(1).unwrap();
    assert!(load.torque.norm() < 1e-9);
    [world.time(), gap, speed, compression, load.force.z, 3.]
}

fn main() {
    let mut args = env::args_os().skip(1);
    let saved = fs::read(args.next().expect("expected mesh-pair.bin")).unwrap();
    let csv = fs::read_to_string(args.next().expect("expected mesh-pair.csv")).unwrap();
    let mut rows = csv.lines().skip(1);
    let mut native = scene();
    let mut replay = System::from_checkpoint(&saved).unwrap();
    assert_eq!(replay.checkpoint().unwrap(), saved);
    assert_eq!(replay.body(0).unwrap().mesh_sweep_radius, 0.015);
    assert_eq!(replay.body(1).unwrap().mesh_sweep_radius, 0.025);
    let mut worst = 0_f64;
    for step in 0..=400 {
        if step > 0 {
            native.step(0.001).unwrap();
        }
        if step > 200 {
            replay.step(0.001).unwrap();
        }
        if step % 10 != 0 {
            continue;
        }
        let mut fields = rows.next().expect("missing mesh pair sample").split(',');
        // Last-step loads are transient, so compare replay after its first step.
        let resumed = (step > 200).then(|| sample(&mut replay));
        for (i, value) in sample(&mut native).into_iter().enumerate() {
            let expected: f64 = fields.next().unwrap().parse().unwrap();
            for actual in [Some(value), resumed.map(|row| row[i])]
                .into_iter()
                .flatten()
            {
                let error = (actual - expected).abs();
                assert!(
                    error < 1e-8,
                    "step {step}, column {i}: {actual} vs {expected}"
                );
                worst = worst.max(error);
            }
        }
        assert!(fields.next().is_none());
    }
    assert!(rows.next().is_none());
    println!("41 mesh pair samples, maximum absolute difference {worst:e}");
}
