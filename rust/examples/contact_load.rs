//! Compare the penalty and NSC contact loads against contact-load.mjs.
use chrono_rs::{
    math::{Quat, Vec3},
    physics::{Body, MeshContactMode, Nsc, System},
};
use std::{env, f64::consts::FRAC_PI_6, fs};

fn scene(nsc: bool) -> System {
    let mut world = System::new(-9.81 * Vec3::Z);
    if nsc {
        assert!(world.set_nsc(Some(Nsc {
            friction: 0.,
            recovery: 0.,
            ..Nsc::default()
        })));
        // The analytic contact keeps the rim sharp, as contact-load.mjs does.
        world.mesh_contact_mode = MeshContactMode::Auto;
    } else {
        world.set_spring_damper();
    }
    let mut floor = Body::cuboid(1., -0.1 * Vec3::Z, Vec3::new(8., 2., 0.2)).unwrap();
    floor.fixed = true;
    world.add_body(floor);
    let (radius, height) = (0.12, 0.12);
    // Start with 0.5 mm of overlap at the lower rim.
    let z = radius * FRAC_PI_6.sin() + height / 2. * FRAC_PI_6.cos() - 0.0005;
    let mut body = Body::cylinder(1.5, Vec3::new(0.2, 0., z), radius, height).unwrap();
    body.orientation = Quat::from_axis_angle(Vec3::Y, FRAC_PI_6);
    world.add_body(body);
    world
}

fn sample(world: &System) -> [f64; 5] {
    let load = world.contact_load(1).unwrap();
    let floor = world.contact_load(0).unwrap();
    assert!((load.force + floor.force).norm() < 1e-9);
    [
        load.force.z,
        load.torque.y,
        floor.force.z,
        floor.torque.y,
        world.body(1).unwrap().angular_velocity.y,
    ]
}

fn main() {
    let path = env::args_os().nth(1).expect("expected contact-load.csv");
    let csv = fs::read_to_string(path).unwrap();
    let mut rows = csv.lines().skip(1);
    let mut penalty = scene(false);
    let mut nsc = scene(true);
    let mut worst = 0_f64;
    for i in 0..=120 {
        if i > 0 {
            penalty.step(0.0002).unwrap();
            nsc.step(0.0002).unwrap();
        }
        if i % 3 != 0 {
            continue;
        }
        let native = [penalty.time()]
            .into_iter()
            .chain(sample(&penalty))
            .chain(sample(&nsc));
        let mut fields = rows.next().expect("missing contact sample").split(',');
        for (j, value) in native.enumerate() {
            let measured: f64 = fields.next().unwrap().parse().unwrap();
            let error = (value - measured).abs();
            assert!(error < 1e-7, "step {i}, column {j}, {value} vs {measured}");
            worst = worst.max(error);
        }
        assert!(fields.next().is_none());
    }
    assert!(rows.next().is_none());
    println!("41 paired contact load samples, maximum absolute difference {worst:e}");
}
