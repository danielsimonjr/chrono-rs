//! ChArchiveOutJSON documents and copies of ChParticleCloud and ChConveyor against compiled C++
//! (src/tests/rust/core-cluster-archives.sh).
use chrono_rs::{
    math::{Frame, Quat, Vec3},
    physics::{
        contact_material::{ContactMaterial, ContactMaterialNsc},
        item_archive::ItemRecord,
        Body, CloudRecord, Conveyor, ConveyorRecord, Material, ParticleCloud, SmcMaterial, System,
    },
};

/// Largest accepted difference of a number, relative to numbers above one. Measured: 2.3e-16.
const TOLERANCE: f64 = 2e-15;

fn archive(name: &str) -> &'static str {
    include_str!("core-cluster-archives.txt")
        .lines()
        .find_map(|l| l.split_once('\t').filter(|(n, _)| *n == name))
        .unwrap()
        .1
}

/// The words of the text and the delimiter behind each, from the fields of the document on.
fn words(text: &str) -> Vec<String> {
    let start = text.find(':').unwrap();
    text[start..]
        .replace(' ', "")
        .split_inclusive(['{', '}', '[', ']', ',', ':'])
        .map(str::to_owned)
        .collect()
}

/// The same fields in the same order, with numbers within [TOLERANCE]. Returns the largest difference.
fn same(name: &str, text: &str, reference: &str) -> f64 {
    let (own, reference) = (words(text), words(reference));
    let mut worst = 0.0_f64;
    for (i, (a, b)) in own.iter().zip(&reference).enumerate() {
        let ((x, end), (y, end2)) = (a.split_at(a.len() - 1), b.split_at(b.len() - 1));
        match (x.parse::<f64>(), y.parse::<f64>()) {
            (Ok(x), Ok(y)) => worst = worst.max((x - y).abs() / y.abs().max(1.)),
            _ => assert_eq!(x, y, "{name}: word {i}"),
        }
        assert_eq!(end, end2, "{name}: word {i}");
    }
    assert_eq!(own.len(), reference.len(), "{name}");
    assert!(worst <= TOLERANCE, "{name}: {worst:e}");
    worst
}

fn edit(name: &str, from: &str, to: &str) -> String {
    let text = archive(name);
    assert!(text.contains(from), "{name} {from}");
    text.replacen(from, to, 1)
}

fn template(name: &str) -> Body {
    let mut body = Body::new(1., Vec3::ZERO).unwrap();
    match name {
        "cloud-sphere" => body.radius = 0.25,
        "cloud-box" => body = Body::cuboid(1., Vec3::ZERO, Vec3::new(0.5, 0.25, 0.125)).unwrap(),
        _ => {}
    }
    body.collision_envelope = 0.03;
    body
}

/// A cloud with the settings that a C++ text leaves out.
fn cloud(name: &str) -> (System, ParticleCloud) {
    let mut world = System::new(Vec3::new(0., 0., -9.81));
    world.add_body(Body::new(1., Vec3::X).unwrap());
    let mut cloud = ParticleCloud::new(&template(name)).unwrap();
    if name == "cloud-sphere" {
        cloud.set_mass(&mut world, 3.).unwrap();
        let (xx, xy) = (Vec3::new(1., 2., 3.), Vec3::new(0.1, 0.2, 0.3));
        cloud.set_inertia_xx(&mut world, xx).unwrap();
        cloud.set_inertia_xy(&mut world, xy).unwrap();
    }
    (world, cloud)
}

const CLOUDS: [&str; 4] = ["cloud-sphere", "cloud-box", "cloud-plain", "cloud-empty"];

#[test]
fn cloud_archives_match_cpp() {
    let mut worst = 0.0_f64;
    for name in CLOUDS {
        let (mut world, mut cloud) = cloud(name);
        // Particles of the cloud before the text go.
        for _ in 0..2 {
            cloud.add_particle(&mut world, Frame::IDENTITY).unwrap();
        }
        let record = cloud
            .restore_archive(&mut world, archive(name))
            .expect(name);
        let text = cloud.to_archive(&world, &record, true).unwrap();
        worst = worst.max(same(name, &text, archive(&format!("{name}-reread"))));
        // The default text also has the mass, the inertia, the fixed flag and the family, and reads back.
        cloud.set_fixed(&mut world, true).unwrap();
        cloud.set_mass(&mut world, 7.).unwrap();
        let full = cloud.to_archive(&world, &record, false).unwrap();
        assert!(full.contains("\"particle_mass\":7"));
        assert!(!full.contains("\"family_group\":{}"));
        let (mut other, mut copy) = self::cloud(name);
        assert_eq!(
            copy.restore_archive(&mut other, &full),
            Some(record.clone())
        );
        assert_eq!((copy.mass(), copy.is_active()), (7., false));
        assert_eq!(copy.inertia_xy(), cloud.inertia_xy());
        same(
            name,
            &copy.to_archive(&other, &record, false).unwrap(),
            &full,
        );
    }
    println!("largest difference of a cloud: {worst:e}");
}

#[test]
fn a_restored_cloud_has_the_state_of_the_text() {
    let (mut world, mut cloud) = cloud("cloud-sphere");
    let record = cloud
        .restore_archive(&mut world, archive("cloud-sphere"))
        .unwrap();
    assert_eq!((record.item.name.as_str(), record.item.tag), ("gravel", 5));
    assert_eq!(record.item.time, 0.0078125);
    let Some(ContactMaterial::Nsc(m)) = record.material else {
        panic!("NSC");
    };
    assert_eq!(m.friction.sliding_friction, 0.75);
    assert_eq!(cloud.num_particles(), 2);
    let frame = cloud.particle_frame(&world, 1).unwrap();
    assert_eq!(
        frame.position.x,
        4. + cloud.particle_vel(&world, 1).unwrap().x / 128.
    );
    assert_eq!(
        cloud.user_load(1),
        Some((Vec3::new(1., 2., 3.), Vec3::new(-0.5, 0.25, 0.125)))
    );
    // The torque and the products of inertia changed the angular velocity (0.5, 1, 2) rad/s in the step.
    let w = cloud.particle_angular_velocity(&world, 1).unwrap();
    assert!((w - Vec3::new(0.5, 1., 2.)).norm() < 0.05 && w != Vec3::new(0.5, 1., 2.));
    let body = world.body(cloud.particle(1).unwrap()).unwrap();
    assert_eq!(body.acceleration.x, body.velocity.x * 128. - 128.);
    // The user load acts in the next step: 1/3 m/s^2 along X.
    let before = body.velocity.x;
    world.step(0.5).unwrap();
    let after = cloud.particle_vel(&world, 1).unwrap().x;
    assert!((after - before - 0.5 / 3.).abs() < 1e-12);

    let (mut world, mut cloud) = self::cloud("cloud-box");
    let record = cloud
        .restore_archive(&mut world, archive("cloud-box"))
        .unwrap();
    assert!(matches!(record.material, Some(ContactMaterial::Smc(m)) if m.kn == 1.5e5));
    assert!(cloud.limit_speed() && !cloud.is_collision_enabled());
    assert_eq!((cloud.max_lin_vel(), cloud.max_ang_vel()), (7.5, 8.5));
    assert_eq!((cloud.sleep_time(), cloud.sleep_min_lin_vel()), (1.5, 0.3));
    assert_eq!(cloud.sleep_min_ang_vel(), 0.2);
}

#[test]
fn a_cloud_keeps_a_quaternion_acceleration_of_any_length() {
    let (mut world, mut cloud) = cloud("cloud-sphere");
    // ChFrameMoving stores what the text has, also when dot(q, q') or dot(q, q'') + dot(q', q') is not zero.
    for start in ["\"m_csys_dt\": ", "\"m_csys_dtdt\": "] {
        let (head, tail) = archive("cloud-sphere").split_once(start).unwrap();
        let e0 = tail.split_once("\"e0\": ").unwrap().1;
        let e0 = "\"e0\": ".to_owned() + &e0[..e0.find([',', ' ', '\n']).unwrap()];
        let text = head.to_owned() + start + &tail.replacen(&e0, "\"e0\": 5", 1);
        assert_ne!(text, archive("cloud-sphere"));
        let record = cloud.restore_archive(&mut world, &text).unwrap();
        same(
            "e0",
            &cloud.to_archive(&world, &record, true).unwrap(),
            &text,
        );
    }
}

#[test]
fn refused_cloud_archives_change_nothing() {
    let (mut world, mut cloud) = cloud("cloud-sphere");
    let record = cloud
        .restore_archive(&mut world, archive("cloud-sphere"))
        .unwrap();
    let before = cloud.to_archive(&world, &record, false).unwrap();
    let bodies = world.bodies().len();
    let refused = [
        archive("cloud-box").to_owned(),
        archive("cloud-plain").to_owned(),
        archive("conveyor").to_owned(),
        edit("cloud-sphere", "\"rad\": 0.25", "\"rad\": 0.5"),
        edit(
            "cloud-sphere",
            "\"model_envelope\": 0.03",
            "\"model_envelope\": 0.04",
        ),
        edit(
            "cloud-sphere",
            "\"UserForce\": {\"x\": 0",
            "\"UserForce\": {\"x\": \"0\"",
        ),
        edit("cloud-sphere", "\"UserTorque\"", "\"UserTwist\""),
        edit("cloud-sphere", "\"collide\": true", "\"collide\": 1"),
        edit("cloud-sphere", "\"max_speed\": 0.5", "\"max_speed\": -0.5"),
        edit("cloud-sphere", "\"max_speed\": 0.5", "\"max_speed\": 1e39"),
        edit("cloud-sphere", "\"e0\": 1,", "\"e0\": 1.5,"),
        edit(
            "cloud-sphere",
            "\"collide\": true",
            "\"collide\": true,\"glow\": true",
        ),
        edit(
            "cloud-sphere",
            "\"collide\": true",
            "\"collide\": true,\"particle_mass\": 2",
        ),
        edit(
            "cloud-sphere",
            "\"contactable\": { \"_reference_ID\": 1000000001}",
            "\"contactable\": { \"_reference_ID\": 1000000005}",
        ),
        before.replace("\"particle_mass\":3", "\"particle_mass\":-3"),
        before.replace(
            "\"particle_inertia_xx\":{\"x\":1",
            "\"particle_inertia_xx\":{\"x\":-1",
        ),
    ];
    for text in &refused {
        assert_ne!(text, &before);
        assert_eq!(cloud.restore_archive(&mut world, text), None, "{text:.200}");
        assert_eq!(cloud.to_archive(&world, &record, false).unwrap(), before);
        assert_eq!(world.bodies().len(), bodies);
    }
    // A collision family other than that of the cloud, unless it is the default one of a C++ text.
    for (family, accepted) in [(3, false), (0, true)] {
        let mut body = template("cloud-sphere");
        body.family = family;
        let source = ParticleCloud::new(&body).unwrap();
        let text = source.to_archive(&world, &record, false).unwrap();
        let answer = cloud.clone().restore_archive(&mut world.clone(), &text);
        assert_eq!(answer.is_some(), accepted, "family {family}");
    }
    // Another world has other bodies.
    let mut other = System::new(Vec3::ZERO);
    assert_eq!(cloud.to_archive(&other, &record, false), None);
    assert_eq!(cloud.restore_archive(&mut other, &before), None);
    // A surface needs a shape, and a name no escape.
    let (world, plain) = self::cloud("cloud-plain");
    assert_eq!(plain.to_archive(&world, &record, false), None);
    let named = CloudRecord {
        item: ItemRecord {
            name: "a\"b".into(),
            ..ItemRecord::default()
        },
        material: None,
    };
    assert_eq!(plain.to_archive(&world, &named, false), None);
    // A document above 2 MiB is refused.
    let (mut world, mut many) = self::cloud("cloud-plain");
    many.resize(&mut world, 3000).unwrap();
    let text = many
        .to_archive(&world, &CloudRecord::default(), false)
        .unwrap();
    assert!(text.len() > 1 << 20 && text.len() <= 2 << 20);
    let (mut fresh, mut copy) = self::cloud("cloud-plain");
    assert!(copy.restore_archive(&mut fresh, &text).is_some());
    assert_eq!(copy.num_particles(), 3000);
    many.resize(&mut world, 6000).unwrap();
    assert_eq!(
        many.to_archive(&world, &CloudRecord::default(), false),
        None
    );
}

#[test]
fn a_copy_of_a_cloud_has_its_own_particles() {
    for name in ["cloud-sphere", "cloud-box"] {
        let (mut world, mut cloud) = cloud(name);
        let record = cloud.restore_archive(&mut world, archive(name)).unwrap();
        cloud.set_fixed(&mut world, true).unwrap();
        cloud.register_color_callback(Some(std::sync::Arc::new(|_, _, _| [0., 0., 0.])));
        let bodies = world.bodies().len();
        let copy = cloud.duplicate(&mut world).unwrap();
        assert_eq!(world.bodies().len(), bodies + cloud.num_particles());
        assert_eq!(
            (copy.mass(), copy.inertia_xy()),
            (cloud.mass(), cloud.inertia_xy())
        );
        assert!(!copy.is_active() && !copy.use_dynamic_colors());
        assert!(copy
            .particles()
            .iter()
            .all(|b| !cloud.particles().contains(b)));
        // ChObj gives a copy its name and time and no tag.
        let mut record = record;
        record.item.tag = -1;
        // The C++ copy is in no system, so Bullet did not set the margin of its spheres.
        let text = copy.to_archive(&world, &record, true).unwrap();
        let reference = archive(&format!("{name}-copy"));
        let bound = "\"model_safe_margin\": 0.01";
        let reference = match name {
            "cloud-sphere" => reference.replacen(bound, "\"model_safe_margin\": 0.25", 2),
            _ => reference.to_owned(),
        };
        same(name, &text, &reference);
        assert!(copy.duplicate(&mut System::new(Vec3::ZERO)).is_err());
    }
}

fn conveyor(world: &mut System) -> Conveyor {
    Conveyor::new(world, 2., 0.0625, 1.).unwrap()
}

fn belts() -> System {
    let mut world = System::new(Vec3::new(0., 0., -10.));
    world.add_body(Body::new(1., Vec3::X).unwrap());
    world
}

#[test]
fn conveyor_archives_match_cpp() {
    let mut worst = 0.0_f64;
    let conveyor_record = {
        let mut world = belts();
        let mut belt = conveyor(&mut world);
        belt.restore_archive(&mut world, archive("conveyor"))
            .unwrap()
    };
    for name in ["conveyor", "conveyor-stepped"] {
        let mut world = belts();
        let mut belt = conveyor(&mut world);
        belt.set_compiled_quirks(&mut world, true).unwrap();
        let record = belt.restore_archive(&mut world, archive(name)).expect(name);
        assert_eq!((record.item.name.as_str(), record.item.tag), ("belt", 3));
        assert_eq!(
            record.material,
            ContactMaterial::Nsc(ContactMaterialNsc::default())
        );
        assert!(record
            .parts
            .iter()
            .all(|p| p.name.starts_with("_obj_") && p.time == 0.25));
        assert_eq!(belt.conveyor_speed(), 0.5);
        let plate = world.body(belt.plate()).unwrap();
        assert_eq!(plate.collision_envelope, f64::from(0.03_f32));
        let pose = belt.coordsys(&world).unwrap();
        assert_eq!(pose.position, Vec3::new(1., 2., 3.));
        assert!((pose.rotation.z - 0.5_f64.sqrt()).abs() < 1e-15);
        // As compiled, the belt velocity has the position of the truss (ChConveyor.cpp:281).
        let velocity = world.body(belt.plate()).unwrap().velocity;
        assert!((velocity - Vec3::new(1., 2.5, 3.)).norm() < 1e-15);
        let text = belt.to_archive(&world, &record, true).unwrap();
        // The names that C++ generates count up from one document to the next, and an update clears the accelerations.
        let named = ConveyorRecord {
            parts: conveyor_record.parts.clone(),
            ..record.clone()
        };
        let compiled = belt.to_archive(&world, &named, true).unwrap();
        worst = worst.max(same(name, &compiled, archive("conveyor-reread")));
        // The default text has the family of the plate and the belt velocity alone, and reads back.
        belt.set_compiled_quirks(&mut world, false).unwrap();
        let full = belt.to_archive(&world, &record, false).unwrap();
        assert_ne!(words(&full), words(&text));
        let mut other = belts();
        let mut copy = conveyor(&mut other);
        assert_eq!(
            copy.restore_archive(&mut other, &full),
            Some(record.clone())
        );
        same(
            name,
            &copy.to_archive(&other, &record, false).unwrap(),
            &full,
        );
        let velocity = other.body(copy.plate()).unwrap().velocity;
        assert!((velocity - Vec3::new(0., 0.5, 0.)).norm() < 1e-15);
    }
    println!("largest difference of a conveyor: {worst:e}");
}

#[test]
fn refused_conveyor_archives_change_nothing() {
    let mut world = belts();
    let mut belt = conveyor(&mut world);
    let name = "conveyor";
    let record = ConveyorRecord::default();
    let before = belt.to_archive(&world, &record, false).unwrap();
    let mut refused = vec![
        archive("cloud-box").to_owned(),
        edit(name, "\"conveyor_speed\": 0.5", "\"conveyor_speed\": 0.25"),
        edit(
            name,
            "\"conveyor_speed\": 0.5",
            "\"conveyor_speed\": \"0.5\"",
        ),
        edit(name, "\"fixed\": true", "\"fixed\": false"),
        edit(
            name,
            "\"model_envelope\": 0.03",
            "\"model_envelope\": -0.03",
        ),
        edit(name, "\"mass\": 1,", "\"mass\": 2,"),
        edit(name, "\"lengths\": {\"x\": 2", "\"lengths\": {\"x\": 3"),
        edit(name, "\"m_constant\": 0", "\"m_constant\": 1"),
        edit(
            name,
            "\"angle_set\": \"ANGLE_AXIS\"",
            "\"angle_set\": \"EULER_ANGLES_ZXZ\"",
        ),
        edit(name, "\"broken\": false", "\"broken\": true"),
        edit(name, "\"e0\": 0.7", "\"e0\": 0.8"),
        edit(name, "\"cohesion\": 0", "\"cohesion\": -1"),
        edit(name, "\"broken\": false", "\"broken\": false,\"glow\": 1"),
        edit(name, "\"m_name\": \"_obj_", "\"m_name\": \"\\\"_obj_"),
        edit(
            name,
            "\"_version_ChConveyor\": 0",
            "\"_version_ChConveyor\": 1",
        ),
        edit(name, "\"m_y0\": 0.125", "\"m_y0\": \"0.125\""),
        archive(name).to_owned() + &" ".repeat(2 << 20),
    ];
    refused.push(archive(name)[..3000].to_owned());
    for text in &refused {
        assert_eq!(belt.restore_archive(&mut world, text), None, "{text:.300}");
        assert_eq!(belt.to_archive(&world, &record, false).unwrap(), before);
    }
    // The start of the ramp is computed again.
    let ramp = edit(name, "\"m_y0\": 0.125", "\"m_y0\": 0.5");
    assert!(belt.restore_archive(&mut world, &ramp).is_some());
    let mut other = System::new(Vec3::ZERO);
    assert_eq!(belt.to_archive(&other, &record, false), None);
    assert_eq!(belt.restore_archive(&mut other, archive(name)), None);
    assert!(belt.duplicate(&mut other).is_err());
}

#[test]
fn a_copy_of_a_conveyor_has_its_own_bodies() {
    let mut world = belts();
    let mut belt = conveyor(&mut world);
    belt.restore_archive(&mut world, archive("conveyor-stepped"))
        .unwrap();
    belt.set_compiled_quirks(&mut world, true).unwrap();
    let surface = Material {
        friction: Some(0.3),
        ..Material::default()
    };
    let smooth = SmcMaterial {
        kn: 3e5,
        ..SmcMaterial::default()
    };
    belt.set_material_surface(&mut world, surface, smooth)
        .unwrap();
    let copy = belt.duplicate(&mut world).unwrap();
    let values: Vec<f64> = archive("conveyor-copy")
        .split(',')
        .map(|v| v.parse().unwrap())
        .collect();
    let pose = copy.coordsys(&world).unwrap();
    let size = world.body(copy.plate()).unwrap().cuboid.unwrap().lengths();
    let Quat { w, x, y, z } = pose.rotation;
    let p = pose.position;
    let own = [
        copy.conveyor_speed(),
        p.x,
        p.y,
        p.z,
        w,
        x,
        y,
        z,
        size.x,
        size.y,
        size.z,
    ];
    assert!(own
        .iter()
        .zip(&values)
        .all(|(a, b)| (a - b).abs() <= TOLERANCE));
    assert_eq!(values.len(), own.len());
    assert_eq!(copy.material_surface(&world), Some((surface, smooth)));
    assert!(copy.compiled_quirks());
    let [a, b] = [&belt, &copy].map(|c| world.body(c.plate()).unwrap().velocity);
    assert_eq!(a, b);
    let bodies = [belt.truss(), belt.plate(), copy.truss(), copy.plate()];
    assert_eq!(bodies, [1, 2, 3, 4]);
}
