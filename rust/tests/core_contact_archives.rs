//! ChArchiveOutJSON documents of the contact materials, containers, load container, feeder and indexed items against
//! compiled C++ (src/tests/rust/core-contact-archives.sh), and the feeder record of a checkpoint.
use chrono_rs::{
    geometry::Contact,
    math::{Frame, Quat, Vec3},
    physics::{
        contact_material::{
            CompositeNsc, CompositeSmc, CompositionLaws, ContactMaterial, ContactMaterialData,
        },
        item_archive::{strategy_accepts_archive, strategy_to_archive, ItemRecord},
        Body, ContactContainer, Hit, Nsc, System,
    },
};

fn archive(name: &str) -> &'static str {
    include_str!("core-contact-archives.txt")
        .lines()
        .find_map(|l| l.split_once('\t').filter(|(n, _)| *n == name))
        .unwrap()
        .1
}

/// The text without spaces, with every number in one form and one name for the document.
fn normal(text: &str) -> String {
    let mut out = String::new();
    for part in text
        .replace(' ', "")
        .split_inclusive(['{', '}', '[', ']', ',', ':'])
    {
        let (word, end) = part.split_at(part.len() - 1);
        match word.parse::<f64>() {
            Ok(x) => out += &format!("{x}"),
            Err(_) => out += word,
        }
        out += end;
    }
    let start = out.find(':').unwrap();
    format!("{{\"value\"{}", &out[start..])
}

fn same(name: &str, text: Option<String>) {
    assert_eq!(normal(&text.expect(name)), normal(archive(name)), "{name}");
}

fn world() -> System {
    let mut world = System::new(Vec3::ZERO);
    for x in [0., 0.9] {
        let mut ball = Body::new(1., Vec3::new(x, 0., 0.)).unwrap();
        ball.radius = 0.5;
        world.add_body(ball);
    }
    world
}

/// A text with one changed part, which must be there once.
fn edit(name: &str, from: &str, to: &str) -> String {
    let text = archive(name);
    assert_eq!(text.matches(from).count(), 1, "{name} {from}");
    text.replace(from, to)
}

#[test]
fn cpp_reads_back_what_it_wrote() {
    let rows = include_str!("core-contact-archives.txt").lines();
    let names: Vec<_> = rows.map(|l| l.split_once('\t').unwrap().0).collect();
    assert_eq!(names.len(), 34);
    for name in names.iter().filter(|n| !n.ends_with("-reread")) {
        assert_eq!(archive(name), archive(&format!("{name}-reread")), "{name}");
    }
}

#[test]
fn material_archives_match_cpp() {
    for name in ["nsc", "nsc-default", "smc", "smc-default"] {
        let material = ContactMaterial::from_archive(archive(name)).expect(name);
        same(name, material.to_archive());
    }
    let ContactMaterial::Nsc(m) = ContactMaterial::from_archive(archive("nsc")).unwrap() else {
        panic!("NSC");
    };
    assert_eq!((m.friction.static_friction, m.dampingf), (0.875, 0.1));
    assert_eq!((m.compliance_t, m.compliance_spinning), (2e-5, 4e-5));
    let ContactMaterial::Smc(m) = ContactMaterial::from_archive(archive("smc")).unwrap() else {
        panic!("SMC");
    };
    assert_eq!((m.friction.spinning_friction, m.kt), (0.046875, 1.2e5));
    assert_eq!((m.adhesion_s_perko, m.gt), (7., 21.));
    assert_eq!(
        ContactMaterial::from_archive(archive("nsc-default")),
        Some(ContactMaterial::Nsc(Default::default()))
    );
    assert_eq!(
        ContactMaterial::from_archive(archive("smc-default")),
        Some(ContactMaterial::Smc(Default::default()))
    );

    let data = ContactMaterialData::from_archive(archive("data")).unwrap();
    assert_eq!(
        [data.mu, data.cr, data.young, data.poisson],
        [0.35, 0.15, 3.5e8, 0.28]
    );
    assert_eq!([data.kn, data.gn, data.kt, data.gt], [1e5, 50., 3e5, 25.]);
    same("data", data.to_archive());

    let composite = CompositeNsc::from_archive(archive("composite-nsc")).unwrap();
    let nsc = ContactMaterial::from_archive(archive("nsc"));
    let Some(ContactMaterial::Nsc(a)) = nsc else {
        panic!("NSC");
    };
    let mut b = a;
    b.friction.static_friction = 0.9375;
    b.friction.rolling_friction = 0.125;
    b.cohesion = 2.5;
    let laws = CompositionLaws::default();
    assert_eq!(Some(composite), CompositeNsc::new(&laws, &a, &b));
    same("composite-nsc", composite.to_archive());

    let smc = CompositeSmc::default();
    same("composite-smc", smc.to_archive());
    assert!(smc.accepts_archive(archive("composite-smc")));
    assert!(!smc.accepts_archive(archive("composite-nsc")));
    same("strategy", strategy_to_archive(&laws));
    assert!(strategy_accepts_archive(&laws, archive("strategy")));
    assert!(!strategy_accepts_archive(&laws, archive("composite-smc")));
}

#[test]
fn refused_material_archives() {
    let refused = [
        edit("nsc", "\"cohesion\": 1.5,", ""),
        edit("nsc", "\"cohesion\"", "\"glue\""),
        edit("nsc", "\"cohesion\": 1.5", "\"cohesion\": -1.5"),
        edit("nsc", "\"cohesion\": 1.5", "\"cohesion\": 1e39"),
        edit("nsc", "\"cohesion\": 1.5", "\"cohesion\": \"1.5\""),
        edit("nsc", "MaterialNSC\": 0", "MaterialNSC\": 1"),
        edit("nsc", "\"cohesion\": 1.5", "\"cohesion\": 1.5,\"kn\": 1"),
        edit("smc", "\"poisson_ratio\": 0.35", "\"poisson_ratio\": 1.5"),
        archive("data").into(),
        archive("nsc")[..200].into(),
        String::new(),
        format!("{}{}", archive("nsc"), " ".repeat(2 << 20)),
    ];
    for text in refused {
        assert_eq!(ContactMaterial::from_archive(&text), None, "{text:.300}");
    }
    let Some(ContactMaterial::Nsc(mut m)) = ContactMaterial::from_archive(archive("nsc")) else {
        panic!("NSC");
    };
    m.cohesion = -1.;
    assert_eq!(ContactMaterial::Nsc(m).to_archive(), None);

    assert!(
        ContactMaterialData::from_archive(&edit("data", "\"gt\": 25", "\"gt\": 1e39")).is_none()
    );
    assert!(ContactMaterialData::from_archive(archive("nsc")).is_none());
    let infinite = ContactMaterialData {
        gt: f32::INFINITY,
        ..Default::default()
    };
    assert_eq!(infinite.to_archive(), None);

    let negative = edit(
        "composite-nsc",
        "\"complianceT\": 4e-05",
        "\"complianceT\": -4e-05",
    );
    assert_eq!(CompositeNsc::from_archive(&negative), None);
    assert_eq!(CompositeNsc::from_archive(archive("nsc")), None);
    let composite = CompositeNsc {
        compliance_t: -1.,
        ..Default::default()
    };
    assert_eq!(composite.to_archive(), None);
}

#[test]
fn contactable_archive_matches_cpp() {
    let mut body = Body::new(1., Vec3::ZERO).unwrap();
    same("contactable", body.contactable_to_archive());
    assert!(body.contactable_from_archive(archive("contactable")));
    let before = body.position;
    for text in [edit("contactable", "E\": 0", "E\": 1"), "{\"a\":{}}".into()] {
        assert!(!body.contactable_from_archive(&text));
    }
    assert_eq!(body.position, before);
}

/// Add the contact of the two balls of [world].
fn touch(container: &mut ContactContainer, world: &System) {
    let hit = Hit {
        a: 0,
        b: 1,
        contact: Contact {
            depth: 0.1,
            effective_radius: 0.25,
            normal: Vec3::X,
            point_a: Vec3::new(0.5, 0., 0.),
            point_b: Vec3::new(0.4, 0., 0.),
        },
    };
    container.begin_add_contact();
    assert_eq!(container.add_contact(world, 0.01, hit, None), Ok(true));
    container.end_add_contact();
    assert_eq!(container.num_contacts(), 1);
}

#[test]
fn container_archives_match_cpp() {
    let mut nsc = world();
    assert!(nsc.set_nsc(Some(Nsc::default())));
    let mut container = ContactContainer::new(&nsc).unwrap();
    touch(&mut container, &nsc);
    assert!(container.supports_checkpoint());
    let item = container
        .restore_archive(&mut nsc, archive("container-nsc"))
        .unwrap();
    let expected = ItemRecord {
        name: "contacts".into(),
        tag: 7,
        time: 0.125,
    };
    assert_eq!(item, expected);
    assert_eq!(nsc.nsc().unwrap().bounce_threshold, 0.375);
    same("container-nsc", container.to_archive(&nsc, &item));

    assert_eq!(container.num_contacts(), 0);
    touch(&mut container, &nsc);
    let refused = [
        edit(
            "container-nsc",
            "\"min_bounce_speed\": 0.375",
            "\"min_bounce_speed\": -1",
        ),
        edit("container-nsc", ",\"min_bounce_speed\": 0.375", ""),
        edit("container-nsc", "\"cameras\": [ ]", "\"cameras\": [ {} ]"),
        edit("container-nsc", "\"m_tag\": 7", "\"m_tag\": 7.5"),
        archive("container-smc").into(),
    ];
    for text in &refused {
        assert_eq!(container.restore_archive(&mut nsc, text), None, "{text}");
        assert_eq!(nsc.nsc().unwrap().bounce_threshold, 0.375);
        assert_eq!(container.num_contacts(), 1);
    }
    // The world and the container must have the same contact method.
    let mut smc = world();
    assert!(smc.set_smc(Some(Default::default())));
    let mut penalty = ContactContainer::new(&smc).unwrap();
    let item = penalty
        .restore_archive(&mut smc, archive("container-smc"))
        .unwrap();
    assert!(item.name.starts_with("_obj_") && item.tag == -1);
    same("container-smc", penalty.to_archive(&smc, &item));
    assert_eq!(penalty.to_archive(&nsc, &item), None);
    assert_eq!(
        penalty.restore_archive(&mut nsc, archive("container-smc")),
        None
    );
    assert!(penalty
        .restore_archive(&mut smc, archive("container-nsc"))
        .is_none());
}

#[test]
fn item_archives_match_cpp() {
    let nodes = ItemRecord::from_indexed_nodes_archive(archive("nodes")).unwrap();
    assert_eq!((nodes.name.as_str(), nodes.tag), ("mesh", 11));
    same("nodes", nodes.to_indexed_nodes_archive());
    assert_eq!(
        ItemRecord::from_indexed_nodes_archive(archive("particles")),
        None
    );
    let particles = ItemRecord::from_indexed_particles_archive(archive("particles")).unwrap();
    same("particles", particles.to_indexed_particles_archive());
    assert_eq!(
        ItemRecord::from_indexed_particles_archive(archive("nodes")),
        None
    );

    // ChPhysicsItem(): tag -1 and time 0; C++ names an object by its identifier.
    let item = ItemRecord::from_item_archive(archive("item")).unwrap();
    assert!(item.name.starts_with("_obj_"));
    let new = ItemRecord {
        name: item.name.clone(),
        ..ItemRecord::default()
    };
    assert_eq!(item, new);
    same("item", item.to_item_archive());
    assert_eq!(ItemRecord::from_item_archive(archive("nodes")), None);
    let near = ItemRecord::from_proximity_container_archive(archive("proximity")).unwrap();
    assert_eq!((near.name.as_str(), near.tag, near.time), ("near", 5, 0.));
    same("proximity", near.to_proximity_container_archive());
    let other = edit("proximity", "\"_version\": 1", "\"_version\": 2");
    for text in [&other, archive("item")] {
        assert_eq!(ItemRecord::from_proximity_container_archive(text), None);
    }

    // C++ writes a name without escapes, so a name that would need one is refused.
    for name in ["a\"b", "a\\b", "a\nb", &"a".repeat(4097)] {
        let item = ItemRecord {
            name: name.into(),
            ..ItemRecord::default()
        };
        assert_eq!(item.to_indexed_nodes_archive(), None, "{name:.10}");
    }
    let late = ItemRecord {
        time: f64::NAN,
        ..ItemRecord::default()
    };
    assert_eq!(late.to_indexed_nodes_archive(), None);
    let longest = ItemRecord {
        name: "ä".repeat(2048),
        ..ItemRecord::default()
    };
    let text = longest.to_indexed_nodes_archive().unwrap();
    assert_eq!(ItemRecord::from_indexed_nodes_archive(&text), Some(longest));

    let system = world();
    same("loads", system.loads_to_archive());
    assert!(system.loads_accept_archive(archive("loads")));
    assert!(!system.loads_accept_archive(archive("nodes")));
}

#[test]
fn feeder_archive_matches_cpp() {
    let mut world = world();
    let id = world.add_feeder(1).unwrap();
    let item = world.restore_feeder_archive(id, archive("feeder")).unwrap();
    assert_eq!((item.name.as_str(), item.tag), ("shaker", -3));
    let feeder = *world.feeder(id).unwrap();
    assert!(feeder.supports_checkpoint());
    let (frame, v, w) = feeder.vibration();
    assert_eq!(frame.position, Vec3::new(0.5, -0.25, 0.125));
    assert_eq!((v, w), (Vec3::new(1., 2., 3.), Vec3::new(-4., 5., -6.)));
    // The text has no feeder object, so the feeder keeps its own.
    assert_eq!(feeder.body(), 1);
    same("feeder", feeder.to_archive(&item));

    for text in [
        edit("feeder", "\"w_z\": -6", "\"w_z\": \"-6\""),
        edit("feeder", ",\"w_z\": -6", ""),
        edit("feeder", "\"e0\": 0.98", "\"e0\": 1.98"),
        archive("nodes").into(),
    ] {
        assert_eq!(world.restore_feeder_archive(id, &text), None, "{text}");
        assert_eq!(world.feeder(id), Some(&feeder));
    }
    assert_eq!(world.restore_feeder_archive(1, archive("feeder")), None);
}

/// A ball on a vibrating floor.
fn shaken() -> System {
    let mut world = System::new(Vec3::new(0., 0., -9.81));
    let mut floor = Body::cuboid(1., Vec3::new(0., 0., -0.5), Vec3::new(8., 8., 1.)).unwrap();
    floor.fixed = true;
    world.add_body(floor);
    let mut ball = Body::new(1., Vec3::new(0., 0., 0.4995)).unwrap();
    ball.radius = 0.5;
    world.add_body(ball);
    assert!(world.set_nsc(Some(Nsc::default())));
    for quirks in [false, true] {
        let id = world.add_feeder(0).unwrap();
        let frame = Frame::new(
            Vec3::new(0.5, -0.2, 0.1),
            Quat::from_axis_angle(Vec3::Z, 0.3),
        );
        let (v, w) = (Vec3::new(0.3, 0.1, 0.05), Vec3::new(0., 0., 0.5));
        world.set_feeder_vibration(id, frame, v, w).unwrap();
        world.set_feeder_compiled_quirks(id, quirks).unwrap();
    }
    world
}

#[test]
fn a_checkpoint_holds_the_feeders() {
    let mut world = shaken();
    for _ in 0..20 {
        world.step(1e-3).unwrap();
    }
    let bytes = world.checkpoint().unwrap();
    let mut copy = System::from_checkpoint(&bytes).unwrap();
    for id in 0..2 {
        assert_eq!(copy.feeder(id), world.feeder(id));
    }
    assert_eq!(copy.feeder(2), None);
    assert_eq!(copy.checkpoint(), Some(bytes.clone()));
    for _ in 0..50 {
        world.step(1e-3).unwrap();
        copy.step(1e-3).unwrap();
    }
    let (a, b) = (world.body(1).unwrap(), copy.body(1).unwrap());
    assert_eq!((a.position, a.velocity), (b.position, b.velocity));
    // The vibration moves the ball, so the equality above tests the record.
    assert!(a.velocity.norm() > 0.05, "{:?}", a.velocity);

    // A record that names a missing body, holds no feeder, or ends early is refused.
    let tag = bytes.windows(4).position(|w| w == b"FD01").unwrap();
    for (at, value) in [
        (tag + 4, 0),
        (tag + 4, 255),
        (tag + 8, 2),
        (tag + 12 + 104, 2),
    ] {
        let mut wrong = bytes.clone();
        wrong[at] = value;
        assert!(System::from_checkpoint(&wrong).is_none(), "{at} {value}");
    }
    assert!(System::from_checkpoint(&bytes[..tag + 60]).is_none());
}
