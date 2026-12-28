//! The files of ChCheckpointASCII against src/tests/rust/io-checkpoint-ascii.sh, which describes the table.
//! Tolerance, declared before the comparison: the text is equal byte for byte and every value to the bit.
use chrono_rs::{
    chrono_checkpoint::{BodyState, ComponentCheckpoint},
    chrono_io::{
        checkpoint::{
            Checkpoint, Components, Error, Format, Item, Motor, RotMotor, RotSpring, SystemState,
            Type,
        },
        checkpoint_block::{CheckpointEntry, CheckpointWriter},
    },
    math::{Quat, Vec3},
};

const TABLE: &str = include_str!("io-checkpoint-ascii.txt");

fn case(name: &str) -> &'static str {
    let head = format!("@ {name}\n");
    let start = TABLE.find(&head).unwrap() + head.len();
    let end = TABLE[start..].find("@ ").map_or(TABLE.len(), |n| start + n);
    &TABLE[start..end]
}

fn message(name: &str) -> &'static str {
    let line = case("errors")
        .lines()
        .find(|l| l.split(' ').next() == Some(name));
    &line.unwrap()[name.len() + 1..]
}

fn open(kind: Type, text: &str) -> Checkpoint {
    let mut file = Checkpoint::new(kind, false);
    file.read_file(text).unwrap();
    file
}

fn load(text: &str) -> Result<SystemState, Error> {
    let mut file = open(Type::System, text);
    let [np, nv] = file.counts();
    file.load_state(np, nv)
}

#[test]
fn system_files_are_equal_byte_for_byte() {
    // The rows of the mixed scene: three revolute joints, the rotation motors, the linear motors with
    // their driveline shafts, gear and pulley, and the two shaft couples.
    let mixed = 3 * 5 + (6 + 6 + 7) + (6 + 6 + 8) + 2 + 2;
    for (name, np, nc, stepper) in [
        ("system-start", 35, 11, 7),
        ("system-rigid", 35, 11, 7),
        ("system-newmark", 21, 2, 11),
        ("system-hht", 21, 2, 12),
        ("system-springs", 14, 5, 7),
        ("system-mixed", 85, mixed, 7),
        ("old-states", 35, 0, -1),
        ("old-internal", 35, 0, -1),
    ] {
        let text = case(name);
        let file = open(Type::System, text);
        assert_eq!(file.kind(), Type::System);
        assert_eq!(file.counts()[0], np, "{name}");
        let state = load(text).unwrap();
        assert_eq!([state.x.len(), state.v.len()], file.counts());
        let history = state.internal.as_ref().and_then(|i| i.history.as_ref());
        assert_eq!(state.internal.is_some(), name != "old-states");
        assert_eq!(history.is_some(), !name.starts_with("old"));
        if let Some(h) = history {
            assert_eq!(
                (h.multipliers.len(), h.timestepper),
                (nc, stepper),
                "{name}"
            );
        }
        let mut again = Checkpoint::new(Type::System, false);
        again.set_time(file.time()).unwrap();
        again.save_state(&state).unwrap();
        assert_eq!(again.write_file(), text, "{name}");
    }
    // The step size and the success count of HHT.
    let hht = load(case("system-hht")).unwrap();
    let stepper = hht.internal.unwrap().history.unwrap().stepper;
    assert_eq!(stepper.entries().len(), 2);
    assert_ne!(stepper.entries()[0], CheckpointEntry::Number(1e6));
}

fn words(line: &str) -> Vec<f64> {
    line.split(' ')
        .skip(1)
        .map(|w| w.parse().unwrap())
        .collect()
}

fn zero_block(n: usize) -> CheckpointWriter {
    CheckpointWriter::from_entries(vec![CheckpointEntry::Number(0.); n]).unwrap()
}

/// The components of the generator with other states.
fn components(spring_states: usize) -> Components {
    let body = BodyState::new(
        Vec3::ZERO,
        Quat::new(1., 0., 0., 0.),
        Vec3::ZERO,
        Vec3::ZERO,
    );
    Components {
        bodies: vec![body.unwrap(); 11],
        shafts: vec![[0.; 2]; 4],
        joints: [0, 0, 0, 33, 32].map(zero_block).to_vec(),
        couples: vec![None, Some(0.)],
        lin_springs: vec![vec![0.; spring_states], vec![]],
        rot_springs: vec![RotSpring::default()],
        body_body_loads: 1,
        lin_motors: vec![
            Motor::Speed(0.),
            Motor::Other,
            Motor::Driveline {
                pos: [0.; 3],
                speed: [0.; 3],
            },
        ],
        rot_motors: [
            Motor::Speed(0.),
            Motor::Other,
            Motor::Driveline {
                pos: [0.; 2],
                speed: [0.; 2],
            },
        ]
        .map(|state| RotMotor { state, angle: 0. })
        .to_vec(),
        items: vec![
            Item {
                x: vec![0.; 2],
                v: vec![0.; 2],
                acceleration: vec![0.; 2],
                ..Default::default()
            },
            Item::default(),
        ],
    }
}

fn load_every(text: &str, target: &mut Components) -> Result<(), Error> {
    open(Type::Component, text).load_components(target)
}

#[test]
fn component_files_are_equal_byte_for_byte() {
    let text = case("component-every");
    let mut c = components(1);
    load_every(text, &mut c).unwrap();
    let mut again = Checkpoint::new(Type::Component, false);
    again.set_time(open(Type::Component, text).time()).unwrap();
    again.save_components(&c).unwrap();
    assert_eq!(again.write_file(), text);
    assert_eq!(again.counts(), [92, 77]);

    // The values of the getters, by the name of the member.
    let row = |name: &str| {
        let line = case("values-component").lines();
        words(line.clone().find(|l| l.starts_with(name)).unwrap())
    };
    assert_eq!(c.shafts.as_flattened(), row("shafts"));
    assert_eq!(c.lin_springs[0], row("tsda"));
    let spring = c.rot_springs[0];
    assert_eq!(spring.turns, -1);
    let angle = spring.last_angle + std::f64::consts::TAU * spring.turns as f64;
    assert_eq!(angle, row("rsda")[0]);
    let angles: Vec<f64> = c.rot_motors.iter().map(|m| m.angle).collect();
    let rotation = row("rotation");
    assert_eq!(angles, rotation[..3]);
    let Motor::Driveline { pos, speed } = c.rot_motors[2].state else {
        panic!()
    };
    assert_eq!([pos[0], speed[0], pos[1], speed[1]], rotation[3..]);
    let Motor::Driveline { pos, speed } = c.lin_motors[2] else {
        panic!()
    };
    let linear = [pos[0], speed[0], pos[1], speed[1], pos[2], speed[2]];
    assert_eq!(linear, row("linear")[..]);
    // The states of a ChExternalDynamicsODE are velocities; its positions stay zero.
    assert_eq!(c.items[0].v, row("odes"));
    assert_eq!(c.items[0].x, [0.; 2]);

    // One list after another.
    let mut read = open(Type::Component, text);
    let mut write = Checkpoint::new(Type::Component, false);
    write.set_time(read.time()).unwrap();
    let mut d = components(1);
    read.load_bodies(&mut d.bodies).unwrap();
    write.save_bodies(&d.bodies).unwrap();
    read.load_shafts(&mut d.shafts).unwrap();
    write.save_shafts(&d.shafts).unwrap();
    read.load_joints(&mut d.joints).unwrap();
    write.save_joints(&d.joints).unwrap();
    read.load_couples(&mut d.couples).unwrap();
    write.save_couples(&d.couples).unwrap();
    read.load_lin_springs(&mut d.lin_springs).unwrap();
    write.save_lin_springs(&d.lin_springs).unwrap();
    read.load_rot_springs(&mut d.rot_springs).unwrap();
    write.save_rot_springs(&d.rot_springs).unwrap();
    read.load_body_body_loads(d.body_body_loads).unwrap();
    write.save_body_body_loads(d.body_body_loads).unwrap();
    read.load_lin_motors(&mut d.lin_motors).unwrap();
    write.save_lin_motors(&d.lin_motors).unwrap();
    read.load_rot_motors(&mut d.rot_motors).unwrap();
    write.save_rot_motors(&d.rot_motors).unwrap();
    read.load_items(&mut d.items).unwrap();
    write.save_items(&d.items).unwrap();
    assert_eq!(write.write_file(), text);
    assert_eq!(d, c);

    // No component: only the line of the joints.
    let mut none = Checkpoint::new(Type::Component, false);
    none.initialize();
    none.set_time(0.1).unwrap();
    none.save_components(&Components::default()).unwrap();
    assert_eq!(none.write_file(), case("component-empty"));
    load_every(case("component-empty"), &mut Components::default()).unwrap();
}

#[test]
fn the_states_of_a_spring_are_on_one_line() {
    let compiled = case("component-two-states");
    let mut c = components(2);
    load_every(compiled, &mut c).unwrap();
    assert_eq!(c.lin_springs[0].len(), 2);
    let write = |quirks| {
        let mut file = Checkpoint::new(Type::Component, quirks);
        file.set_time(open(Type::Component, compiled).time())
            .unwrap();
        file.save_components(&c).unwrap();
        file.write_file()
    };
    assert_eq!(write(true), compiled);
    let own = write(false);
    let [a, b] = [c.lin_springs[0][0], c.lin_springs[0][1]];
    let line = |v: f64| chrono_rs::cxx_text::general(v, 17);
    assert!(own.contains(&format!("\n{} {} \n", line(a), line(b))));
    let mut read = components(2);
    load_every(&own, &mut read).unwrap();
    assert_eq!(read, c);
    // C++ fails on its own file.
    assert_ne!(message("two-states"), "none");
    let mut file = Checkpoint::new(Type::Component, true);
    file.read_file(compiled).unwrap();
    assert!(file.load_components(&mut components(2)).is_err());
}

#[test]
fn single_values() {
    let text = case("component-values");
    let mut file = Checkpoint::new(Type::Component, false);
    file.set_time(-2.5).unwrap();
    for v in [1. / 3., -0., 1e300] {
        file.save_double(v).unwrap();
    }
    file.save_integer(-2147483647).unwrap();
    file.save_vector(&[1.5, -2e-7, 1. / 7.]).unwrap();
    file.save_vector(&[]).unwrap();
    let v = Vec3::new(0.1, 1e-300, 3.);
    let q = Quat::new(0.5, -0.5, 0.1, 1e22);
    file.save_vec3(v).unwrap();
    file.save_quat(q).unwrap();
    assert_eq!(file.write_file(), text);
    let mut file = open(Type::Component, text);
    assert_eq!(file.time(), -2.5);
    assert_eq!(file.load_double(), Ok(1. / 3.));
    assert_eq!(file.load_double().unwrap().to_bits(), (-0_f64).to_bits());
    assert_eq!(file.load_double(), Ok(1e300));
    // A refused load stays on its line.
    assert_eq!(file.load_vec3(), Err(Error::Line));
    assert_eq!(file.load_integer(), Ok(-2147483647));
    assert_eq!(file.load_vector(2), Err(Error::Line));
    assert_eq!(file.load_vector(3), Ok(vec![1.5, -2e-7, 1. / 7.]));
    assert_eq!(file.load_vector(0), Ok(vec![]));
    assert_eq!(file.load_vec3(), Ok(v));
    assert_eq!(file.load_quat(), Ok(q));
    assert_eq!(file.load_double(), Err(Error::Line));
    assert_eq!(file.save_double(f64::NAN), Err(Error::Value));
    assert_eq!(file.set_time(f64::INFINITY), Err(Error::Value));
    assert_eq!(file.time(), -2.5);
}

#[test]
fn refused_files_have_the_messages_of_cpp_and_change_nothing() {
    let every = case("component-every");
    let cut = |n: usize| {
        let lines: Vec<&str> = every.lines().collect();
        lines[..lines.len() - n].join("\n") + "\n"
    };
    let refuse = |name: &str, text: &str, change: &dyn Fn(&mut Components)| {
        let mut c = components(1);
        change(&mut c);
        let before = c.clone();
        let mut file = open(Type::Component, text);
        let error = file.load_components(&mut c).unwrap_err();
        assert_eq!(error.to_string(), message(name), "{name}");
        assert_eq!(c, before, "{name}");
        // The file is at its first line again.
        let mut bodies = c.bodies.clone();
        file.load_bodies(&mut bodies).unwrap();
        assert_ne!(bodies, c.bodies);
    };
    let same = |_: &mut Components| {};
    refuse("missing-item", &cut(1), &same);
    refuse("missing-motor", &cut(3), &same);
    refuse("missing-rsda", &cut(10), &same);
    refuse("missing-joints", &cut(13), &same);
    refuse("item-size", every, &|c| c.items.swap(0, 1));
    refuse("joint-kind", every, &|c| c.joints.swap(0, 3));

    let rigid = case("system-rigid");
    let mut file = open(Type::System, rigid);
    let error = file.load_state(21, 18).unwrap_err();
    assert_eq!(error.to_string(), message("states"));
    assert!(file.load_state(35, 30).is_ok());
    let short = rigid[..rigid.trim_end().rfind(' ').unwrap()].to_owned() + "\n";
    assert_eq!(load(&short).unwrap_err().to_string(), message("truncated"));
    let mut wrong = Checkpoint::new(Type::System, false);
    let error = wrong.read_file(every).unwrap_err();
    assert_eq!(error.to_string(), message("file-type"));
    assert_eq!(
        wrong.save_double(1.).unwrap_err().to_string(),
        message("not-component")
    );
    let error = Checkpoint::new(Type::Component, false).load_double();
    assert_eq!(error.unwrap_err().to_string(), message("not-open"));
    assert_ne!(message("unsupported-item"), "none");
    let unsupported = Error::Unsupported("System".to_owned());
    assert_eq!(unsupported.to_string(), message("unsupported-system"));
    assert_eq!(Error::Constraints.to_string(), message("constraints"));
    let names = [
        Format::Ascii.name(),
        Type::System.name(),
        Type::Component.name(),
    ];
    assert_eq!(names, ["format", "system", "component"].map(message));
}

#[test]
fn a_reused_reader_replaces_the_header_and_payload_together() {
    let mut system = Checkpoint::new(Type::System, false);
    for name in ["system-start", "system-rigid", "system-start"] {
        let text = case(name);
        system.read_file(text).unwrap();
        assert!(system.read_file("SYSTEM\n99\n1\n").is_err());
        assert_eq!(system.time(), open(Type::System, text).time());
        assert_eq!(system.load_state(35, 30), load(text));
        assert_eq!(system.rest(), Some(""));
    }

    let a = case("component-every");
    let mut changed = components(1);
    load_every(a, &mut changed).unwrap();
    changed.bodies[0].position.x = 9.;
    changed.shafts[0] = [2., -4.];
    changed.rot_springs[0].turns = 5;
    let mut writer = Checkpoint::new(Type::Component, false);
    writer.set_time(2.25).unwrap();
    writer.save_components(&changed).unwrap();
    let b = writer.write_file();
    let mut reader = Checkpoint::new(Type::Component, false);
    let mut loaded = components(1);
    for text in [a, b.as_str(), a] {
        reader.read_file(text).unwrap();
        for bad in [
            "COMPONENT\n99\n1\n",
            "COMPONENT\n99\n1 0\n",
            "COMPONENT\n1e-400\n0 0\n1 0\n",
        ] {
            assert!(reader.read_file(bad).is_err());
        }
        assert_eq!(reader.time(), open(Type::Component, text).time());
        let mut expected = components(1);
        load_every(text, &mut expected).unwrap();
        reader.load_components(&mut loaded).unwrap();
        assert_eq!(loaded, expected);
        assert_eq!(reader.rest(), Some(""));
    }
}

#[test]
fn shaft_fields_are_separate_finite_numbers() {
    for row in ["1-2", "1+2", "1.5.2", "1 1e-400", "1e400 2"] {
        let text = format!("COMPONENT\n0\n1 1\n{row}\n1 0\n");
        let mut reader = open(Type::Component, &text);
        let mut shafts = [[7., -4.]];
        assert!(reader.load_shafts(&mut shafts).is_err(), "{row}");
        assert_eq!(shafts, [[7., -4.]]);
    }
    let mut reader = open(
        Type::Component,
        "COMPONENT\n+5e-324\n1 1\n-5e-324 0e-400\n1 0\n",
    );
    let mut shafts = [[0., 0.]];
    reader.load_shafts(&mut shafts).unwrap();
    assert_eq!(reader.time(), f64::from_bits(1));
    assert_eq!(shafts, [[-f64::from_bits(1), 0.]]);
}

#[test]
fn malformed_joint_blocks_are_rejected_before_loading() {
    for line in ["1 0junk", "1 0 999", "bad", "4 1 0 1 x123", "4 1 0 1 x1g"] {
        let text = format!("COMPONENT\n0\n0 0\n{line}\n");
        let mut reader = open(Type::Component, &text);
        let mut joint = CheckpointWriter::default();
        joint.write_bytes(&[0xab]).unwrap();
        let mut joints = [joint.clone()];
        let err = reader.load_joints(&mut joints).unwrap_err();
        assert_eq!(err.to_string(), "Malformed checkpoint data block", "{line}");
        assert_eq!(joints, [joint]);
        assert_eq!(reader.rest(), Some(&text["COMPONENT\n0\n0 0\n".len()..]));
    }
}

#[test]
fn malformed_text_and_values_are_refused() {
    let rigid = case("system-rigid");
    for text in [
        "",
        "SYSTEM",
        "SYSTEM 2\n0\n0 0\n",
        "SYSTEM\nx\n0 0\n",
        "SYSTEM\ninf\n0 0\n",
        "SYSTEM\n0\n-1 0\n",
        "SYSTEM\n0\n1\n",
        "SYSTEM\n0\n1 2 3\n",
        "SYSTEM é\n0\n0 0\n",
    ] {
        let mut file = Checkpoint::new(Type::System, false);
        assert!(file.read_file(text).is_err(), "{text}");
        assert_eq!(file.load_state(0, 0), Err(Error::NotOpen));
    }
    // A count in the file never sizes an allocation: the target gives it.
    let mut file = open(Type::System, "SYSTEM\n0\n99999999999999 7\n");
    assert_eq!(file.load_state(35, 30), Err(Error::States));
    assert!(file.load_state(99999999999999, 7).is_err());
    assert_eq!(load("SYSTEM\n0\n1 0\nnan \n \n"), Err(Error::Value));
    assert_eq!(load("SYSTEM\n0\n1 0\n1x \n \n"), Err(Error::Line));
    assert!(load("SYSTEM\n0\n1 0\n1 \n \n").is_ok());

    let state = load(rigid).unwrap();
    let mut file = Checkpoint::new(Type::System, false);
    let mut bad = state.clone();
    bad.internal.as_mut().unwrap().acceleration.pop();
    assert_eq!(file.save_state(&bad), Err(Error::Accelerations));
    let mut bad = state;
    bad.internal.as_mut().unwrap().acceleration[3] = f64::INFINITY;
    assert_eq!(file.save_state(&bad), Err(Error::Value));
    assert_eq!(file.write_file(), "SYSTEM\n0\n0 0\n");

    // A system without coordinates.
    file.save_state(&SystemState::default()).unwrap();
    assert_eq!(load(&file.write_file()), Ok(SystemState::default()));

    // A second file replaces the first.
    let mut file = open(Type::System, rigid);
    file.read_file(case("system-hht")).unwrap();
    assert_eq!(
        file.load_state(21, 18).unwrap(),
        load(case("system-hht")).unwrap()
    );

    // The largest text and one byte more.
    let limit = chrono_rs::chrono_io::checkpoint::MAX_BYTES;
    let mut text = "COMPONENT\n0\n0 0\n".to_owned();
    text.extend(std::iter::repeat_n(' ', limit - text.len() - 1));
    text.push('\n');
    let mut file = Checkpoint::new(Type::Component, false);
    assert!(file.read_file(&text).is_ok());
    text.push('\n');
    assert_eq!(file.read_file(&text), Err(Error::Value));
}

/// Numbers of the blocks that no save writes: not finite, no whole number or out of the range of the C++ `int`.
#[test]
fn block_numbers_that_no_save_writes_are_refused() {
    let load = |line: &str, c: &Components| {
        let mut file = open(Type::Component, &format!("COMPONENT\n0\n0 0\n{line}\n"));
        let mut target = c.clone();
        let result = if !c.rot_springs.is_empty() {
            file.load_rot_springs(&mut target.rot_springs)
        } else if !c.rot_motors.is_empty() {
            file.load_rot_motors(&mut target.rot_motors)
        } else if !c.joints.is_empty() {
            file.load_joints(&mut target.joints)
        } else {
            file.load_items(&mut target.items)
        };
        assert!(result.is_ok() || target == *c, "{line}");
        result
    };
    let none = Components::default;
    let spring = Components {
        rot_springs: vec![RotSpring::default()],
        ..none()
    };
    let motor = Components {
        rot_motors: vec![RotMotor::default()],
        ..none()
    };
    let joint = Components {
        joints: vec![zero_block(1)],
        ..none()
    };
    let item = Components {
        items: vec![Item {
            x: vec![0.],
            v: vec![0.],
            acceleration: vec![0.],
            multipliers: vec![0.],
            internal: zero_block(1),
        }],
        ..none()
    };
    for (line, c) in [
        ("2 3 V", &spring),
        ("1 V", &motor),
        ("4 1 0 1 V", &joint),
        ("14 1 1 V 1 1 0 1 1 0 1 1 0 1 0", &item),
        ("14 1 1 0 1 1 V 1 1 0 1 1 0 1 0", &item),
        ("14 1 1 0 1 1 0 1 1 V 1 1 0 1 0", &item),
        ("14 1 1 0 1 1 0 1 1 0 1 1 V 1 0", &item),
        ("14 1 1 0 1 1 0 1 1 0 1 1 0 1 V", &item),
    ] {
        assert_eq!(load(&line.replace('V', "0.5"), c), Ok(()), "{line}");
        for bad in ["nan", "inf", "-infinity", "1e400", "1e-400", "0x1", "x01"] {
            assert!(load(&line.replace('V', bad), c).is_err(), "{line} {bad}");
        }
    }
    for turns in ["0.5", "-0.5", "nan", "2147483648", "-2147483649", "1e300"] {
        assert!(load(&format!("2 {turns} 0"), &spring).is_err(), "{turns}");
    }
    for turns in ["2147483647", "-2147483648"] {
        assert_eq!(load(&format!("2 {turns} 0"), &spring), Ok(()));
    }
    // A plain line: a number below the least one of a double is lost.
    assert!(one_double("1e-400").is_err() && one_double("0e-400").is_ok());
}

#[test]
fn a_line_without_its_end_is_refused() {
    // It can lack digits. C++ reads it.
    let text = "COMPONENT\n0\n0 0\n1.25";
    let mut file = Checkpoint::new(Type::Component, false);
    assert_eq!(file.read_file(text), Err(Error::Line));
    let mut file = Checkpoint::new(Type::Component, true);
    file.read_file(text).unwrap();
    assert_eq!(file.load_double(), Ok(1.25));
}

fn one_double(number: &str) -> Result<f64, Error> {
    open(Type::Component, &format!("COMPONENT\n0\n0 0\n{number}\n")).load_double()
}

/// The records that the page exchanges: every refusal is an error, not a stop.
#[test]
fn records_with_other_numbers_are_refused() {
    use chrono_rs::{chrono_io::checkpoint_record::call, json::Value};
    let run = |options: &str, text: &str| call(&Value::parse(options).unwrap(), text);
    let load = r#"{"type":"COMPONENT","method":"LoadRotSprings","value":{"rsdas":[{"turns":0,"lastAngle":0}]}}"#;
    assert!(matches!(run(load, "2 1 0.5\n"), Some(Ok(_))));
    for text in ["2 0 inf\n", "2 0 nan\n", "2 nan 0\n"] {
        assert!(matches!(run(load, text), Some(Err(_))), "{text}");
    }
    for value in ["[-1,0]", "[0.5,0]", "[1e300,0]", "[0,-0.5]"] {
        let options = format!(r#"{{"type":"SYSTEM","method":"LoadState","value":{value}}}"#);
        assert!(!matches!(run(&options, "\n\n"), Some(Ok(_))), "{value}");
    }
}

#[test]
fn the_component_checkpoint_of_bodies_and_shafts_writes_the_same_numbers() {
    let every: Vec<&str> = case("component-every").lines().collect();
    let text = format!(
        "COMPONENT\n{}\n81 70\n{}\n1 0\n",
        every[1],
        every[3..18].join("\n")
    );
    let state = ComponentCheckpoint::parse(&text).unwrap();
    assert_eq!((state.bodies.len(), state.shafts.len()), (11, 4));
    assert_eq!(state.to_ascii().unwrap(), text);
}

/// An item may have more coordinates than speeds, as a body has. Each adds to its own count.
#[test]
fn items_count_coordinates_and_speeds_apart() {
    let item = Item {
        x: vec![1., 0., 0.],
        v: vec![0.5, 0.25],
        acceleration: vec![2., 3.],
        ..Default::default()
    };
    let mut file = Checkpoint::new(Type::Component, false);
    file.save_items(&[item.clone(), item]).unwrap();
    assert_eq!(file.counts(), [6, 4]);
}

#[test]
fn empty_individual_list_is_distinct_from_a_complete_component_save() {
    let mut file = Checkpoint::new(Type::Component, false);
    file.save_bodies(&[]).unwrap();
    let mut read = open(Type::Component, &file.write_file());
    read.load_bodies(&mut []).unwrap();
    assert!(read.load_components(&mut Components::default()).is_err());
    assert_eq!(read.rest(), Some(""));
}
