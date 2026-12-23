//! ChParserOpenSim stand-in joints and controller records against
//! src/tests/rust/parser-opensim-standin.sh: body reference frames, joint
//! types, stand-in flags, kinds and frames of decks with CustomJoint and an
//! unknown joint type, and the actuator demo decks with PrescribedController
//! records, and the decks of data/opensim with records that the C++ skips
//! (Rajagopal2015, ScapulothorachicJoint_Shoulder, dancing_dude,
//! newton_cradle). Frames agree within 1e-14 m and 1e-14 per quaternion
//! component; masses, inertias and mass centers are equal.
use chrono_rs::math::Frame;
use chrono_rs::opensim::{ActuatorLoad, Kind, Model};

const DECKS: [&str; 9] = [
    include_str!("../../data/opensim/triple_revolute.osim"),
    include_str!("../../data/opensim/test.osim"),
    include_str!("../../data/opensim/point-actuator.osim"),
    include_str!("../../data/opensim/torque-actuator.osim"),
    include_str!("parser-opensim-standin.osim"),
    include_str!("../../data/opensim/Rajagopal2015.osim"),
    include_str!("../../data/opensim/ScapulothorachicJoint_Shoulder.osim"),
    include_str!("../../data/opensim/dancing_dude.osim"),
    include_str!("../../data/opensim/newton_cradle.osim"),
];

fn rows(case: usize, kind: &str) -> Vec<Vec<String>> {
    include_str!("parser-opensim-standin.csv")
        .lines()
        .map(|l| l.split(',').map(str::to_owned).collect::<Vec<_>>())
        .filter(|f| f[0] == case.to_string() && f[1] == kind)
        .map(|f| f[2..].to_vec())
        .collect()
}

fn error(frame: Frame, want: &[String]) -> f64 {
    let n: Vec<f64> = want.iter().map(|s| s.parse().unwrap()).collect();
    let (p, q) = (frame.position, frame.rotation);
    [
        p.x - n[0],
        p.y - n[1],
        p.z - n[2],
        q.w - n[3],
        q.x - n[4],
        q.y - n[5],
        q.z - n[6],
    ]
    .iter()
    .fold(0f64, |m, d| m.max(d.abs()))
}

#[test]
fn standin_joints_match_the_cpp_report() {
    let mut largest = 0f64;
    for (case, deck) in DECKS.iter().enumerate() {
        // The C++ keeps the quaternion of a non-unit CustomJoint axis.
        let model = Model::parse_with(deck, true).unwrap_or_else(|| panic!("deck {case} refused"));
        let bodies = rows(case, "body");
        assert_eq!(bodies.len(), model.bodies.len(), "deck {case}");
        for (b, row) in model.bodies.iter().zip(&bodies) {
            assert_eq!(b.name, row[1]);
            largest = largest.max(error(b.reference, &row[2..]));
        }
        // Mass, principal moments, products of inertia and mass center; a
        // body of zero mass is fixed (the C++ keeps its default mass of 1).
        let masses = rows(case, "mass");
        assert_eq!(masses.len(), model.bodies.len(), "deck {case}");
        for (b, row) in model.bodies.iter().zip(&masses) {
            let n: Vec<f64> = row[1..].iter().map(|v| v.parse().unwrap()).collect();
            assert_eq!(n[0] == 1., b.mass == 0., "{}", b.name);
            if b.mass != 0. {
                let got = [
                    b.mass,
                    b.inertia.x,
                    b.inertia.y,
                    b.inertia.z,
                    b.products.x,
                    b.products.y,
                    b.products.z,
                    b.mass_center.x,
                    b.mass_center.y,
                    b.mass_center.z,
                ];
                for (g, w) in got.iter().zip(&n[1..]) {
                    assert_eq!(g, w, "{} of deck {case}", b.name);
                }
            }
        }
        let joints = rows(case, "joint");
        assert_eq!(joints.len(), model.joints.len(), "deck {case}");
        for (j, row) in model.joints.iter().zip(&joints) {
            assert_eq!(
                (j.name.as_str(), j.type_name.as_str()),
                (row[1].as_str(), row[2].as_str())
            );
            assert_eq!(u8::from(j.standin).to_string(), row[3], "{}", j.name);
            assert_eq!((j.kind as u8).to_string(), row[4], "{}", j.name);
            largest = largest.max(error(j.frame, &row[5..]));
        }
        let forces = rows(case, "force");
        assert_eq!(forces.len(), model.actuators.len());
        for (a, row) in model.actuators.iter().zip(&forces) {
            let kind = match a.load {
                ActuatorLoad::Point { .. } => "PointActuator",
                ActuatorLoad::Torque { .. } => "TorqueActuator",
            };
            assert_eq!((a.name.as_str(), kind), (row[1].as_str(), row[2].as_str()));
        }
    }
    assert!(largest <= 1e-14, "largest error {largest:e}");
    println!("largest frame error {largest:e}");
}

/// The records that ChParserOpenSim does not read are skipped and listed by
/// type and name: the constraints, the forces other than PointActuator and
/// TorqueActuator ("Unknown actuator type", ChParserOpenSim.cpp:300); a
/// repeated joint name keeps every joint, as the links of the C++ system.
#[test]
fn records_that_the_cpp_skips_are_skipped() {
    let count = |m: &Model, t: &str| m.skipped.iter().filter(|(k, _)| k == t).count();
    let rajagopal = Model::parse(DECKS[5]).unwrap();
    assert_eq!(count(&rajagopal, "CoordinateCouplerConstraint"), 2);
    assert_eq!(count(&rajagopal, "Millard2012EquilibriumMuscle"), 80);
    assert_eq!(rajagopal.ignored_coordinate_actuators.len(), 17);
    let shoulder = Model::parse(DECKS[6]).unwrap();
    assert_eq!(count(&shoulder, "PointConstraint"), 1);
    assert_eq!(count(&shoulder, "CoordinateLimitForce"), 5);
    let cradle = Model::parse(DECKS[8]).unwrap();
    assert!(cradle.joints.iter().all(|j| j.name == "sph1"));
    assert_eq!(cradle.joints.len(), 5);
    // Its coordinate names repeat in every joint: the actuators are skipped.
    assert_eq!(count(&cradle, "CoordinateActuator"), 2);
    // Each model builds a system with one body per record and one joint per link.
    for deck in &DECKS[5..] {
        let model = Model::parse(deck).unwrap();
        let world = model.system().unwrap();
        assert_eq!(world.bodies().len(), model.bodies.len());
        assert_eq!(world.joints.len(), model.joints.len());
    }
}

/// OpenSim normalizes a TransformAxis; QuatFromAngleAxis does not
/// (ChParserOpenSim.cpp:556). By default the stand-in frames of the shoulder
/// deck have unit quaternions; the compiled ones do not, and normalizing the
/// axes of the deck by hand gives the default frames.
#[test]
fn custom_joint_axes_are_normalized_by_default() {
    let deck = DECKS[6];
    let default = Model::parse(deck).unwrap();
    let compiled = Model::parse_with(deck, true).unwrap();
    // The rotations of the glenohumeral joint about axes of length 1 + 3e-5
    // enter the frame of the humerus (|q| - 1 = 2.4e-7 in the C++).
    let norm = |m: &Model, name: &str| {
        let b = m.bodies.iter().find(|b| b.name == name).unwrap();
        let q = b.reference.rotation;
        (q.w * q.w + q.x * q.x + q.y * q.y + q.z * q.z).sqrt()
    };
    assert!((norm(&default, "humerus") - 1.).abs() < 1e-14);
    assert!((norm(&compiled, "humerus") - 1.).abs() > 1e-7);
    let unit = |text: &str| -> String {
        let v: Vec<f64> = text
            .split_whitespace()
            .map(|x| x.parse().unwrap())
            .collect();
        let n = (v[0] * v[0] + v[1] * v[1] + v[2] * v[2]).sqrt();
        format!("{:?} {:?} {:?}", v[0] / n, v[1] / n, v[2] / n)
    };
    let mut fixed = String::new();
    for line in deck.split_inclusive('\n') {
        match line
            .trim()
            .strip_prefix("<axis>")
            .and_then(|r| r.strip_suffix("</axis>"))
        {
            Some(axis)
                if axis
                    .split_whitespace()
                    .any(|x| x.parse::<f64>().unwrap() != 0.) =>
            {
                fixed.push_str(&line.replace(axis, &unit(axis)));
            }
            _ => fixed.push_str(line),
        }
    }
    let by_hand = Model::parse_with(&fixed, true).unwrap();
    for (a, b) in default.bodies.iter().zip(&by_hand.bodies) {
        let (p, q) = (
            a.reference.position - b.reference.position,
            a.reference.rotation,
        );
        let r = b.reference.rotation;
        let e = [p.x, p.y, p.z, q.w - r.w, q.x - r.x, q.y - r.y, q.z - r.z];
        assert!(e.iter().all(|d| d.abs() < 1e-14), "{}", a.name);
    }
}

#[test]
fn controller_records_are_read_and_drive_nothing() {
    // The C++ reads no ControllerSet; the records stay with the model.
    // Each deck repeats the ControllerSet; the second one is empty.
    for (deck, value) in DECKS[2..4].iter().zip([9.8, 1.]) {
        let model = Model::parse(deck).unwrap();
        let [c] = model.controllers.as_slice() else {
            panic!()
        };
        assert_eq!(
            (c.type_name.as_str(), c.name.as_str()),
            ("PrescribedController", "prescribedcontroller_")
        );
        assert_eq!(
            (c.actuators.as_slice(), c.constants.as_slice()),
            (&["grav".to_owned()][..], &[Some(value)][..])
        );
    }
    // A controller of another type is kept by name.
    let other = DECKS[2]
        .replace(
            "<PrescribedController name=\"prescribedcontroller_\">",
            "<ToyController name=\"toy\">",
        )
        .replace("</PrescribedController>", "</ToyController>");
    let model = Model::parse(&other).unwrap();
    assert_eq!(
        (
            model.controllers[0].type_name.as_str(),
            model.controllers[0].actuators.len()
        ),
        ("ToyController", 0)
    );
}

#[test]
fn malformed_standins_are_refused() {
    let deck = DECKS[4];
    for (from, to) in [
        // A rotation axis of zero length.
        ("<axis>0 0 1</axis>\n\t\t\t\t\t\t\t\t\t<function>\n\t\t\t\t\t\t\t\t\t\t<Constant><value>0.3", "<axis>0 0 0</axis>\n\t\t\t\t\t\t\t\t\t<function>\n\t\t\t\t\t\t\t\t\t\t<Constant><value>0.3"),
        // A linear function with one coefficient.
        ("<coefficients> 3 0.5</coefficients>", "<coefficients> 3</coefficients>"),
        // A spline coordinate outside the knots.
        ("<default_value>0.4</default_value>", "<default_value>2.5</default_value>"),
        // A known joint type whose coordinate is translational.
        ("<FreeJoint name=\"free3\">", "<PinJoint name=\"free3\">"),
        // A name that is not a joint type.
        ("<FreeJoint name=\"free3\">", "<Free name=\"free3\">"),
    ] {
        assert_eq!(deck.matches(from).count(), 1, "{from}");
        let changed = deck.replace(from, to).replace("</FreeJoint>", &format!("</{}>", to.split([' ', '>']).next().unwrap().trim_start_matches('<')));
        let changed = if from.starts_with("<FreeJoint") { changed } else { deck.replace(from, to) };
        assert!(Model::parse(&changed).is_none(), "{to}");
    }
    // A function type that the parser does not know skips its axis.
    let skipped = deck.replace(
        "<LinearFunction><coefficients> 3 0.5</coefficients></LinearFunction>",
        "<PiecewiseLinearFunction><x>0 1</x><y>0 1</y></PiecewiseLinearFunction>",
    );
    let (a, b) = (Model::parse(deck).unwrap(), Model::parse(&skipped).unwrap());
    let shift = b.bodies[2].reference.position - a.bodies[2].reference.position;
    assert!(shift.norm() > 0.1, "the skipped translation moves the body");
    let model = Model::parse(deck).unwrap();
    assert_eq!(
        model.joints.iter().map(|j| j.kind).collect::<Vec<_>>(),
        [Kind::Ball; 3]
    );
}
