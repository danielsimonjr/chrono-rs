//! ChParserOpenSim stand-in joints and controller records against
//! src/tests/rust/parser-opensim-standin.sh: body reference frames, joint
//! types, stand-in flags, kinds and frames of decks with CustomJoint and an
//! unknown joint type, and the actuator demo decks with PrescribedController
//! records. Frames agree within 1e-12 m and 1e-12 per quaternion component.
use chrono_rs::math::Frame;
use chrono_rs::opensim::{ActuatorLoad, Kind, Model};

const DECKS: [&str; 5] = [
    include_str!("../../data/opensim/triple_revolute.osim"),
    include_str!("../../data/opensim/test.osim"),
    include_str!("../../data/opensim/point-actuator.osim"),
    include_str!("../../data/opensim/torque-actuator.osim"),
    include_str!("parser-opensim-standin.osim"),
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
        let model = Model::parse(deck).unwrap_or_else(|| panic!("deck {case} refused"));
        let bodies = rows(case, "body");
        assert_eq!(bodies.len(), model.bodies.len(), "deck {case}");
        for (b, row) in model.bodies.iter().zip(&bodies) {
            assert_eq!(b.name, row[1]);
            largest = largest.max(error(b.reference, &row[2..]));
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
    assert!(largest <= 1e-12, "largest error {largest:e}");
    println!("largest frame error {largest:e}");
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
        // A rotation axis that is not a unit vector.
        ("<axis>0 0 1</axis>\n\t\t\t\t\t\t\t\t\t<function>\n\t\t\t\t\t\t\t\t\t\t<Constant><value>0.3", "<axis>0 0 2</axis>\n\t\t\t\t\t\t\t\t\t<function>\n\t\t\t\t\t\t\t\t\t\t<Constant><value>0.3"),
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
