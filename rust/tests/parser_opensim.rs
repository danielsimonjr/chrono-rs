//! Versions, frame convention and dynamics from the actual ChParserOpenSim
//! in src/tests/rust/parser-opensim.sh. The demo does not enable actuators.
use chrono_rs::{
    math::{Frame, Vec3},
    opensim::{Kind, Model},
    solver::ChronoPsor,
};

const DOUBLE: &str = include_str!("../../data/opensim/double_pendulum.osim");
const SPHERICAL: &str = include_str!("../../data/opensim/spherical_revolute.osim");
const OFFSET: &str = include_str!("parser-opensim.osim");

fn check(a: &[f64], b: &[f64]) {
    assert_eq!(a.len(), b.len());
    for (x, y) in a.iter().zip(b) {
        assert!((x - y).abs() < 1e-11, "{x} vs {y}");
    }
}

fn vector(v: Vec3, row: &[f64]) {
    check(&[v.x, v.y, v.z], row);
}

fn pose(f: Frame, row: &[f64]) {
    vector(f.position, &row[..3]);
    let q = f.rotation;
    check(&[q.w, q.x, q.y, q.z], &row[3..]);
}

#[test]
fn matches_chrono_joint_frames_and_motion() {
    let mut csv = include_str!("parser-opensim.csv").lines();
    for (case, xml) in [DOUBLE, SPHERICAL, OFFSET].into_iter().enumerate() {
        let model = Model::parse(xml).unwrap_or_else(|| panic!("case {case}"));
        assert_eq!(model.bodies.len(), 3);
        assert_eq!(model.joints.len(), 2);
        assert_eq!(model.bodies[0].name, "ground");
        if case == 0 {
            assert_eq!(model.ignored_coordinate_actuators, ["Torq1", "Torq2"]);
        } else {
            assert!(model.ignored_coordinate_actuators.is_empty());
        }
        let mut world = model.system().unwrap();
        assert!(world.set_chrono_psor_settings(ChronoPsor {
            max_iterations: 2048,
            ..Default::default()
        }));
        for step in 0..=16 {
            if step > 0 {
                world.step(0.001).unwrap();
            }
            for (i, body) in world.bodies().iter().enumerate() {
                let row: Vec<f64> = csv
                    .next()
                    .unwrap()
                    .split(',')
                    .map(|x| x.parse().unwrap())
                    .collect();
                assert_eq!(row.len(), 44);
                check(
                    &[
                        case as f64,
                        step as f64,
                        i as f64,
                        world.time(),
                        world.bodies().len() as f64,
                        world.joints.len() as f64,
                        0.,
                    ],
                    &row[..7],
                );
                vector(world.gravity, &row[7..10]);
                check(&[f64::from(body.fixed), body.mass()], &row[10..12]);
                vector(model.bodies[i].inertia, &row[12..15]);
                if !body.fixed {
                    vector(body.inertia, &row[12..15]);
                }
                pose(Frame::new(body.position, body.orientation), &row[15..22]);
                pose(body.reference_moving_frame().frame, &row[22..29]);
                vector(body.velocity, &row[29..32]);
                vector(body.angular_velocity, &row[32..35]);
                if let Some(j) = model.joints.iter().find(|j| j.child == i) {
                    check(&[j.parent as f64, j.kind as u8 as f64], &row[35..37]);
                    let local = model.bodies[j.parent].reference.inverse() * j.frame;
                    let parent = world.bodies()[j.parent].reference_moving_frame().frame;
                    pose(parent * local, &row[37..44]);
                } else {
                    assert_eq!(i, 0);
                    check(&[-1., -1.], &row[35..37]);
                    pose(Frame::IDENTITY, &row[37..44]);
                }
            }
        }
    }
    assert_eq!(csv.next(), None);
}

#[test]
fn transformed_references_remain_distinct_from_mass_centers() {
    let model = Model::parse(OFFSET).unwrap();
    assert_eq!(model.joints[0].kind, Kind::Universal);
    assert_eq!(model.joints[1].kind, Kind::Weld);
    let world = model.system().unwrap();
    for (segment, body) in model.bodies.iter().zip(world.bodies()).skip(1) {
        assert!((body.position - segment.reference.position).norm() > 0.25);
        let offset = segment.reference.inverse_transform_point(body.position);
        assert!((offset - segment.mass_center).norm() < 1e-14);
    }
}

#[test]
fn reject_unsupported_physics_and_inconsistent_trees() {
    for (a, b) in [
        ("30000", "40000"),
        ("meters", "millimeters"),
        ("<mass>1</mass>", "<mass>-1</mass>"),
        ("<mass>1</mass>", "<mass>1e-320</mass>"),
        ("<inertia_xx>1", "<inertia_xx>1e-320"),
        ("<inertia_xy>0", "<inertia_xy>1e-500"),
        ("<gravity>", r#"<gravity units="cm/s2">"#),
        (r#"name="pin1""#, r#"name="pin1" reverse="true""#),
        (r#"name="Torq2""#, r#"name="Torq1""#),
        ("<mass>1</mass>", "<mass>1</mass><mass>2</mass>"),
        ("<inertia_xz>0", "<inertia_xz>.125"),
        ("<gravity> 0", "<gravity> NaN"),
        ("<location>0 0.5 0", "<location>0 0.5"),
        ("<parent_body>ground", "<parent_body>rod2"),
        ("name=\"rod2\"", "name=\"rod1\""),
        ("PinJoint", "CustomJoint"),
        ("<reverse>false", "<reverse>true"),
        ("<default_value>-0.78539816", "<default_value>Inf"),
        ("CoordinateActuator", "PointActuator"),
        (
            "<ConstraintSet>",
            "<ConstraintSet><objects><CoordinateCouplerConstraint/></objects>",
        ),
    ] {
        assert!(DOUBLE.contains(a));
        assert!(Model::parse(&DOUBLE.replace(a, b)).is_none(), "{a} -> {b}");
    }
    // ChParserOpenSim reads the default value of a coordinate only, keeps
    // every joint of a repeated name and skips a CoordinateActuator: these
    // records do not stop the model.
    for (a, b) in [
        ("<locked>", r#"<locked value="true">"#),
        ("<range>-1.57079633 1.57079633", "<range>2 1"),
        ("<coordinate>q2", "<coordinate>missing"),
        (r#"name="q2""#, r#"name="q1""#),
        ("name=\"pin2\"", "name=\"pin1\""),
        ("<clamped>false", "<clamped>true"),
        ("<locked>false", "<locked>true"),
        ("<prescribed>false", "<prescribed>true"),
        ("<default_speed_value>0", "<default_speed_value>1"),
    ] {
        assert!(DOUBLE.contains(a));
        assert!(Model::parse(&DOUBLE.replace(a, b)).is_some(), "{a} -> {b}");
    }
    assert!(Model::parse(&OFFSET.replace("UniversalJoint", "PinJoint")).is_none());
    assert!(Model::parse(&SPHERICAL.replace("BallJoint", "UniversalJoint")).is_none());
}
