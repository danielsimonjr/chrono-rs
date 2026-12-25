//! `Parser::populate` on data/robot/robosimian/rs.urdf against the bodies and links that the compiled ChParserURDF gave to
//! RoboSimianURDF: kinds 0 and 1 of robot-robosimian-urdf.csv, src/tests/rust/robot-robosimian-urdf.sh.
use chrono_rs::{
    math::{Frame, Quat, Vec3},
    physics::System,
    urdf::{ActuationType, Parser},
};

const CSV: &str = include_str!("robot-robosimian-urdf.csv");
const URDF: &str = include_str!("../../data/robot/robosimian/rs.urdf");
const SLED: &[u8] = include_bytes!("../../data/robot/robosimian/stl/robosim_sled_coll.stl");
/// Declared before the comparison: every value is closed form.
const BOUND: f64 = 1e-12;

fn rows(kind: &str) -> Vec<Vec<f64>> {
    let rows = CSV
        .lines()
        .filter(|l| l.split(',').next() == Some(kind))
        .map(|l| l.split(',').map(|x| x.parse().unwrap()).collect());
    rows.collect()
}

fn pose(frame: Frame, like: &[f64]) -> Vec<f64> {
    let (p, q) = (frame.position, frame.rotation);
    let dot = q.w * like[0] + q.x * like[1] + q.y * like[2] + q.z * like[3];
    let s = if dot < 0. { -1. } else { 1. };
    vec![p.x, p.y, p.z, s * q.w, s * q.x, s * q.y, s * q.z]
}

fn worst(actual: &[f64], expected: &[f64]) -> f64 {
    assert_eq!(actual.len(), expected.len());
    let differences = actual.iter().zip(expected).map(|(a, b)| (a - b).abs());
    differences.fold(0., |m, d| if d.is_nan() { f64::NAN } else { d.max(m) })
}

#[test]
fn robosimian_is_built_as_compiled() {
    let mut parser = Parser::new("robot/robosimian/rs.urdf", URDF).unwrap();
    // The settings of RoboSimianURDF::Construct.
    let root = Frame::new(Vec3::new(0., 0., 1.5), Quat::IDENTITY);
    parser.set_root_init_pose(root).unwrap();
    parser
        .set_all_joints_actuation_type(ActuationType::Position)
        .unwrap();
    for limb in 1..=4 {
        let wheel = format!("limb{limb}_joint8");
        parser
            .set_joint_actuation_type(&wheel, ActuationType::Speed)
            .unwrap();
    }
    parser
        .add_mesh("./stl/robosim_sled_coll.stl", SLED)
        .unwrap();
    let mut system = System::new(Vec3::new(0., 0., -9.81));
    let made = parser.populate(&mut system).unwrap();
    assert!(made.warnings.is_empty(), "{:?}", made.warnings);

    let (bodies, links) = (rows("0"), rows("1"));
    assert_eq!((bodies.len(), system.bodies().len()), (43, 43));
    let mut errors = [0_f64; 2];
    for (body, v) in system.bodies().iter().zip(&bodies) {
        assert_eq!(f64::from(body.fixed), v[2]);
        let axes = [Vec3::X, Vec3::Y, Vec3::Z].map(|e| body.orientation.rotate(e));
        let moments = [body.inertia.x, body.inertia.y, body.inertia.z];
        let entry = |f: fn(Vec3) -> f64| (0..3).map(|k| moments[k] * f(axes[k])).sum::<f64>();
        let com = body.position;
        let mut actual = vec![body.mass(), com.x, com.y, com.z];
        actual.extend(pose(body.reference_moving_frame().frame, &v[11..]));
        actual.extend([
            entry(|a| a.x * a.x),
            entry(|a| a.y * a.y),
            entry(|a| a.z * a.z),
            entry(|a| a.x * a.y),
            entry(|a| a.x * a.z),
            entry(|a| a.y * a.z),
        ]);
        errors[0] = errors[0].max(worst(&actual, &v[4..]));
    }
    assert_eq!((links.len(), made.joints.len()), (42, 42));
    for (joint, v) in made.joints.iter().zip(&links) {
        let kind = match joint.actuation {
            None => 0.,
            Some(ActuationType::Speed) => 2.,
            Some(ActuationType::Position) => 3.,
            Some(ActuationType::Force) => 4.,
        };
        assert_eq!(
            [kind, joint.bodies[0] as f64, joint.bodies[1] as f64],
            v[2..5]
        );
        errors[1] = errors[1].max(worst(&pose(joint.frame, &v[8..]), &v[5..]));
    }
    println!(
        "RoboSimian: 43 bodies {:.1e}, 42 links {:.1e}",
        errors[0], errors[1]
    );
    assert!(errors[0] <= BOUND && errors[1] <= BOUND);
}
