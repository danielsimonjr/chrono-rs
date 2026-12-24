//! Compare the original ADAMS/View models with ChParserAdams before the
//! demo adds its display ground, then after one step under gravity.
use chrono_rs::{
    adams::{Kind, Model},
    joints::Solver,
    math::{Frame, Vec3},
    solver::ChronoPsor,
};

fn input(name: &str) -> String {
    let dir = concat!(
        env!("CARGO_MANIFEST_DIR"),
        "/../data/testing/joints/adams_models"
    );
    std::fs::read_to_string(format!("{dir}/{name}.adm")).unwrap()
}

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
fn joint_decks_match_cpp_frames_and_first_step() {
    let mut rows = include_str!("parser-adams.csv").lines();
    let mut case = 0;
    for (stem, kind, count) in [
        ("Revolute", Kind::Revolute, 2),
        ("Spherical", Kind::Spherical, 2),
        ("Prismatic", Kind::Prismatic, 3),
        ("Cylindrical", Kind::Cylindrical, 3),
        ("Universal", Kind::Universal, 3),
    ] {
        for variant in 1..=count {
            let name = format!("test_{stem}_Case0{variant}");
            let model = Model::parse(&input(&name)).unwrap_or_else(|| panic!("{name}"));
            assert_eq!(model.name, name);
            assert_eq!(model.parts.len(), 2);
            assert_eq!(model.joints.len(), 1);
            let joint = &model.joints[0];
            assert_eq!(joint.id, "1");
            assert_eq!(joint.kind, kind);
            assert_eq!(joint.parts, [0, 1]);
            let mut world = model.system().unwrap();
            assert_eq!(world.bodies().len(), model.parts.len());
            assert_eq!(world.joints.len(), model.joints.len());
            assert_eq!(world.joint_solver, Solver::ChronoPsor);
            assert!(world.set_chrono_psor_settings(ChronoPsor {
                max_iterations: 2048,
                ..Default::default()
            }));
            let mut expected = Vec::new();
            for (i, part) in model.parts.iter().enumerate() {
                let row: Vec<f64> = rows
                    .next()
                    .unwrap()
                    .split(',')
                    .map(|x| x.parse().unwrap())
                    .collect();
                assert_eq!(row.len(), 56);
                check(&[case as f64, 2., 1.], &row[..3]);
                vector(model.gravity, &row[3..6]);
                check(&[1., kind as u8 as f64, 1., 2.], &row[6..10]);
                pose(joint.frames[0], &row[10..17]);
                pose(joint.frames[1], &row[17..24]);
                vector(joint.axes()[0], &row[24..27]);
                vector(joint.axes()[1], &row[27..30]);
                assert_eq!(part.id, format!("0{}", i + 1));
                check(
                    &[(i + 1) as f64, f64::from(part.fixed), part.mass],
                    &row[30..33],
                );
                vector(part.inertia, &row[33..36]);
                pose(part.com, &row[36..43]);
                let b = &world.bodies()[i];
                assert_eq!(b.fixed, part.fixed);
                if !b.fixed {
                    assert_eq!((b.mass(), b.inertia), (part.mass, part.inertia));
                }
                pose(Frame::new(b.position, b.orientation), &row[36..43]);
                pose(b.reference_moving_frame().frame, &row[43..50]);
                expected.push(row);
            }
            world.step(0.005).unwrap();
            for (b, row) in world.bodies().iter().zip(expected) {
                vector(b.velocity, &row[50..53]);
                vector(b.angular_velocity, &row[53..]);
            }
            case += 1;
        }
    }
    assert_eq!(case, 13);
    assert_eq!(rows.next(), None);
}

#[test]
fn reject_incomplete_decks_and_unsupported_physics() {
    let text = input("test_Revolute_Case01");
    for (a, b) in [
        ("KILOGRAM", "GRAM"),
        ("MASS = 1", "MASS = 0"),
        ("PART/02", "PART/01"),
        ("MARKER/0101", "MARKER/0102"),
        ("PART = 01", "PART = 03"),
        ("CM = 0201", "CM = 0101"),
        ("I = 0102", "I = 1111"),
        ("J = 0202", "J = 0101"),
        ("J = 0202", "J = 0201"),
        ("REVOLUTE", "FIXED"),
        ("IP = 0.04", "IP = 0.04, 0"),
        ("IP = 0.04", "IP = NaN"),
        ("180D", "180DEG"),
        ("KGRAV", "KGRAV = 0, KGRAV"),
        ("ACCGRAV/", "SPRING/1\nACCGRAV/"),
        ("END", ""),
    ] {
        assert!(text.contains(a));
        assert!(
            Model::parse(&text.replacen(a, b, 1)).is_none(),
            "{a} -> {b}"
        );
    }
}

#[test]
fn mixed_angle_units_and_independent_gravity_components() {
    let text = input("test_Revolute_Case01")
        .replace("180D", "3.141592653589793")
        .replace("KGRAV = -9.80665", "IGRAV = 3, JGRAV = -2 ! comment");
    let model = Model::parse(&text).unwrap();
    assert_eq!(model.gravity, Vec3::new(3., -2., 0.));
    vector(model.joints[0].axes()[0], &[0., 1., 0.]);
}
#[test]
fn resolve_forward_markers_in_lexical_part_order() {
    // Definitions can refer to markers and parts that appear later in the deck.
    let text = input("test_Revolute_Case01").replace(
        "ACCGRAV/",
        "JOINT/2, SPHERICAL, I = 0102, J = 0302
         MARKER/0301, PART = 03, QP = -2, 0, 0
         MARKER/0302, PART = 03, REULER = 180D, 90D, 180D
         PART/03, MASS = 1, CM = 0301, IP = 0.04, 0.1, 0.1
         ACCGRAV/",
    );
    let model = Model::parse(&text).unwrap();
    assert_eq!(model.joints[1].parts, [0, 2]);
    let mut world = model.system().unwrap();
    assert_eq!(world.bodies().len(), 3);
    assert_eq!(world.joints.len(), 2);
    world.step(0.005).unwrap();
    let a = &world.bodies()[1];
    let b = &world.bodies()[2];
    assert!(a.velocity.z < 0.);
    assert!(b.velocity.z < 0.);
    assert!(a.angular_velocity.y > 0.);
    assert!(b.angular_velocity.y < 0.);
}

#[test]
fn absolute_initializers_copy_the_first_marker_sign() {
    let text = input("test_Revolute_Case01").replacen("180D, 90D, 180D", "180D, 90D, -180D", 1);
    for kind in ["REVOLUTE", "SPHERICAL"] {
        let model = Model::parse(&text.replace("REVOLUTE", kind)).unwrap();
        let [first, second] = model.joints[0].frames;
        assert!(first.rotation.w > 0.);
        assert_eq!(first, second);
    }
    // The two-frame cylindrical initializer retains the second marker sign.
    let model = Model::parse(&text.replace("REVOLUTE", "CYLINDRICAL")).unwrap();
    assert!(model.joints[0].frames[1].rotation.w < 0.);
}

#[test]
fn reject_unrepresentable_mass_and_inertia_inverse() {
    let text = input("test_Revolute_Case01");
    let tiny = format!("0.{}1", "0".repeat(318));
    assert!(Model::parse(&text.replace("MASS = 1", &format!("MASS = {tiny}"))).is_none());
    assert!(Model::parse(&text.replace("IP = 0.04", &format!("IP = {tiny}"))).is_none());
}
