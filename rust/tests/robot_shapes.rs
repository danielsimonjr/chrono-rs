//! Replay the visual and collision shapes that the C++ robot classes put on their bodies
//! (src/tests/rust/robot-shapes.sh): body, kind, dimensions, frame, color and mesh file. The
//! tolerance, declared before the comparison, is 1e-12 absolute: every value is a constant or one product of
//! trigonometric functions. Colors are single precision and equal.
use chrono_rs::{
    math::{Frame, Quat, Vec3},
    physics::Material,
    robot::{
        copter::Copter,
        shapes::{PartShape, ShapeForm},
        turtlebot::{CollisionFamily, Meshes, Turtlebot},
    },
};

const CSV: &str = include_str!("robot-shapes.csv");
const TOLERANCE: f64 = 1e-12;

fn dimensions(form: &ShapeForm) -> [f64; 3] {
    match form {
        ShapeForm::Cuboid(d) => [d.x, d.y, d.z],
        ShapeForm::Sphere(r) => [*r, 0., 0.],
        ShapeForm::Cylinder { radius, height } => [*radius, *height, 0.],
        ShapeForm::Mesh { sweep_radius, .. } => [*sweep_radius, 0., 0.],
        ShapeForm::Polyline(_) | ShapeForm::Hull { .. } => [0.; 3],
    }
}

/// Compares `shapes` with the rows of `name` in `layer` (0 visual, 1 collision), body by body in the order of the
/// bodies. Returns the number of rows and the largest error.
fn compare(name: &str, layer: &str, shapes: &[PartShape]) -> (usize, f64) {
    let rows: Vec<Vec<&str>> = CSV
        .lines()
        .map(|l| l.split(',').collect::<Vec<_>>())
        .filter(|v| v[0] == name && v[2] == layer)
        .collect();
    let mut shapes: Vec<&PartShape> = shapes.iter().collect();
    shapes.sort_by_key(|s| s.body);
    assert_eq!(shapes.len(), rows.len(), "{name} layer {layer}");
    let mut worst = 0f64;
    for (s, v) in shapes.iter().zip(&rows) {
        assert_eq!(
            (s.body.to_string().as_str(), s.form.name()),
            (v[1], v[3]),
            "{v:?}"
        );
        let number = |i: usize| v[i].parse::<f64>().unwrap();
        let (d, p, q) = (dimensions(&s.form), s.frame.position, s.frame.rotation);
        let dot = q.w * number(10) + q.x * number(11) + q.y * number(12) + q.z * number(13);
        let sign = if dot < 0. { -1. } else { 1. };
        let actual = [
            d[0],
            d[1],
            d[2],
            p.x,
            p.y,
            p.z,
            sign * q.w,
            sign * q.x,
            sign * q.y,
            sign * q.z,
        ];
        for (i, a) in actual.iter().enumerate() {
            let e = (a - number(4 + i)).abs();
            worst = worst.max(e);
            assert!(e < TOLERANCE, "field {i}: {a} vs {v:?}");
        }
        let color = (v[14] == "1").then(|| [15, 16, 17].map(|i| number(i) as f32));
        assert_eq!(s.color.map(|c| [c.r, c.g, c.b]), color, "{v:?}");
        if let ShapeForm::Mesh { file, .. } = &s.form {
            assert_eq!(file, v[18]);
        }
    }
    println!(
        "robot-shapes {name} layer {layer}: {} samples, largest error {worst:e}",
        rows.len()
    );
    (rows.len(), worst)
}

/// Family, family mask and collision flag of a body of `name`.
fn family(name: &str, body: usize) -> [i32; 3] {
    let row = CSV
        .lines()
        .map(|l| l.split(',').collect::<Vec<_>>())
        .find(|v| v[0] == name && v[1] == body.to_string() && v[2] == "2")
        .unwrap();
    [3, 4, 5].map(|i| row[i].parse().unwrap())
}

#[test]
fn copter_shapes() {
    let mut hexy = Copter::little_hexy(Vec3::new(0., 0., 1.), Vec3::ZERO).unwrap();
    assert!(hexy.visual_shapes().is_empty() && hexy.collision_shapes().is_empty());
    assert!(!hexy.bodies()[0].collide || hexy.bodies()[0].cuboid.is_none());
    assert!(hexy.add_visualization_assets(Frame::IDENTITY, Frame::IDENTITY));
    assert!(hexy.add_collision_shapes(Material::default()));
    assert_eq!(compare("hexy", "0", hexy.visual_shapes()).0, 7);
    assert_eq!(compare("hexy", "1", hexy.collision_shapes()).0, 2);
    assert_eq!(family("hexy", 0)[2], i32::from(hexy.bodies()[0].collide));
    let chassis = Frame::new(
        Vec3::new(0.1, 0.2, -0.3),
        Quat::from_axis_angle(Vec3::X, 0.25),
    );
    let propeller = Frame::new(
        Vec3::new(0., 0., 0.05),
        Quat::from_axis_angle(Vec3::Z, -0.5),
    );
    assert!(hexy.add_visualization_assets(chassis, propeller));
    assert_eq!(compare("hexy-frames", "0", hexy.visual_shapes()).0, 14);
}

#[test]
fn turtlebot_shapes() {
    let meshes = Meshes {
        chassis: include_str!("../../data/robot/turtlebot/chassis.obj"),
        active_wheel: include_str!("../../data/robot/turtlebot/active_wheel.obj"),
        passive_wheel: include_str!("../../data/robot/turtlebot/passive_wheel.obj"),
        rod_short: include_str!("../../data/robot/turtlebot/support_rod_short.obj"),
        rod_long: include_str!("../../data/robot/turtlebot/support_rod_long.obj"),
        plate_1: include_str!("../../data/robot/turtlebot/plate_1.obj"),
        plate_2: include_str!("../../data/robot/turtlebot/plate_2.obj"),
        plate_3: include_str!("../../data/robot/turtlebot/plate_3.obj"),
    };
    let robot = Turtlebot::new(&meshes, Vec3::ZERO, Quat::IDENTITY, Vec3::ZERO).unwrap();
    assert_eq!(compare("turtlebot", "0", &robot.visual_shapes()).0, 26);
    assert_eq!(compare("turtlebot", "1", &robot.collision_shapes()).0, 26);
    for body in 0..26 {
        let (family_number, mask, enabled) = robot.collision_filter(body).unwrap();
        assert_eq!(
            [
                i32::from(family_number),
                i32::from(mask),
                i32::from(enabled)
            ],
            family("turtlebot", body)
        );
        assert_eq!(
            CollisionFamily::of(body).map(|f| f as u8),
            Some(family_number)
        );
    }
    let numbers = [
        CollisionFamily::Chassis,
        CollisionFamily::ActiveWheel,
        CollisionFamily::PassiveWheel,
        CollisionFamily::Rod,
        CollisionFamily::BottomPlate,
        CollisionFamily::MiddlePlate,
        CollisionFamily::TopPlate,
    ]
    .map(|f| f as u8);
    assert_eq!(numbers, [1, 2, 3, 4, 5, 6, 7]);
}
