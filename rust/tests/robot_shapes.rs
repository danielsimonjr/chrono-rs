//! Replay the visual and collision shapes that the C++ robot classes put on their bodies
//! (src/tests/rust/robot-shapes.sh): body, kind, dimensions, frame, color and mesh file. The
//! tolerance, declared before the comparison, is 1e-12 absolute: every value is a constant or one product of
//! trigonometric functions. Colors are single precision and equal.
use chrono_rs::{
    math::{Frame, Quat, Vec3},
    mbs_yaml::utils::VisualizationType,
    physics::Material,
    robot::{
        copter::Copter,
        curiosity::{self, Chassis, Curiosity},
        industrial::IndustrialRobot,
        robosimian::{self, ActuationMode, CollisionFlags, Limb, RoboSimian},
        rover_parts::{RoverModel, WheelType},
        shapes::{PartShape, ShapeForm},
        turtlebot::{CollisionFamily, Meshes, Turtlebot},
        viper::{self, Viper},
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
        // The row holds the first point here and the last one as the position.
        ShapeForm::Polyline(p) => [p[0].x, p[0].y, p[0].z],
        ShapeForm::Hull { .. } => [0.; 3],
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
        let (d, mut p, q) = (dimensions(&s.form), s.frame.position, s.frame.rotation);
        if let ShapeForm::Polyline(points) = &s.form {
            assert_eq!((points.len(), p), (2, Vec3::ZERO));
            p = points[1];
        }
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

/// The switches of case `variant` of the generator, then its rows. The shapes name their files by the
/// wheel type, so one mesh text serves every part.
fn rover_case(name: &str, rover: &mut dyn RoverModel, variant: usize) {
    let mesh = include_str!("../../data/robot/viper/col/viper_simplewheel.obj");
    let (parts, wheel) = if name == "viper" { (17, 1) } else { (18, 12) };
    let types = [
        WheelType::RealWheel,
        WheelType::SimpleWheel,
        WheelType::CylWheel,
    ];
    rover.set_wheel_type(types[variant]);
    assert!(rover.set_wheel_mesh(mesh));
    if variant == 1 {
        rover.set_wheel_visualization(false);
        for part in 0..parts {
            assert!(rover.set_part_mesh(part, mesh) && rover.enable_collision(part, true));
        }
        assert!(rover.enable_collision(wheel, false));
    }
    if variant == 2 {
        rover.set_chassis_visualization(false);
        rover.set_suspension_visualization(false);
        assert!(rover.set_visualize(2, true) && rover.set_name(2, "arm"));
    }
    let name = format!("{name}-{variant}");
    compare(&name, "0", &rover.visual_shapes());
    compare(&name, "1", &rover.collision_shapes());
    let names: Vec<_> = CSV
        .lines()
        .map(|l| l.split(',').collect::<Vec<_>>())
        .filter(|v| v[0] == name && v[2] == "3")
        .map(|v| v[3])
        .collect();
    let own: Vec<_> = (0..parts).filter_map(|i| rover.name(i)).collect();
    assert_eq!(own, names);
    for shape in rover.collision_shapes() {
        assert_eq!(family(&name, shape.body), [0, 0x7fff, 1]);
    }
}

#[test]
fn rover_shapes_and_names() {
    macro_rules! data {
        ($file:literal) => {
            include_str!(concat!("../../data/robot/", $file, ".obj"))
        };
    }
    let viper_meshes = viper::Meshes {
        chassis: data!("viper/col/viper_chassis"),
        wheel: data!("viper/col/viper_wheel"),
        upper_left: data!("viper/col/viper_L_up_sus"),
        upper_right: data!("viper/col/viper_R_up_sus"),
        lower_left: data!("viper/col/viper_L_bt_sus"),
        lower_right: data!("viper/col/viper_R_bt_sus"),
        upright_left: data!("viper/col/viper_L_steer"),
        upright_right: data!("viper/col/viper_R_steer"),
    };
    let curiosity_meshes = curiosity::Meshes {
        rocker_left: data!("curiosity/col/curiosity_F_L_arm"),
        rocker_right: data!("curiosity/col/curiosity_F_R_arm"),
        bogie_left: data!("curiosity/col/curiosity_B_L_arm"),
        bogie_right: data!("curiosity/col/curiosity_B_R_arm"),
        balancer: data!("curiosity/col/curiosity_balancer"),
        bar_left: data!("curiosity/col/curiosity_bar_L"),
        bar_right: data!("curiosity/col/curiosity_bar_R"),
    };
    let mode = || Viper::speed_driver(0., 0.);
    for variant in 0..3 {
        let mut rover = Viper::new(&viper_meshes, Vec3::ZERO, Quat::IDENTITY, mode()).unwrap();
        rover_case("viper", &mut rover, variant);
        let chassis = [Chassis::FullRover, Chassis::Scarecrow][variant / 2];
        let at = (Vec3::ZERO, Quat::IDENTITY);
        let mut rover = Curiosity::new(&curiosity_meshes, chassis, at.0, at.1, mode()).unwrap();
        rover_case("curiosity", &mut rover, variant);
    }
}

// The C++ gives pi/2 to four digits.
#[allow(clippy::approx_constant)]
#[test]
fn robosimian_shapes_and_filters() {
    let new = || RoboSimian::new(Vec3::ZERO, Quat::IDENTITY, true, ActuationMode::Speed).unwrap();
    let mut robots = [new(), new(), new()];
    let [_, meshes, partial] = &mut robots;
    let position = Vec3::new(-0.42943, -0.19252, 0.0638);
    let wheel = meshes.add_direct_drive_wheel("dd", position, Vec3::new(0., 1.5708, -1.5708));
    assert_eq!(wheel, Ok(42));
    meshes.set_visualization_type_chassis(VisualizationType::Mesh);
    meshes.set_visualization_type_sled(VisualizationType::Mesh);
    meshes.set_visualization_type_limbs(VisualizationType::Mesh);
    assert!(meshes.set_visualization_type(42, VisualizationType::Collision));
    meshes.enable_collision(CollisionFlags::ALL);
    partial.set_visualization_type_sled(VisualizationType::None);
    partial.set_visualization_type_limb(Limb::RearLeft, VisualizationType::None);
    // The compiled SetVisualizationTypeWheels does nothing.
    partial.set_compiled_quirks(true);
    partial.set_visualization_type_wheels(VisualizationType::Mesh);
    partial.enable_collision(CollisionFlags::CHASSIS);
    partial.set_collide_links(Limb::RearRight, true);
    partial.set_collide_wheel(Limb::FrontLeft, true);
    for (variant, robot) in robots.iter().enumerate() {
        let name = format!("robosimian-{variant}");
        compare(&name, "0", &robot.visual_shapes());
        compare(&name, "1", &robot.collision_shapes());
        let filters = robot.collision_filters();
        let rows = CSV.lines().map(|l| l.split(',').collect::<Vec<_>>());
        let rows = rows.filter(|v| v[0] == name && v[2] == "2").count();
        assert_eq!(filters.len(), rows);
        for (body, group, mask, on) in filters {
            let own = [i32::from(group), i32::from(mask), i32::from(on)];
            assert_eq!(own, family(&name, body), "{name} {body}");
        }
    }
    // The documented call gives the wheels their meshes.
    let robot = &mut robots[0];
    robot.set_visualization_type_wheels(VisualizationType::Mesh);
    let wheels = robot.visual_shapes().into_iter().filter(
        |s| matches!(&s.form, ShapeForm::Mesh { file, .. } if file.ends_with("robosim_wheel.obj")),
    );
    assert_eq!(wheels.count(), 4);
    // The mesh types that no part uses, against AddCollisionShapes. As compiled the frame does not move a node cloud
    // (RoboSimian.cpp:780); the default moves it.
    use robosimian::MeshShapeType;
    let at = Frame::new(Vec3::X, Quat::IDENTITY);
    let place = |kind: MeshShapeType, quirks| kind.forms("m.obj", &[Vec3::Y, Vec3::Z], at, quirks);
    let forms = |kind: MeshShapeType| place(kind, true);
    let cloud =
        [Vec3::Y, Vec3::Z].map(|p| (ShapeForm::Sphere(0.002), Frame::new(p, Quat::IDENTITY)));
    assert_eq!(forms(MeshShapeType::NodeCloud), cloud);
    let moved = [Vec3::new(1., 1., 0.), Vec3::new(1., 0., 1.)]
        .map(|p| (ShapeForm::Sphere(0.002), Frame::new(p, Quat::IDENTITY)));
    assert_eq!(place(MeshShapeType::NodeCloud, false), moved);
    let (file, sweep_radius) = ("m.obj".to_string(), 0.002);
    assert_eq!(
        forms(MeshShapeType::ConvexHull),
        [(ShapeForm::Hull { file: file.clone() }, at)]
    );
    assert_eq!(
        forms(MeshShapeType::TriangleSoup),
        [(ShapeForm::Mesh { file, sweep_radius }, at)]
    );
    use robosimian::CollisionFamily as Family;
    let families = [
        Family::LimbFr,
        Family::LimbRr,
        Family::LimbRl,
        Family::LimbFl,
        Family::Chassis,
        Family::Sled,
        Family::WheelDd,
    ];
    assert_eq!(families.map(|f| f as u8), [1, 2, 3, 4, 5, 6, 7]);
}

#[test]
fn industrial_shapes() {
    use chrono_rs::{color::Color, physics::System};
    let turn = Quat::from_axis_angle(Vec3::X, 0.5) * Quat::from_axis_angle(Vec3::Y, -0.375);
    let tilted = Frame::new(Vec3::new(0.125, -0.5, 1.25), turn);
    for (variant, base) in [Frame::IDENTITY, tilted].into_iter().enumerate() {
        let system = || System::new(Vec3::ZERO);
        let lengths = [0.18, 0.25, 0.317, 0.258];
        let arm = IndustrialRobot::six_axis(system(), lengths, base).unwrap();
        let lengths = [0.5, 0.375, 0.25, 0.125, 0.0625];
        let scara = IndustrialRobot::scara(system(), lengths, base).unwrap();
        for (name, mut robot) in [("sixaxis", arm), ("scara", scara)] {
            let mut plain = robot.clone();
            assert!(robot.set_compiled_quirks(true));
            for robot in [&mut robot, &mut plain] {
                if variant == 0 {
                    robot.add_1d_shapes(Color::BLACK);
                    assert!(robot.add_3d_shapes(0.05, Color::new(0.2, 0.2, 0.2)));
                } else {
                    assert!(robot.add_3d_shapes(0.0375, Color::new(0.25, 0.5, 0.75)));
                    robot.add_1d_shapes(Color::new(0.5, 0.25, 1.));
                    robot.set_color(Color::new(0.125, 0.875, 0.375));
                }
            }
            compare(&format!("{name}-{variant}"), "0", robot.visual_shapes());
            // Without the quirks the shapes turn with the base, so they are those of the robot at the world frame.
            let mut level = plain.clone();
            level.set_base_frame(Frame::IDENTITY).unwrap();
            level.clear_shapes();
            assert!(level.visual_shapes().is_empty());
            level.add_3d_shapes(0.0375, Color::BLACK);
            if variant == 1 {
                let volumes = &plain.visual_shapes()[..level.visual_shapes().len()];
                for (a, b) in volumes.iter().zip(level.visual_shapes()) {
                    assert_eq!((a.body, &a.form), (b.body, &b.form));
                    assert!((a.frame.position - b.frame.position).norm() < 1e-14);
                }
                assert_ne!(
                    plain.visual_shapes()[1].frame,
                    robot.visual_shapes()[1].frame
                );
            } else {
                compare(&format!("{name}-{variant}"), "0", plain.visual_shapes());
            }
            let count = robot.visual_shapes().len();
            for radius in [-0.1, f64::NAN, f64::INFINITY] {
                assert!(!robot.add_3d_shapes(radius, Color::BLACK));
            }
            assert_eq!(robot.visual_shapes().len(), count);
        }
    }
}
