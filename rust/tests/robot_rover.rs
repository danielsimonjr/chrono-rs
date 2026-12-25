//! Replay of `robot-rover.csv`: the real C++ Viper and Curiosity with their collision meshes
//! (src/tests/rust/robot-rover.sh): contacts with a floor, a drive on a floor with smooth contacts,
//! a fixed chassis with locked suspension joints, and external loads on the wheels.
use chrono_rs::{
    math::{Quat, Vec3},
    physics::Material,
    robot::{
        contact::default_material,
        curiosity::{self, Chassis, Curiosity},
        rover_parts::{RoverModel, WheelType, MAX_NAME, MAX_TRIANGLES},
        viper::{self, Viper},
    },
    vehicle_cosim::{RoverKind, RoverNode, TerrainForce, WheeledMbs},
};

const CSV: &str = include_str!("robot-rover.csv");
const STEP: f64 = 1e-3;
// The bounds follow from the Rust solve, which stops at 1e-10 per joint row (`joints.rs`), as in
// robot_viper_step.rs: velocities to 1e-9, and positions integrate them. The C++ solve is converged: 5000
// iterations in place of 20000 move its velocities by less than 1e-9 and its forces by less than 1e-6 N.
const VIPER_FREE: [f64; 3] = [1e-11, 1e-9, 0.];
// The redundant differential loops of the Curiosity stall the solve: bounds of robot_curiosity_step.rs.
const CURIOSITY_FREE: [f64; 3] = [1e-10, 1.3e-7, 0.];
// The drive with smooth contacts: position in m, velocities in m/s and rad/s, wheel contact force in N. The bound of
// the Curiosity is the 3e-8 m of a single precision contact point times the contact stiffness.
const CURIOSITY_DRIVE: [f64; 3] = [1e-7, 1e-4, 1.];
// The Viper does not hold that bound: rounding in Bullet decides whether 3 or 4 of the triangles that meet at a wheel
// corner keep a contact point, and each point carries about 100 N. Its bound is the largest distance between 16 runs of
// the C++ whose starts differ by 0 to 15 times 6e-8 m along x. The largest wheel force is 925 N, so this
// replay is a weak check of the force; the Curiosity replay is the strict one.
const VIPER_DRIVE: [f64; 3] = [6.51e-6, 2.89e-3, 294.];

macro_rules! data {
    ($file:literal) => {
        include_str!(concat!("../../data/robot/", $file, ".obj"))
    };
}

const VIPER: viper::Meshes = viper::Meshes {
    chassis: data!("viper/col/viper_chassis"),
    wheel: data!("viper/col/viper_wheel"),
    upper_left: data!("viper/col/viper_L_up_sus"),
    upper_right: data!("viper/col/viper_R_up_sus"),
    lower_left: data!("viper/col/viper_L_bt_sus"),
    lower_right: data!("viper/col/viper_R_bt_sus"),
    upright_left: data!("viper/col/viper_L_steer"),
    upright_right: data!("viper/col/viper_R_steer"),
};
const CURIOSITY: curiosity::Meshes = curiosity::Meshes {
    rocker_left: data!("curiosity/col/curiosity_F_L_arm"),
    rocker_right: data!("curiosity/col/curiosity_F_R_arm"),
    bogie_left: data!("curiosity/col/curiosity_B_L_arm"),
    bogie_right: data!("curiosity/col/curiosity_B_R_arm"),
    balancer: data!("curiosity/col/curiosity_balancer"),
    bar_left: data!("curiosity/col/curiosity_bar_L"),
    bar_right: data!("curiosity/col/curiosity_bar_R"),
};
const VIPER_SIMPLE: &str = data!("viper/col/viper_simplewheel");
const CURIOSITY_WHEEL: &str = data!("curiosity/col/curiosity_wheel");
const CURIOSITY_SIMPLE: &str = data!("curiosity/col/curiosity_simplewheel");
const START: Vec3 = Vec3::new(0., 0., 0.5);

fn viper() -> Viper {
    viper_with(&VIPER, Quat::IDENTITY)
}

fn viper_with(meshes: &viper::Meshes, rotation: Quat) -> Viper {
    Viper::new(meshes, START, rotation, Viper::speed_driver(0., 2.)).unwrap()
}

fn curiosity() -> Curiosity {
    curiosity_with(Quat::IDENTITY)
}

fn curiosity_with(rotation: Quat) -> Curiosity {
    let drive = Curiosity::speed_driver(0., 2.);
    Curiosity::new(&CURIOSITY, Chassis::FullRover, START, rotation, drive).unwrap()
}

fn rows(kind: f64, rover: f64) -> Vec<Vec<f64>> {
    CSV.lines()
        .map(|l| l.split(',').map(|x| x.parse().unwrap()).collect::<Vec<_>>())
        .filter(|v| v[0] == kind && v[1] == rover)
        .collect()
}

fn state(chassis: &chrono_rs::kinematics::MovingFrame, reference: &[f64]) -> Vec<f64> {
    let (p, q) = (chassis.frame.position, chassis.frame.rotation);
    let mut q = [q.w, q.x, q.y, q.z];
    if q.iter()
        .zip(&reference[3..7])
        .map(|(a, b)| a * b)
        .sum::<f64>()
        < 0.
    {
        q = q.map(|v| -v);
    }
    let (v, w) = (chassis.velocity, chassis.angular_velocity);
    let mut out = vec![p.x, p.y, p.z];
    out.extend(q);
    out.extend([v.x, v.y, v.z, w.x, w.y, w.z]);
    out
}

fn viper_row(r: &Viper, reference: &[f64]) -> Vec<f64> {
    let mut out = state(&r.part_motion(viper::Part::Chassis).unwrap(), reference);
    for w in viper::Wheel::ALL {
        let spin = r
            .part_motion(viper::Part::Wheel(w))
            .unwrap()
            .angular_velocity;
        let force = r.wheel_contact_force(w);
        out.extend([spin.x, spin.y, spin.z, force.x, force.y, force.z]);
    }
    out
}

fn curiosity_row(r: &Curiosity, reference: &[f64]) -> Vec<f64> {
    let mut out = state(&r.part_motion(curiosity::Part::Chassis).unwrap(), reference);
    for w in curiosity::Wheel::ALL {
        let spin = r
            .part_motion(curiosity::Part::Wheel(w))
            .unwrap()
            .angular_velocity;
        let force = r.wheel_contact_force(w);
        out.extend([spin.x, spin.y, spin.z, force.x, force.y, force.z]);
    }
    out
}

/// Largest position, velocity and force error of a row.
fn errors(actual: &[f64], expected: &[f64]) -> [f64; 3] {
    assert_eq!(actual.len(), expected.len());
    let mut worst = [0f64; 3];
    for (i, (a, b)) in actual.iter().zip(expected).enumerate() {
        let class = match i {
            0..=6 => 0,
            7..=12 => 1,
            _ if (i - 13) % 6 < 3 => 1,
            _ => 2,
        };
        assert!(a.is_finite());
        worst[class] = worst[class].max((a - b).abs());
    }
    worst
}

fn check(
    name: &str,
    rows: &[Vec<f64>],
    bound: [f64; 3],
    mut step: impl FnMut(usize, &[f64]) -> Vec<f64>,
) {
    let mut worst = [0f64; 3];
    for (i, v) in rows.iter().enumerate() {
        assert_eq!(v[2], i as f64);
        let e = errors(&step(i, &v[3..]), &v[3..]);
        worst = std::array::from_fn(|k| worst[k].max(e[k]));
    }
    println!(
        "robot-rover {name}: {} samples, largest errors {worst:?}",
        rows.len()
    );
    for (e, b) in worst.iter().zip(bound) {
        assert!(*e <= b, "{name}: {worst:?} above {bound:?}");
    }
}

#[test]
fn floor_contacts_match_the_compiled_meshes() {
    let mut viper = viper();
    let mut curiosity = curiosity();
    assert!(curiosity.set_wheel_mesh(CURIOSITY_WHEEL));
    let rovers: [(&mut dyn RoverModel, f64); 2] = [(&mut viper, 0.2475), (&mut curiosity, 0.4965)];
    for (index, (rover, height)) in rovers.into_iter().enumerate() {
        assert!(rover.contacts().unwrap().is_empty());
        assert!(rover.add_floor(height, default_material()));
        let pairs = rover.contacts().unwrap();
        let expected = rows(0., index as f64);
        assert_eq!(pairs.len(), expected.len());
        let mut worst = 0f64;
        for (p, v) in pairs.iter().zip(&expected) {
            assert_eq!([p.first as f64, p.second as f64], v[2..4]);
            assert_eq!(p.count as f64, v[4]);
            worst = worst.max((p.distance - v[5]).abs());
        }
        println!(
            "robot-rover contacts: {} pairs, largest distance error {worst:e}",
            pairs.len()
        );
        assert!(worst <= 1e-9, "{worst}");
    }
}

#[test]
fn smooth_drive_matches_the_compiled_rovers() {
    let tilt = Quat::from_axis_angle(Vec3::X, 0.02) * Quat::from_axis_angle(Vec3::Y, 0.01);
    // The wheel mass of a Viper comes from the mesh.
    let mut robot = viper_with(
        &viper::Meshes {
            wheel: VIPER_SIMPLE,
            ..VIPER
        },
        tilt,
    );
    robot.set_compiled_quirks(true);
    robot.set_wheel_type(WheelType::SimpleWheel);
    assert!(robot.use_smooth_contacts());
    assert!(robot.add_floor(0.2052, default_material()));
    check("Viper smooth drive", &rows(1., 0.), VIPER_DRIVE, |i, v| {
        if i == 5 {
            assert!(robot.control_mut().set_steering(0.25));
        }
        robot.step(STEP).unwrap();
        viper_row(&robot, v)
    });
    let mut robot = curiosity_with(tilt);
    robot.set_compiled_quirks(true);
    robot.set_wheel_type(WheelType::SimpleWheel);
    assert!(robot.set_wheel_mesh(CURIOSITY_SIMPLE) && robot.use_smooth_contacts());
    assert!(robot.add_floor(0.4405, default_material()));
    check(
        "Curiosity smooth drive",
        &rows(1., 1.),
        CURIOSITY_DRIVE,
        |i, v| {
            if i == 5 {
                assert!(robot.control_mut().set_steering(0.25));
            }
            robot.step(STEP).unwrap();
            curiosity_row(&robot, v)
        },
    );
}

#[test]
fn locks_match_the_compiled_rovers() {
    let mut robot = viper();
    robot.set_compiled_quirks(true);
    robot.fix_chassis(true);
    check("Viper fixed chassis", &rows(2., 0.), VIPER_FREE, |i, v| {
        if i == 5 {
            assert!(robot.control_mut().set_steering(0.25));
        }
        robot.step(STEP).unwrap();
        viper_row(&robot, v)
    });
    let mut robot = curiosity();
    robot.set_compiled_quirks(true);
    check("Curiosity locks", &rows(2., 1.), CURIOSITY_FREE, |i, v| {
        if i % 5 == 0 {
            robot.fix_chassis(i < 10);
            robot.fix_suspension(i == 5);
        }
        if i == 5 {
            assert!(robot.control_mut().set_steering(0.25));
        }
        robot.step(STEP).unwrap();
        curiosity_row(&robot, v)
    });
}

fn terrain_force(wheel: usize, point: Vec3) -> TerrainForce {
    let w = wheel as f64;
    TerrainForce {
        point,
        force: Vec3::new(10. + w, -20., 90. + 5. * w),
        moment: Vec3::new(1., 2. - w, 0.5),
    }
}

// The co-simulation node applies the terrain forces and steps the rover as the C++ node does.
#[test]
fn loads_match_the_compiled_rovers() {
    let viper_meshes = [
        VIPER.chassis,
        VIPER.wheel,
        VIPER.upper_left,
        VIPER.upper_right,
        VIPER.lower_left,
        VIPER.lower_right,
        VIPER.upright_left,
        VIPER.upright_right,
    ];
    let curiosity_meshes = [
        CURIOSITY.rocker_left,
        CURIOSITY.rocker_right,
        CURIOSITY.bogie_left,
        CURIOSITY.bogie_right,
        CURIOSITY.balancer,
        CURIOSITY.bar_left,
        CURIOSITY.bar_right,
    ];
    let mut robots = (viper(), curiosity());
    for (index, kind, meshes) in [
        (0, RoverKind::Viper, &viper_meshes[..]),
        (
            1,
            RoverKind::Curiosity(Chassis::FullRover),
            &curiosity_meshes[..],
        ),
    ] {
        let texts = meshes.iter().map(|&m| m.into()).collect();
        let mut node = RoverNode::new(kind, texts).unwrap();
        node.init_loc = START;
        node.drive = Viper::speed_driver(0., 2.);
        assert!(node.advance(STEP).is_err());
        let wheels = node.initialize_mbs([6., 2.], 0., &[]).unwrap();
        let below = Vec3::new(0., 0., -0.25);
        let forces: Vec<_> = (0..wheels)
            .map(|w| terrain_force(w, node.spindle_state(w).pos + below))
            .collect();
        for (w, f) in forces.iter().enumerate() {
            node.apply_spindle_force(w, f);
        }
        let model: &mut dyn RoverModel = if index == 0 {
            &mut robots.0
        } else {
            &mut robots.1
        };
        assert!(!model.apply_load(18, Vec3::X, Vec3::ZERO, Vec3::ZERO));
        assert!(!model.apply_load(0, Vec3::X * f64::NAN, Vec3::ZERO, Vec3::ZERO));
        let bound = [VIPER_FREE, CURIOSITY_FREE][index];
        check("loads", &rows(3., index as f64), bound, |_, v| {
            for (w, f) in forces.iter().enumerate() {
                let part = if index == 0 { 1 + 4 * w } else { 12 + w };
                let model: &mut dyn RoverModel = if index == 0 {
                    &mut robots.0
                } else {
                    &mut robots.1
                };
                assert!(model.apply_load(part, f.force, f.point, f.moment));
            }
            let row = if index == 0 {
                robots.0.step(STEP).unwrap();
                viper_row(&robots.0, v)
            } else {
                robots.1.step(STEP).unwrap();
                curiosity_row(&robots.1, v)
            };
            node.advance(STEP).unwrap();
            for w in 0..wheels {
                let spin = node.spindle_state(w).ang_vel;
                assert_eq!([spin.x, spin.y, spin.z], row[13 + 6 * w..16 + 6 * w]);
            }
            row
        });
        // A rejected advance keeps the state.
        let before = node.spindle_state(0);
        assert!(node.advance(f64::NAN).is_err() && node.advance(0.).is_err());
        let mut bad = forces[0];
        bad.force.x = f64::INFINITY;
        node.apply_spindle_force(0, &bad);
        assert!(node.advance(STEP).is_err());
        assert_eq!(node.spindle_state(0), before);
        assert_eq!(node.rover().unwrap().collides(1), index == 0);
    }
}

// The angle motors read a new angle in the same step when the step has contacts, also with the
// compiled lag of a step without contacts (`ChSystem.cpp:1660-1672`). Smooth contacts leave the lag: see the
// drive above.
#[test]
fn contacts_end_the_lag_of_the_steering_motors() {
    for contact in [false, true] {
        let mut late = viper();
        assert!(late.set_solver_iterations(200) && !late.set_solver_iterations(0));
        assert!(late.add_floor(if contact { 0.2506 } else { -1. }, default_material()));
        let mut direct = late.clone();
        late.set_compiled_quirks(true);
        for robot in [&mut late, &mut direct] {
            robot.step(STEP).unwrap();
            assert_eq!(!robot.contacts().unwrap().is_empty(), contact);
            assert!(robot.control_mut().set_steering(0.05));
            robot.step(STEP).unwrap();
        }
        let wheel = viper::Wheel::ALL[0];
        let (a, b) = (
            late.steer_motor_angle(wheel),
            direct.steer_motor_angle(wheel),
        );
        assert!(b.abs() > 1e-4);
        assert_eq!(a == b, contact, "{a} {b}");
    }
}

#[test]
fn part_switches_and_rejections() {
    let mut viper = viper();
    let mut curiosity = curiosity();
    let expected: [(&mut dyn RoverModel, usize, usize); 2] =
        [(&mut viper, 17, 4), (&mut curiosity, 18, 6)];
    for (rover, parts, wheels) in expected {
        let boxes = if parts == 17 { 4 } else { 0 };
        assert_eq!(rover.visual_shapes().len(), parts + boxes);
        assert!(rover.set_name(0, "body") && rover.name(0) == Some("body"));
        assert!(!rover.set_name(0, &"x".repeat(MAX_NAME + 1)) && !rover.set_name(parts, "x"));
        assert_eq!((rover.name(0), rover.name(parts)), (Some("body"), None));
        assert!(rover.set_visualize(0, false) && !rover.set_visualize(parts, false));
        assert_eq!(rover.visual_shapes().len(), parts + boxes - 1);
        rover.set_chassis_visualization(true);
        rover.set_wheel_visualization(false);
        assert_eq!(rover.visual_shapes().len(), parts + boxes - wheels);
        rover.set_suspension_visualization(false);
        assert_eq!(rover.visual_shapes().len(), 1 + boxes);
        // A part without a mesh does not collide.
        assert!(!rover.enable_collision(0, true) && !rover.collides(0));
        assert!(!rover.set_part_mesh(0, "") && !rover.set_part_mesh(parts, VIPER_SIMPLE));
        assert!(rover.set_part_mesh(0, VIPER_SIMPLE) && !rover.collides(0));
        assert!(rover.enable_collision(0, true) && rover.collides(0));
        assert!(rover.enable_collision(0, false) && !rover.collides(0));
        assert!(!rover.set_wheel_mesh("not a mesh"));
        assert!(rover.set_wheel_mesh(VIPER_SIMPLE));
        assert_eq!(rover.collision_shapes().len(), wheels);
        let bad = Material {
            friction: Some(-1.),
            ..Material::default()
        };
        assert!(!rover.set_wheel_contact_material(bad) && !rover.add_floor(0., bad));
        assert!(!rover.add_floor(f64::NAN, Material::default()));
        assert!(rover.add_floor(-9., Material::default()));
        assert!(!rover.add_floor(-9., Material::default()), "one floor only");
        assert_eq!(rover.wheel_type(), WheelType::RealWheel);
    }
    // The wheel material reaches the wheels only, also through a later mesh.
    let ice = Material {
        friction: Some(0.05),
        restitution: Some(0.),
        ..Material::default()
    };
    assert!(viper.set_wheel_contact_material(ice) && viper.set_wheel_mesh(VIPER_SIMPLE));
    assert_eq!(viper.system().bodies()[1].material, ice);
    assert_ne!(viper.system().bodies()[0].material, ice);
}

// A wavy surface of 2 * columns * rows triangles.
fn surface(columns: usize, rows: usize) -> String {
    let mut text = String::new();
    for i in 0..=columns {
        for j in 0..=rows {
            let height = (i * i + j * j) % 7;
            text += &format!("v {i} {j} {height}\n");
        }
    }
    for i in 0..columns {
        for j in 0..rows {
            let a = i * (rows + 1) + j + 1;
            let b = a + rows + 1;
            text += &format!("f {a} {} {b}\nf {} {} {b}\n", a + 1, a + 1, b + 1);
        }
    }
    text
}

#[test]
fn the_largest_collision_meshes_and_one_triangle_more() {
    let mut robot = Viper::new(
        &VIPER,
        Vec3::ZERO,
        Quat::IDENTITY,
        Viper::speed_driver(0., 1.),
    )
    .unwrap();
    // Four wheels of 65536 triangles, the largest mesh, take the whole rover.
    let largest = surface(256, 128);
    assert_eq!(4 * 2 * 256 * 128, MAX_TRIANGLES);
    assert!(!robot.set_wheel_mesh(&surface(257, 128)));
    assert!(robot.set_part_mesh(0, "v 0 0 0\nv 1 0 0\nv 0 1 0\nf 1 2 3\n"));
    assert!(!robot.set_wheel_mesh(&largest));
    let mut robot = Viper::new(
        &VIPER,
        Vec3::ZERO,
        Quat::IDENTITY,
        Viper::speed_driver(0., 1.),
    )
    .unwrap();
    assert!(robot.set_wheel_mesh(&largest));
    assert!(!robot.set_part_mesh(0, VIPER.chassis) && !robot.enable_collision(0, true));
    assert!(robot.set_wheel_mesh(VIPER.wheel) && robot.set_part_mesh(0, VIPER.chassis));
    assert!(robot.enable_collision(0, true));
}
