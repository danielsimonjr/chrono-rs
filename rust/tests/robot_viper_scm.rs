//! Replay of `robot-viper-scm.csv`: the real C++ Viper with its wheel meshes on SCMTerrain
//! (src/tests/rust/robot-viper-scm.sh), set up as demo_ROBOT_Viper_SCM, with the rays of Bullet (variant 0) and the
//! double precision reference rays (variant 1).
use chrono_rs::{
    math::{Frame, Quat, Vec3},
    robot::{
        rover_parts::{RoverModel, SoilRays},
        viper::{Meshes, Part, Viper, Wheel},
    },
    scm::{ActiveDomain, Bulldozing, Grid},
    soil::Soil,
};

const CSV: &str = include_str!("robot-viper-scm.csv");
const DELTA: f64 = 0.02;
// Part indices of V_LF, V_RF, V_LB and V_RB.
const WHEELS: [usize; 4] = [1, 5, 9, 13];
/// Bounds of position in m, velocities in m/s and rad/s, soil force in N, soil torque in N m and node levels in m.
///
/// Reference rays: velocities hold 1e-9 as in robot_viper_step.rs, and 40 steps of 1 ms turn that into 4e-11 m. The
/// damping of 3e4 Pa s/m over 200 nodes of 4e-4 m^2 gives 2.4e3 N s/m and the elastic stiffness of 2e8 Pa/m 1.6e7 N/m,
/// so the force holds 1e-3 N.
const REFERENCE: [f64; 5] = [1e-10, 1e-9, 1e-3, 1e-3, 1e-10];
/// Bullet returns the hit points in single precision: 1.5e-8 m at a height of 0.25 m, which are 3 Pa or 1.2e-3 N on
/// one node and 0.24 N on 200 nodes at worst. On 5 kg wheels that is 0.05 m/s^2 for 40 ms, 2e-3 m/s and 4e-5 m.
const BULLET: [f64; 5] = [4e-5, 2e-3, 0.24, 0.24, 4e-5];

macro_rules! data {
    ($file:literal) => {
        include_str!(concat!("../../data/robot/viper/col/viper_", $file, ".obj"))
    };
}

const MESHES: Meshes = Meshes {
    chassis: data!("chassis"),
    wheel: data!("wheel"),
    upper_left: data!("L_up_sus"),
    upper_right: data!("R_up_sus"),
    lower_left: data!("L_bt_sus"),
    lower_right: data!("R_bt_sus"),
    upright_left: data!("L_steer"),
    upright_right: data!("R_steer"),
};

fn viper(speed: f64) -> Viper {
    let tilt = Quat::from_axis_angle(Vec3::X, 0.004) * Quat::from_axis_angle(Vec3::Y, 0.003);
    let start = Vec3::new(0., 0., 0.5);
    let mut robot = Viper::new(&MESHES, start, tilt, Viper::speed_driver(0., speed)).unwrap();
    robot.set_compiled_quirks(true);
    assert!(robot.use_smooth_contacts());
    robot
}

fn grid(soft: bool) -> Grid {
    let firm = Soil {
        k_phi: 2e6,
        k_c: 0.,
        n: 1.1,
        cohesion: 0.,
        friction_deg: 30.,
        janosi: 0.01,
        elastic: 2e8,
        damping: 3e4,
    };
    let loose = Soil {
        k_phi: 2e5,
        k_c: 3e5,
        elastic: 3e6,
        damping: 1e3,
        ..firm
    };
    let turn = Quat::from_axis_angle(Vec3::Z, 0.25);
    let strong = Bulldozing {
        erosion_angle_deg: 55.,
        flow_factor: 1.,
        iterations: 5,
        propagations: 6,
    };
    let weak = Bulldozing {
        erosion_angle_deg: 10.,
        flow_factor: 1.,
        iterations: 3,
        propagations: 0,
    };
    let (soil, bulldozing) = if soft { (loose, weak) } else { (firm, strong) };
    let mut grid = Grid::centered(3., 3., DELTA, soil)
        .and_then(|g| g.with_reference_frame(Frame::new(Vec3::new(0.01, 0., 0.244), turn)))
        .and_then(|g| g.with_bulldozing(bulldozing))
        .unwrap();
    grid.set_compiled_quirks(true);
    for body in WHEELS {
        assert!(grid.add_active_domain(ActiveDomain {
            body,
            center: Vec3::ZERO,
            dimensions: Vec3::new(0.6, 0.4, 0.6),
        }));
    }
    grid
}

fn rows(kind: f64, variant: f64) -> Vec<Vec<f64>> {
    CSV.lines()
        .map(|l| {
            l.split(',')
                .map(|x| x.parse().unwrap())
                .collect::<Vec<f64>>()
        })
        .filter(|v| v[0] == kind && v[1] == variant)
        .collect()
}

fn replay(variant: f64, rays: SoilRays, bound: [f64; 5]) {
    let mut robot = viper(if variant == 2. { 12. } else { 2. });
    assert!(robot.soil().is_none() && robot.soil_load(1).is_none());
    assert!(robot.set_soil(grid(variant == 2.), rays));
    let mut worst = [0f64; 5];
    let mut error = |class: usize, a: f64, b: f64| {
        assert!(a.is_finite());
        worst[class] = worst[class].max((a - b).abs());
    };
    let (states, counts) = (rows(0., variant), rows(1., variant));
    let steps = if variant == 2. { 60 } else { 40 };
    assert_eq!((states.len(), counts.len()), (steps, steps));
    let mut loaded = 0;
    for (step, (v, count)) in states.iter().zip(&counts).enumerate() {
        if step == 10 {
            assert!(robot.control_mut().set_steering(0.25));
        }
        robot.step(1e-3).unwrap();
        let chassis = robot.part_motion(Part::Chassis).unwrap();
        let (p, q) = (chassis.frame.position, chassis.frame.rotation);
        let sign = if q.w * v[6] < 0. { -1. } else { 1. };
        let pose = [
            p.x,
            p.y,
            p.z,
            q.w * sign,
            q.x * sign,
            q.y * sign,
            q.z * sign,
        ];
        pose.iter()
            .zip(&v[3..10])
            .for_each(|(a, b)| error(0, *a, *b));
        let vectors = |list: &[Vec3]| {
            list.iter()
                .flat_map(|v| [v.x, v.y, v.z])
                .collect::<Vec<_>>()
        };
        let motion = vectors(&[chassis.velocity, chassis.angular_velocity]);
        motion
            .iter()
            .zip(&v[10..16])
            .for_each(|(a, b)| error(1, *a, *b));
        for (k, wheel) in Wheel::ALL.into_iter().enumerate() {
            let spin = robot
                .part_motion(Part::Wheel(wheel))
                .unwrap()
                .angular_velocity;
            let (force, torque) = robot.soil_load(WHEELS[k]).unwrap();
            loaded += usize::from(force.z > 1.);
            let at = 16 + 9 * k;
            for (class, (a, b)) in [spin, force, torque]
                .into_iter()
                .zip(v[at..].chunks(3))
                .enumerate()
            {
                vectors(&[a])
                    .iter()
                    .zip(b)
                    .for_each(|(a, b)| error(class + 1, *a, *b));
            }
        }
        let (stats, soil) = (robot.soil().unwrap().stats(), robot.soil().unwrap());
        let got = [
            stats.ray_casts,
            stats.hits,
            stats.patches,
            soil.erosion_node_count(),
        ];
        assert_eq!(got.map(|n| n as f64), count[3..7], "step {step}");
    }
    // At least one wheel for the whole drive.
    assert!(loaded >= 40, "{loaded}");
    let nodes = rows(2., variant);
    assert_eq!(nodes.len(), [223, 205, 179][variant as usize]);
    let mut pressed = 0;
    for v in &nodes {
        let cell = robot
            .soil()
            .unwrap()
            .node((v[2] + 75.) as usize, (v[3] + 75.) as usize)
            .unwrap();
        error(4, cell.level, v[4]);
        error(4, cell.history.plastic_sinkage, v[6]);
        pressed += usize::from(v[6] > 0.);
    }
    assert!(pressed > 10, "{pressed}");
    println!(
        "robot-viper-scm variant {variant}: {} samples, largest errors {worst:?}",
        2 * steps + nodes.len()
    );
    for (e, b) in worst.iter().zip(bound) {
        assert!(*e <= b, "variant {variant}: {worst:?} above {bound:?}");
    }
}

#[test]
fn reference_rays_match_the_compiled_rover() {
    replay(1., SoilRays::Reference, REFERENCE);
}

// A soil whose pressure depends on the patch shape, and erosion of the patch boundary alone.
#[test]
fn soft_soil_matches_the_compiled_rover() {
    replay(2., SoilRays::Reference, REFERENCE);
}

#[test]
fn bullet_rays_match_the_compiled_rover() {
    replay(0., SoilRays::Bullet, BULLET);
}

// A refused grid leaves the rover without a soil.
#[test]
fn refused_soils_change_nothing() {
    let mut robot = viper(2.);
    let mut taken = grid(false);
    taken.add_body(WHEELS[0], None, None).unwrap();
    assert!(!robot.set_soil(taken, SoilRays::Bullet));
    let mut outside = grid(false);
    assert!(outside.add_active_domain(ActiveDomain {
        body: 1000,
        center: Vec3::ZERO,
        dimensions: Vec3::splat(1.),
    }));
    assert!(!robot.set_soil(outside, SoilRays::Bullet));
    assert!(robot.soil().is_none());
    robot.step(1e-3).unwrap();
    assert!(robot.set_soil(grid(false), SoilRays::default()) && robot.soil_load(1000).is_none());
}
