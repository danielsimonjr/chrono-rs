//! COLLADA scene coordinates and the R2D2 gripper's URDF collision frames.
use chrono_rs::{
    math::{Frame, Vec3},
    surface::TriangleMesh,
    urdf::{FloatingState, Ground, JointState, Robot},
};

const FINGER: &str = include_str!("../../data/robot/r2d2/meshes/l_finger.dae");
const TIP: &str = include_str!("../../data/robot/r2d2/meshes/l_finger_tip.dae");

fn check_geometry(
    text: &str,
    points: usize,
    triangles: usize,
    lower: Vec3,
    upper: Vec3,
    area: f64,
) {
    let mesh = TriangleMesh::from_collada(text).unwrap();
    assert_eq!(mesh.vertices().len(), points);
    assert_eq!(mesh.faces().len(), triangles);
    let mut lo = mesh.vertices()[0];
    let mut hi = lo;
    for &p in mesh.vertices() {
        lo = Vec3::new(lo.x.min(p.x), lo.y.min(p.y), lo.z.min(p.z));
        hi = Vec3::new(hi.x.max(p.x), hi.y.max(p.y), hi.z.max(p.z));
    }
    assert!((lo - lower).norm() < 1e-12, "{lo:?} vs {lower:?}");
    assert!((hi - upper).norm() < 1e-12, "{hi:?} vs {upper:?}");
    assert!((mesh.area() - area).abs() < 1e-13, "area {}", mesh.area());
}

#[test]
fn finger_scene_uses_nonuniform_scale_and_y_up() {
    // Computed directly from the POSITION array as (0.1 x, -0.10125 z,
    // 0.1 y), using every other index in <p> to skip texture coordinates.
    check_geometry(
        FINGER,
        1002,
        2000,
        Vec3::new(-0.009173892, -0.0280991835, -0.008981812),
        Vec3::new(0.09539831, 0.028096986375, 0.04577317),
        0.019574810263849232,
    );
}

#[test]
fn tip_scene_preserves_small_facets() {
    // The tip uses uniform 0.1 scaling. Its smallest face is 3.65e-10 m².
    check_geometry(
        TIP,
        502,
        1000,
        Vec3::new(-0.02559809, -0.0114866, -0.01594076),
        Vec3::new(0.0312244, 0.01148278, 0.02880087),
        0.00533718950818677,
    );
}

#[test]
fn both_sides_of_the_gripper_sample_the_same_scene_in_different_poses() {
    let mut robot = Robot::parse(include_str!("../../data/robot/r2d2/r2d2.urdf")).unwrap();
    let state = FloatingState {
        root: Frame::IDENTITY,
        linear: Vec3::ZERO,
        angular: Vec3::ZERO,
        joints: JointState {
            position: vec![0.; robot.joints.len()],
            velocity: vec![0.; robot.joints.len()],
        },
    };
    // Place the plane 1 cm below the gripper origin. Unit stiffness makes
    // the change in support force equal to the sum of vertex penetrations.
    let plane = Ground {
        height: 0.19,
        stiffness: 1.,
        damping: 0.,
        friction: 0.,
        slip_speed: 0.01,
    };
    let mut before = robot.ground_loads(&state, plane).unwrap();
    // Independent sums of max(0, -0.01 - y sin(a) - z cos(a)) over the
    // scene vertices, with a = 0 for the left and -3.1415 for the right.
    for (name, text, count, contacts, force) in [
        ("meshes/l_finger.dae", FINGER, 1002, 337, 7.224616883886934),
        ("meshes/l_finger_tip.dae", TIP, 502, 258, 2.1216279958322968),
    ] {
        let mesh = TriangleMesh::from_collada(text).unwrap();
        assert_eq!(robot.attach_mesh(name, &mesh).unwrap(), count);
        let after = robot.ground_loads(&state, plane).unwrap();
        assert_eq!(after.contacts - before.contacts, contacts);
        let delta = after.effort[2] - before.effort[2];
        assert!((delta - force).abs() < 1e-10, "{name}: {delta} vs {force}");
        before = after;
    }
}
