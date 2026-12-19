//! Compare the WebAssembly mesh-gripper trace to native URDF dynamics.
//! A 60 mm square mesh pad and a spherical jaw close on a horizontal rail.
use chrono_rs::{
    math::{Frame, Vec3},
    surface::TriangleMesh,
    urdf::{JointState, Robot, SelfContact},
};
use std::{env, fs};

const PAD: &str = "
v 30 -30 -30
v 30 30 -30
v 30 30 30
v 30 -30 30
f 1 2 3 4";
const XML: &str = r#"<robot name="gripper">
  <link name="rail"/>
  <link name="pad">
    <inertial><mass value="1"/>
      <inertia ixx=".0006" iyy=".0006" izz=".0006" ixy="0" ixz="0" iyz="0"/></inertial>
    <collision><geometry><mesh filename="pad.obj" scale=".001 .001 .001"/></geometry></collision>
  </link>
  <link name="ball">
    <inertial><mass value="1"/>
      <inertia ixx=".00036" iyy=".00036" izz=".00036" ixy="0" ixz="0" iyz="0"/></inertial>
    <collision><geometry><sphere radius=".03"/></geometry></collision>
  </link>
  <joint name="left" type="prismatic">
    <parent link="rail"/><child link="pad"/><origin xyz="-.03 0 0"/><axis xyz="1 0 0"/>
    <limit lower="-.01" upper=".01" effort="10" velocity="1"/>
  </joint>
  <joint name="right" type="prismatic">
    <parent link="rail"/><child link="ball"/><origin xyz=".031 0 0"/><axis xyz="1 0 0"/>
    <limit lower="-.01" upper=".01" effort="10" velocity="1"/>
  </joint>
</robot>"#;

fn main() {
    let path = env::args_os().nth(1).expect("expected mesh-gripper.csv");
    let csv = fs::read_to_string(path).unwrap();
    let mut rows = csv.lines().skip(1);
    let mut robot = Robot::parse(XML).unwrap();
    let pad = TriangleMesh::from_obj(PAD).unwrap();
    assert_eq!(robot.attach_mesh("pad.obj", &pad).unwrap(), 4);
    assert!(robot.self_pairs().unwrap().is_empty());
    let config = SelfContact {
        pairs: robot.self_pairs_with_meshes().unwrap(),
        stiffness: 20000.,
        damping: 200.,
        friction: 0.,
        slip_speed: 0.01,
    };
    assert_eq!(config.pairs, [(1, 2)]);
    let root = Frame::IDENTITY;
    let gravity = -9.81 * Vec3::Z;
    let dt = 0.00005;
    let mut state = JointState {
        position: vec![0.; 2],
        velocity: vec![0.; 2],
    };
    let mut worst = 0_f64;
    for step in 0..=2000 {
        if step > 0 {
            state = robot
                .step_self(root, &state, &[10., -10.], gravity, dt, &config)
                .unwrap();
        }
        if step % 50 != 0 {
            continue;
        }
        let load = robot
            .self_loads(root, &state.position, &state.velocity, &config)
            .unwrap();
        let gap = 0.001 + state.position[1] - state.position[0];
        let (vl, vr) = (state.velocity[0], state.velocity[1]);
        let (fl, fr) = (load.effort[0], load.effort[1]);
        assert_eq!(load.contacts, usize::from(gap < 0.));
        assert!((fl + fr).abs() < 1e-10 && (vl + vr).abs() < 1e-12);

        // From rest, contact starts at 10 ms. The relative compression of
        // the two jaws is critically damped with reduced mass 0.5 kg.
        let t = step as f64 * dt;
        let u = t - 0.01;
        let (clearance, speed, force) = if u < 0. {
            (0.001 - 10. * t * t, 10. * t, 0.)
        } else {
            let decay = (-200. * u).exp();
            (
                -0.0005 + (0.0005 - 0.1 * u) * decay,
                (0.1 - 10. * u) * decay,
                10. + (30. - 2000. * u) * decay,
            )
        };
        assert!((gap - clearance).abs() < 6e-6);
        assert!((vl - speed).abs() < 4e-4 && (fr - force).abs() < 0.15);
        let energy =
            (vl * vl + vr * vr) / 2. + 10000. * load.max_depth.powi(2) + 10. * gap + 0.0025;
        let mut fields = rows.next().expect("missing gripper sample").split(',');
        for value in [t, gap, vl, vr, fl, fr, load.contacts as f64, force, energy] {
            let measured: f64 = fields.next().unwrap().parse().unwrap();
            let error = (value - measured).abs();
            assert!(error < 1e-9, "step {step}, {value} vs {measured}");
            worst = worst.max(error);
        }
        assert!(fields.next().is_none());
    }
    assert!(rows.next().is_none());
    println!("41 mesh gripper samples, maximum absolute difference {worst:e}");
}
