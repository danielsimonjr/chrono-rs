//! A two-axis probe measures the side, rim and flat caps of a short wheel.
use chrono_rs::{
    math::{Frame, Quat, Vec3},
    urdf::{Robot, SelfContact},
};

// The two slides report the radial and axial force components in wheel axes.
const PROBE: &str = r#"<robot name="wheel_probe">
  <link name="wheel">
    <collision>
      <origin xyz="0.2 -0.1 0.3" rpy="0.4 -0.3 0.7"/>
      <geometry><cylinder radius="0.12" length="0.123"/></geometry>
    </collision>
  </link>
  <link name="slide"/>
  <link name="probe">
    <collision><geometry><sphere radius="0.02"/></geometry></collision>
  </link>
  <joint name="radial" type="prismatic">
    <parent link="wheel"/><child link="slide"/>
    <origin xyz="0.2 -0.1 0.3" rpy="0.4 -0.3 0.7"/>
    <axis xyz="1 0 0"/><limit lower="-1" upper="1"/>
  </joint>
  <joint name="axial" type="prismatic">
    <parent link="slide"/><child link="probe"/>
    <axis xyz="0 0 1"/><limit lower="-1" upper="1"/>
  </joint>
</robot>"#;

fn check(position: [f64; 2], penetration: f64, effort: [f64; 2]) {
    let robot = Robot::parse(PROBE).unwrap();
    let moved = Frame::new(
        Vec3::new(3., 1., -7.),
        Quat::from_axis_angle(Vec3::new(-1., 2., 0.5), 1.2),
    );
    for pair in [(0, 2), (2, 0)] {
        let config = SelfContact {
            pairs: vec![pair],
            stiffness: 1000.,
            damping: 0.,
            friction: 0.,
            slip_speed: 0.01,
        };
        for root in [Frame::IDENTITY, moved] {
            let loads = robot
                .self_loads(root, &position, &[0.; 2], &config)
                .unwrap();
            assert_eq!(
                loads.contacts,
                usize::from(penetration > 0.),
                "probe {position:?}"
            );
            assert!((loads.max_depth - penetration).abs() < 1e-12);
            assert_eq!(loads.effort.len(), effort.len());
            for (actual, expected) in loads.effort.iter().zip(effort) {
                assert!(
                    (actual - expected).abs() < 1e-9,
                    "{position:?} {pair:?} {loads:?}"
                );
            }
        }
    }
}

#[test]
fn short_wheel_transmits_radial_load_on_both_sides() {
    for sign in [1., -1.] {
        check([sign * 0.13, 0.], 0.01, [sign * 10., 0.]);
    }
}

#[test]
fn offset_probe_meets_flat_caps_at_half_height() {
    for sign in [1., -1.] {
        check([0.1, sign * 0.0715], 0.01, [0., sign * 10.]);
    }
}

#[test]
fn rim_load_resolves_into_both_slides() {
    // The center is 6 mm outside the side and 8 mm above the cap.
    check([0.126, 0.0695], 0.01, [6., 8.]);
}

#[test]
fn probe_clear_of_the_cap_or_rim_generates_no_force() {
    check([0.1, 0.082], 0., [0.; 2]);
    // A 15 mm offset in each direction clears the rim despite overlapping bounds.
    check([0.135, 0.0765], 0., [0.; 2]);
}
