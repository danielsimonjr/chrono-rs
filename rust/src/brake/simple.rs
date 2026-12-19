//! Simple wheel and track brakes acting across an existing revolute hub.
use crate::{
    drive::{BrakeState, Drive},
    joints::{Joint, Rotation},
    math::Vec3,
    physics::System,
    vehicle_json::Object,
};

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct SimpleBrakeSpec {
    /// Full braking torque in N·m.
    pub max_torque: f64,
    /// TrackBrakeSimple does not support wheel locking.
    pub tracked: bool,
}

impl SimpleBrakeSpec {
    pub fn valid(self) -> bool {
        self.max_torque.is_finite() && self.max_torque > 0.
    }

    /// Read a Chrono BrakeSimple or TrackBrakeSimple part description.
    pub fn from_json(text: &str) -> Option<Self> {
        let fields = Object::parse(text)?;
        let tracked = match fields.part()? {
            ("Brake", "BrakeSimple") => false,
            ("TrackBrake", "TrackBrakeSimple") => true,
            _ => return None,
        };
        let spec = Self {
            max_torque: fields.number("Maximum Torque")?,
            tracked,
        };
        spec.valid().then_some(spec)
    }

    /// Add a released brake using the hub's body order and current hinge
    /// direction. The returned joint ID addresses the new brake.
    pub fn install(self, world: &mut System, hub: usize, can_lock: bool) -> Option<usize> {
        if !self.valid() || (self.tracked && can_lock) {
            return None;
        }
        let Joint::Anchored {
            a,
            b,
            local_a,
            local_b,
            rotation,
        } = *world.joints.get(hub)?
        else {
            return None;
        };
        if !local_a.is_finite() || !local_b.is_finite() {
            return None;
        }
        let unit = |norm: f64| (norm - 1.).abs() <= 1e-10;
        let axis_a = match rotation {
            Rotation::Hinge { axis_a, axis_b } if unit(axis_a.norm()) && unit(axis_b.norm()) => {
                axis_a
            }
            Rotation::LockRevolute { marker_a, marker_b }
                if unit(marker_a.norm()) && unit(marker_b.norm()) =>
            {
                marker_a.rotate(Vec3::Z)
            }
            _ => return None,
        };
        let axis = world.body(a)?.direction_to_world(axis_a);
        let drive = Drive::brake(a, b, axis, self.max_torque, can_lock, world.bodies())?;
        let id = world.joints.len();
        world.joints.push(Joint::Drive(drive));
        Some(id)
    }
}

/// Set the brake modulation for a simple brake joint.
pub fn set_braking(world: &mut System, id: usize, braking: f64) -> bool {
    let Some(Joint::Drive(drive)) = world.joints.get_mut(id) else {
        return false;
    };
    drive.set_braking(braking)
}

/// Return modulation, commanded torque capacity (N·m), and lock status.
pub fn brake_state(world: &System, id: usize) -> Option<BrakeState> {
    let Joint::Drive(drive) = world.joints.get(id)? else {
        return None;
    };
    drive.brake_state()
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::{math::Quat, physics::Body};

    const WHEEL: SimpleBrakeSpec = SimpleBrakeSpec {
        max_torque: 800.,
        tracked: false,
    };
    const TRACK: SimpleBrakeSpec = SimpleBrakeSpec {
        tracked: true,
        ..WHEEL
    };

    fn scene() -> System {
        let mut world = System::new(Vec3::ZERO);
        world.add_body(Body::new(1., Vec3::ZERO).unwrap());
        let mut mount = Body::new(1., Vec3::ZERO).unwrap();
        mount.orientation = Quat::from_axis_angle(Vec3::Z, 0.5);
        mount.fixed = true;
        world.add_body(mount);
        let hub = Joint::revolute(1, 0, Vec3::ZERO, Vec3::Y, world.bodies()).unwrap();
        let ball = Joint::spherical(0, 1, Vec3::ZERO, world.bodies()).unwrap();
        world.joints.extend([hub, ball]);
        world
    }

    #[test]
    fn requires_matching_template_and_positive_torque() {
        let text = r#"{"Type":"Brake","Template":"BrakeSimple","Maximum Torque":800}"#;
        assert_eq!(SimpleBrakeSpec::from_json(text), Some(WHEEL));
        assert_eq!(
            SimpleBrakeSpec::from_json(&text.replace("Brake", "TrackBrake")),
            Some(TRACK)
        );
        for invalid in [
            text.replace("BrakeSimple", "TrackBrakeSimple"),
            text.replace("BrakeSimple", "BrakeShafts"),
            text.replace("Maximum Torque", "Torque"),
            text.replace("800", "0"),
            text.replace("800", "-20"),
            text.replace("800", "1e500"),
            text.replace("800", r#""800""#),
            text.replace("800", r#"800, "Maximum Torque":20"#),
        ] {
            assert!(SimpleBrakeSpec::from_json(&invalid).is_none(), "{invalid}");
        }
    }

    #[test]
    fn brakes_start_released_and_use_a_separate_joint_id() {
        for (spec, can_lock) in [(WHEEL, true), (WHEEL, false), (TRACK, false)] {
            let mut world = scene();
            let id = spec.install(&mut world, 0, can_lock).unwrap();
            assert_eq!(id, 2);
            assert_eq!(
                brake_state(&world, id),
                Some(BrakeState {
                    modulation: 0.,
                    capacity: 0.,
                    locked: false
                })
            );
            assert!(set_braking(&mut world, id, 0.25));
            assert_eq!(
                brake_state(&world, id),
                Some(BrakeState {
                    modulation: 0.25,
                    capacity: 200.,
                    locked: false
                })
            );
            assert!(!set_braking(&mut world, id, f64::NAN));
            assert_eq!(
                brake_state(&world, id),
                Some(BrakeState {
                    modulation: 0.25,
                    capacity: 200.,
                    locked: false
                })
            );
        }
    }

    #[test]
    fn lock_revolute_uses_marker_z_in_the_mount_frame() {
        let mut world = scene();
        let mount = world.body(1).unwrap().orientation;
        // The first marker cycles X, Y, Z, so the axle is local X.
        let marker_a = Quat::new(0.5, 0.5, 0.5, 0.5);
        let marker_b = mount * marker_a;
        let hub = |marker_a, marker_b| Joint::Anchored {
            a: 1,
            b: 0,
            local_a: Vec3::ZERO,
            local_b: Vec3::ZERO,
            rotation: Rotation::LockRevolute { marker_a, marker_b },
        };
        for invalid in [
            Quat::new(0., 0., 0., 0.),
            Quat::new(2., 0., 0., 0.),
            Quat::new(f64::NAN, 0., 0., 0.),
        ] {
            for joint in [hub(invalid, marker_b), hub(marker_a, invalid)] {
                world.joints[0] = joint;
                assert!(WHEEL.install(&mut world, 0, true).is_none());
                assert_eq!(world.joints.len(), 2);
            }
        }
        world.joints[0] = hub(marker_a, marker_b);
        let id = WHEEL.install(&mut world, 0, true).unwrap();
        let axis = world.body(1).unwrap().direction_to_world(Vec3::X);
        let expected = Drive::brake(1, 0, axis, WHEEL.max_torque, true, world.bodies()).unwrap();
        assert_eq!(world.joints[id], Joint::Drive(expected));
        assert!(set_braking(&mut world, id, 1.));
        assert!(brake_state(&world, id).unwrap().locked);
    }

    #[test]
    fn invalid_installation_and_controls_leave_the_world_unchanged() {
        let mut world = scene();
        let initial = world.joints.clone();
        assert!(TRACK.install(&mut world, 0, true).is_none());
        for value in [0., -1., f64::NAN, f64::INFINITY] {
            let spec = SimpleBrakeSpec {
                max_torque: value,
                ..WHEEL
            };
            assert!(spec.install(&mut world, 0, false).is_none());
        }
        for id in [1, usize::MAX] {
            assert!(WHEEL.install(&mut world, id, false).is_none());
            assert!(!set_braking(&mut world, id, 0.25));
            assert!(brake_state(&world, id).is_none());
        }
        assert_eq!(world.joints, initial);
    }
}
