//! Simple wheel and track brakes acting across an existing revolute hub.
use crate::{
    drive::{BrakeState, Drive},
    joints::{Joint, Rotation},
    math::{Frame, Vec3},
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

/// ChBrakeSimple::GetBrakeSpeed, the magnitude of relative angular
/// velocity between the disc and caliper, in rad/s.
pub fn brake_speed(world: &System, id: usize) -> Option<f64> {
    let Joint::Drive(drive) = world.joints.get(id)? else {
        return None;
    };
    let (a, b, _) = drive.brake_mount()?;
    let spin = |id| {
        let body = world.body(id)?;
        Some(if body.fixed {
            Vec3::ZERO
        } else {
            body.angular_velocity
        })
    };
    let speed = (spin(a)? - spin(b)?).norm();
    speed.is_finite().then_some(speed)
}

/// Set the brake modulation for a simple brake joint. As in
/// ChLinkLockRevolute::Lock, entering or leaving lock reattaches the
/// second marker to the first marker's current pose on a lock hub.
pub fn set_braking(world: &mut System, id: usize, braking: f64) -> bool {
    let Some(&Joint::Drive(mut drive)) = world.joints.get(id) else {
        return false;
    };
    let Some((a, b, axis)) = drive.brake_mount() else {
        return false;
    };
    let locked = drive.brake_state().unwrap().locked;
    if !drive.set_braking(braking) {
        return false;
    }
    if locked != drive.brake_state().unwrap().locked {
        // Drives store the body pair and brake axis. Match the attached
        // revolute even after a checkpoint, without relying on joint order.
        let mut hubs = world
            .joints
            .iter()
            .enumerate()
            .filter_map(|(index, joint)| {
                let Joint::Anchored {
                    a: first,
                    b: second,
                    local_a,
                    rotation: Rotation::LockRevolute { marker_a, .. },
                    ..
                } = *joint
                else {
                    return None;
                };
                (a == first && b == second && (marker_a.rotate(Vec3::Z) - axis).norm() < 1e-10)
                    .then_some((index, local_a, marker_a))
            });
        if let Some((index, local_a, marker_a)) = hubs.next() {
            if hubs.next().is_some() {
                return false;
            }
            let (Some(first), Some(second)) = (world.body(a), world.body(b)) else {
                return false;
            };
            if first.validate().is_err() || second.validate().is_err() {
                return false;
            }
            let absolute = first.frame() * Frame::new(local_a, marker_a);
            let marker = second.frame().inverse() * absolute;
            if !marker.position.is_finite() || !marker.rotation.is_finite() {
                return false;
            }
            world.joints[index] = Joint::Anchored {
                a,
                b,
                local_a,
                local_b: marker.position,
                rotation: Rotation::LockRevolute {
                    marker_a,
                    marker_b: marker.rotation,
                },
            };
        }
    }
    world.joints[id] = Joint::Drive(drive);
    true
}

/// `ChBrake::EnableLocking` of an installed wheel brake. The present braking
/// input acts under the new setting at once: disabling locking releases a
/// locked hub. Returns false and keeps the world for an ID that is not a
/// brake.
pub fn set_brake_locking(world: &mut System, id: usize, can_lock: bool) -> bool {
    set_brake_locking_with(world, id, can_lock, false)
}

/// [set_brake_locking] with `compiled_quirks`: disabling locking keeps a
/// locked hub locked, whatever the braking input, until locking is enabled
/// again and a braking input of at most 0.99 releases it. ChBrakeSimple::
/// Synchronize returns before it reads the lock state when locking is
/// disabled (ChBrakeSimple.cpp line 67), so a brake locked at that time
/// stays locked.
pub fn set_brake_locking_with(
    world: &mut System,
    id: usize,
    can_lock: bool,
    compiled_quirks: bool,
) -> bool {
    let Some(braking) = brake_state(world, id).map(|s| s.modulation) else {
        return false;
    };
    if compiled_quirks && !can_lock {
        let Some(Joint::Drive(drive)) = world.joints.get_mut(id) else {
            return false;
        };
        return drive.set_can_lock(false);
    }
    if !set_braking(world, id, 0.) {
        return false;
    }
    let Some(Joint::Drive(drive)) = world.joints.get_mut(id) else {
        return false;
    };
    drive.set_can_lock(can_lock) && set_braking(world, id, braking)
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
    fn comments_are_skipped_as_in_read_file_json() {
        // ReadFileJSON parses with kParseCommentsFlag: this file loads as
        // BrakeSimple with 800 N·m, and an unterminated block is an error.
        let text = "/* ChBrakeSimple */ {\"Type\":\"Brake\", // wheel\n\"Template\":\"BrakeSimple\",/**/\"Maximum Torque\":800 /* end **/} // tail";
        assert_eq!(SimpleBrakeSpec::from_json(text), Some(WHEEL));
        let open = r#"{"Type":"Brake","Template":"BrakeSimple","Maximum Torque":800} /* open"#;
        assert_eq!(SimpleBrakeSpec::from_json(open), None);
        assert_eq!(SimpleBrakeSpec::from_json(&open.replace("/*", "/")), None);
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
