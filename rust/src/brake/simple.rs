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

/// The brake torque of the last Update: with `lag`, an unlocked brake applies in each step the command of the
/// previous step, as the compiled ChLinkLockBrake does in a system without contacts. It computes its torque in
/// `UpdateForces` (ChLinkLockBrake.cpp:59), which runs in the Update that ends a step (the timestepper's
/// StateScatter), and ChSystem::DoStepDynamics runs no Update at the start of a step unless an NSC system has
/// contacts (ChSystem.cpp:1660-1670), so the torque that ChBrakeSimple::Synchronize sets (ChBrakeSimple.cpp:64)
/// acts from the step after. Without `lag` (the default) the command acts in the step that follows it. A step
/// with NSC contacts uses the new command either way. Returns false and keeps the world for an ID that is not a
/// brake.
pub fn set_brake_lag(world: &mut System, id: usize, lag: bool) -> bool {
    match world.joints.get_mut(id) {
        Some(Joint::Drive(drive)) if drive.brake_state().is_some() => drive.set_stale_residual(lag),
        _ => false,
    }
}

/// The command of the last step that a brake with [set_brake_lag] applies in the next step without contacts, or
/// None before its first step, without the lag, and for an ID that is not a brake.
pub fn brake_lagged_command(world: &System, id: usize) -> Option<f64> {
    let Joint::Drive(drive) = world.joints.get(id)? else {
        return None;
    };
    drive.brake_lagged_command()
}

/// Write the command of the last step of a brake with [set_brake_lag] (None: the next step uses the present
/// command). False, with the world unchanged, for a command outside 0 to 1, a brake without the lag or an ID that
/// is not a brake.
pub fn set_brake_lagged_command(world: &mut System, id: usize, command: Option<f64>) -> bool {
    match world.joints.get_mut(id) {
        Some(Joint::Drive(drive)) => drive.set_brake_lagged_command(command),
        _ => false,
    }
}

/// Return modulation, commanded torque capacity (N·m), and lock status.
pub fn brake_state(world: &System, id: usize) -> Option<BrakeState> {
    let Joint::Drive(drive) = world.joints.get(id)? else {
        return None;
    };
    drive.brake_state()
}

/// The relative spin that the compiled ChLinkLockBrake read in its last Update, as the input of the next step of
/// brake `id` ([crate::drive::Drive::set_brake_tie]): the slip about the brake axis in rad/s, whose sign alone sets
/// the direction of the sliding torque in that step; None reads the spin of the bodies again. For the replay of a
/// compiled table that records it (`compiled_quirks`): in the step that releases a locked hub that spin is rounding
/// noise of the lock. False, with the world unchanged, for an ID that is not a brake or a value that is not finite.
pub fn set_brake_tie(world: &mut System, id: usize, slip: Option<f64>) -> bool {
    let Some(Joint::Drive(drive)) = world.joints.get_mut(id) else {
        return false;
    };
    drive.set_brake_tie(slip)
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

    /// The slip `spin(B) - spin(A)` of a brake about its axis.
    fn slip(world: &System, id: usize) -> f64 {
        let Joint::Drive(drive) = world.joints[id] else {
            panic!("not a drive")
        };
        let (a, b, axis) = drive.brake_mount().unwrap();
        let spin = |i: usize| {
            let body = world.body(i).unwrap();
            if body.fixed {
                0.
            } else {
                body.angular_velocity
                    .dot(world.body(a).unwrap().orientation.rotate(axis))
            }
        };
        spin(b) - spin(a)
    }

    #[test]
    fn a_brake_at_an_exact_tie_turns_the_positive_way_unless_a_tie_is_given() {
        // At zero slip ChLinkLockBrake keeps the positive torque direction (Vdot(relWvel, torque) > 0 is false), and
        // the port applies the impulse that drives the slip positive; a given tie decides by its sign for one step.
        let run = |tie: Option<f64>| {
            let mut world = scene();
            let id = WHEEL.install(&mut world, 0, false).unwrap();
            assert!(set_braking(&mut world, id, 0.5));
            assert_eq!(slip(&world, id), 0.);
            assert!(set_brake_tie(&mut world, id, tie));
            let Joint::Drive(drive) = world.joints[id] else {
                unreachable!()
            };
            assert_eq!(drive.brake_tie(), tie);
            world.step(1e-3).unwrap();
            let Joint::Drive(drive) = world.joints[id] else {
                unreachable!()
            };
            assert_eq!(drive.brake_tie(), None, "the tie lasts one step");
            slip(&world, id)
        };
        let free = run(None);
        assert!(free > 0., "{free}");
        assert_eq!(run(Some(-1e-14)), free);
        let tied = run(Some(1e-14));
        assert!(tied < 0., "{tied}");
        assert!((tied + free).abs() <= 1e-12 * free, "{tied} {free}");

        let mut world = scene();
        let id = WHEEL.install(&mut world, 0, false).unwrap();
        let before = world.joints.clone();
        assert!(!set_brake_tie(&mut world, id, Some(f64::NAN)));
        assert!(!set_brake_tie(&mut world, id, Some(f64::INFINITY)));
        assert!(!set_brake_tie(&mut world, 0, Some(1.)));
        assert!(!set_brake_tie(&mut world, 9, Some(1.)));
        assert_eq!(world.joints, before);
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

    /// A spinning hub braked from the second step: by default the command acts
    /// in the step after it is set; with the lag of the compiled
    /// ChLinkLockBrake (the torque of the last Update) it acts one step later,
    /// and a checkpoint keeps the lagged command.
    #[test]
    fn the_lag_applies_the_command_of_the_previous_step() {
        let dt = 1e-3;
        let speeds = |lag: bool| {
            let mut world = scene();
            let id = WHEEL.install(&mut world, 0, false).unwrap();
            assert!(set_brake_lag(&mut world, id, lag));
            world.body_mut(0).unwrap().angular_velocity = 10. * Vec3::Y;
            let mut out = Vec::new();
            for step in 0..4 {
                assert!(set_braking(
                    &mut world,
                    id,
                    if step == 0 { 0. } else { 0.5 }
                ));
                world.step(dt).unwrap();
                out.push(world.body(0).unwrap().angular_velocity.y);
                assert_eq!(
                    brake_lagged_command(&world, id),
                    lag.then_some(if step == 0 { 0. } else { 0.5 })
                );
            }
            out
        };
        let drop = 400. * dt / scene().body(0).unwrap().inertia.y;
        let (now, lagged) = (speeds(false), speeds(true));
        assert!((now[0] - 10.).abs() < 1e-9 && (lagged[0] - 10.).abs() < 1e-9);
        assert!((now[0] - now[1] - drop).abs() < 1e-6 * drop, "{now:?}");
        assert!((lagged[1] - 10.).abs() < 1e-9, "{lagged:?}");
        assert!(
            (lagged[1] - lagged[2] - drop).abs() < 1e-6 * drop,
            "{lagged:?}"
        );
        assert!(
            (lagged[3] - now[2]).abs() < 1e-6 * drop,
            "{now:?} {lagged:?}"
        );
        // Not a brake: refused, nothing changes.
        let mut world = scene();
        let id = WHEEL.install(&mut world, 0, false).unwrap();
        let initial = world.joints.clone();
        assert!(!set_brake_lag(&mut world, 0, true));
        assert!(!set_brake_lagged_command(&mut world, id, Some(0.5)));
        assert!(set_brake_lag(&mut world, id, true));
        assert!(!set_brake_lagged_command(&mut world, id, Some(1.5)));
        assert!(set_brake_lagged_command(&mut world, id, Some(0.5)));
        assert_eq!(brake_lagged_command(&world, id), Some(0.5));
        assert!(set_brake_lag(&mut world, id, false));
        assert_eq!(brake_lagged_command(&world, id), None);
        assert_ne!(world.joints, initial);
    }
}
