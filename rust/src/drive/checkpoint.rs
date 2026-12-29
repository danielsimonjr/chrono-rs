//! Persist body-local motor frames directly. Reconstructing them with the
//! world-space constructors would change their reference pose after motion.
use super::{frames, Drive, Kind};
use crate::shaft::SetpointState;
use crate::{
    archive::{Reader, Writer},
    math::{Quat, Vec3},
    physics::Body,
};

fn unit_axis(r: &mut Reader<'_>) -> Option<Vec3> {
    let axis = r.vec3()?;
    ((axis.norm() - 1.0).abs() <= 1e-10).then_some(axis)
}

impl Drive {
    pub(crate) fn write(&self, w: &mut Writer) -> Option<()> {
        w.usize(self.a)?;
        w.usize(self.b)?;
        w.vec3(self.axis_a)?;
        w.f64(self.speed)?;
        w.bool(self.limit.is_some())?;
        if let Some(limit) = self.limit {
            w.f64(limit)?;
        }
        match self.kind {
            Kind::Rotation { neutral, measured } => {
                if neutral == Quat::IDENTITY && measured == 0. {
                    return w.u8(0);
                }
                w.u8(29)?;
                w.quat(neutral)?;
                w.f64(measured)
            }
            Kind::Brake {
                max_torque,
                modulation,
                can_lock,
                locked,
                updated,
                tie,
            } => {
                // Tag 18: locked while locking is disabled, the one state in
                // which the lock does not follow from the command. Tags 21 and
                // 22 are tags 5 and 18 of a brake with the torque of the last
                // Update and add the command of its last step. Tags 23 to 26
                // are tags 5, 18, 21 and 22 with the slip of Drive::set_brake_tie
                // for the next step after the other fields.
                let follows = locked == (can_lock && modulation > 0.99);
                let tag = match (self.stale, follows) {
                    (false, true) => 5,
                    (false, false) => 18,
                    (true, true) => 21,
                    (true, false) => 22,
                };
                w.u8(match (tie.is_some(), tag) {
                    (false, tag) => tag,
                    (true, 5) => 23,
                    (true, 18) => 24,
                    (true, 21) => 25,
                    (true, _) => 26,
                })?;
                w.f64(max_torque)?;
                w.f64(modulation)?;
                w.bool(can_lock)?;
                if self.stale {
                    w.bool(updated.is_some())?;
                    w.f64(updated.unwrap_or(0.))?;
                }
                if let Some(tie) = tie {
                    w.f64(tie)?;
                }
                Some(())
            }
            Kind::Linear { local_a, local_b } => {
                if local_a == Vec3::ZERO {
                    w.u8(1)?;
                } else {
                    w.u8(30)?;
                    w.vec3(local_a)?;
                }
                w.vec3(local_b)
            }
            Kind::TrackedLinear {
                local_a,
                local_b,
                target,
                recovery_speed,
            } => {
                w.u8(9)?;
                w.vec3(local_a)?;
                w.vec3(local_b)?;
                w.f64(target)?;
                w.f64(recovery_speed)
            }
            Kind::PositionLinear {
                local_a,
                local_b,
                law,
                recovery_speed,
            } => {
                // Tag 14 keeps the residual of the last Update.
                w.u8(if self.stale { 14 } else { 10 })?;
                w.vec3(local_a)?;
                w.vec3(local_b)?;
                let (kind, values) = law.packed();
                w.u8(kind)?;
                for value in values {
                    w.f64(value)?;
                }
                w.f64(recovery_speed)
            }
            Kind::Steering {
                neutral,
                travel,
                input,
                speed_limit,
                updated,
            } => {
                // Unbounded racks retain the original archive tag and size; a rack without the residual of the last
                // Update keeps tags 6 and 8. Tag 17 adds the input of the last step and is stale.
                w.u8(match (self.stale, speed_limit) {
                    (true, _) => 17,
                    (false, Some(_)) => 8,
                    (false, None) => 6,
                })?;
                w.vec3(neutral)?;
                w.f64(travel)?;
                w.f64(input)?;
                if self.stale {
                    w.bool(speed_limit.is_some())?;
                }
                if let Some(limit) = speed_limit {
                    w.f64(limit)?;
                }
                if self.stale {
                    w.bool(updated.is_some())?;
                    w.f64(updated.unwrap_or(0.))?;
                }
                Some(())
            }
            Kind::AngularSteering {
                measured,
                output_scale,
                neutral,
                travel,
                input,
                setpoint,
                updated,
            } => {
                // Tag 31 prefixes the existing steering record with the output history.
                if measured != 0. || output_scale != 1. {
                    w.u8(31)?;
                    w.f64(measured)?;
                    w.f64(output_scale)?;
                }
                // A constant function has tag 12, and tag 28 with the residual of the last Update, whose input it adds. A motor without history and without the residual of the last Update
                // keeps the original tag 7. Tags 19 and 20 (with the residual of the last Update) store the held angle,
                // the rate, the clock, the time of the last command and the value of the last Update, in radians; tags 11
                // and 13 are the records of one command per step and are only read. Tags 15 and 16 held the time since
                // the last command and the input in steering units, and are refused; tag 17 is the stale rack.
                let fresh = SetpointState {
                    value: travel * input,
                    ..SetpointState::default()
                };
                let history = setpoint.filter(|s| self.stale || *s != fresh);
                w.u8(match (setpoint, history) {
                    (None, _) if self.stale => 28,
                    (None, _) => 12,
                    (Some(_), None) => 7,
                    (Some(_), Some(_)) if self.stale => 20,
                    (Some(_), Some(_)) => 19,
                })?;
                w.quat(neutral)?;
                w.f64(travel)?;
                w.f64(input)?;
                if let Some(history) = history {
                    w.f64(history.value)?;
                    w.f64(history.rate)?;
                    w.f64(history.clock)?;
                    w.f64(history.last_x)?;
                    w.bool(history.updated.is_some())?;
                    w.f64(history.updated.unwrap_or(0.))?;
                }
                if self.stale && setpoint.is_none() {
                    w.bool(updated.is_some())?;
                    w.f64(updated.unwrap_or(0.))?;
                }
                Some(())
            }
            Kind::AngularStop {
                marker_a,
                marker_b,
                bound,
                upper,
            } => {
                w.u8(27)?;
                w.quat(marker_a)?;
                w.quat(marker_b)?;
                w.f64(bound)?;
                w.bool(upper)
            }
            Kind::Gear { axis_b, ratio } => {
                w.u8(2)?;
                w.vec3(axis_b)?;
                w.f64(ratio)
            }
            Kind::RackPinion {
                axis_b,
                radius,
                pressure,
                helix,
            } => {
                let angled = pressure != 0.0 || helix != 0.0;
                w.u8(if angled { 4 } else { 3 })?;
                w.vec3(axis_b)?;
                w.f64(radius)?;
                if angled {
                    w.f64(pressure)?;
                    w.f64(helix)?;
                }
                Some(())
            }
        }
    }

    pub(crate) fn read(r: &mut Reader<'_>, bodies: &[Body]) -> Option<Self> {
        let a = r.usize()?;
        let b = r.usize()?;
        frames(a, b, bodies)?;
        let axis_a = unit_axis(r)?;
        let speed = r.f64()?;
        let mut stale = false;
        let limit = if r.bool()? {
            let value = r.f64()?;
            if value < 0.0 {
                return None;
            }
            Some(value)
        } else {
            None
        };
        let kind = match r.u8()? {
            // Legacy drives measured from the body axes with no turn history.
            0 => Kind::Rotation {
                neutral: Quat::IDENTITY,
                measured: 0.,
            },
            29 => {
                let neutral = r.quat()?;
                if (neutral.norm() - 1.).abs() > 1e-10 {
                    return None;
                }
                Kind::Rotation {
                    neutral,
                    measured: r.f64()?,
                }
            }
            // Legacy drives measured from the support's center.
            tag @ (1 | 30) => Kind::Linear {
                local_a: if tag == 30 { r.vec3()? } else { Vec3::ZERO },
                local_b: r.vec3()?,
            },
            9 if limit.is_none() => {
                let local_a = r.vec3()?;
                let local_b = r.vec3()?;
                let target = r.f64()?;
                let recovery_speed = r.f64()?;
                if recovery_speed < 0. {
                    return None;
                }
                Kind::TrackedLinear {
                    local_a,
                    local_b,
                    target,
                    recovery_speed,
                }
            }
            2 if speed == 0.0 && limit.is_none() => {
                let axis_b = unit_axis(r)?;
                let ratio = r.f64()?;
                if ratio == 0.0 {
                    return None;
                }
                Kind::Gear { axis_b, ratio }
            }
            tag @ (3 | 4) if speed == 0.0 && limit.is_none() => {
                let axis_b = unit_axis(r)?;
                let radius = r.f64()?;
                if radius <= 0.0 {
                    return None;
                }
                let (pressure, helix) = if tag == 4 {
                    let pressure = r.f64()?;
                    let helix = r.f64()?;
                    if (pressure == 0.0 && helix == 0.0)
                        || !super::rack::valid_angles(pressure, helix)
                    {
                        return None;
                    }
                    (pressure, helix)
                } else {
                    (0.0, 0.0)
                };
                Kind::RackPinion {
                    axis_b,
                    radius,
                    pressure,
                    helix,
                }
            }
            tag @ (5 | 18 | 21 | 22 | 23 | 24 | 25 | 26) if speed == 0. && limit.is_none() => {
                let tied = tag >= 23;
                let tag = match tag {
                    23 => 5,
                    24 => 18,
                    25 => 21,
                    26 => 22,
                    tag => tag,
                };
                let max_torque = r.f64()?;
                let modulation = r.f64()?;
                if max_torque <= 0. || !(0.0..=1.).contains(&modulation) {
                    return None;
                }
                let can_lock = r.bool()?;
                stale = tag >= 21;
                let held = tag == 18 || tag == 22;
                let updated = if stale && r.bool()? {
                    Some(r.f64()?)
                } else if stale {
                    (r.f64()? == 0.).then_some(None)?
                } else {
                    None
                };
                if updated.is_some_and(|u| !(0.0..=1.).contains(&u)) || (held && can_lock) {
                    return None;
                }
                let tie = if tied {
                    Some(r.f64()?).filter(|t| t.is_finite())
                } else {
                    None
                };
                if tied && tie.is_none() {
                    return None;
                }
                Kind::Brake {
                    max_torque,
                    modulation,
                    can_lock,
                    locked: held || (can_lock && modulation > 0.99),
                    updated,
                    tie,
                }
            }
            tag @ (6 | 8 | 17) if speed == 0. && limit.is_none() => {
                let neutral = r.vec3()?;
                let travel = r.f64()?;
                let input = r.f64()?;
                if travel == 0. || !(-1.0..=1.).contains(&input) {
                    return None;
                }
                stale = tag == 17;
                let limited = if stale { r.bool()? } else { tag == 8 };
                let speed_limit = if limited {
                    let rate = r.f64()?;
                    if rate <= 0. {
                        return None;
                    }
                    Some(rate)
                } else {
                    None
                };
                let updated = if stale && r.bool()? {
                    Some(r.f64()?)
                } else if stale {
                    (r.f64()? == 0.).then_some(())?;
                    None
                } else {
                    None
                };
                if updated.is_some_and(|u| !(-1.0..=1.).contains(&u)) {
                    return None;
                }
                Kind::Steering {
                    speed_limit,
                    neutral,
                    travel,
                    input,
                    updated,
                }
            }
            tag @ (7 | 11 | 12 | 13 | 19 | 20 | 28 | 31) if speed == 0. && limit.is_none() => {
                let (measured, output_scale, tag) = if tag == 31 {
                    let (angle, scale, inner) = (r.f64()?, r.f64()?, r.u8()?);
                    if !matches!(inner, 7 | 12 | 19 | 20 | 28) {
                        return None;
                    }
                    (angle, scale, inner)
                } else {
                    (0., 1., tag)
                };
                let neutral = r.quat()?;
                let travel = r.f64()?;
                let input = r.f64()?;
                stale = matches!(tag, 13 | 20 | 28);
                let mut updated = None;
                let setpoint = match tag {
                    12 => None,
                    28 => {
                        let stepped = r.bool()?;
                        let last = r.f64()?;
                        if !(-1.0..=1.).contains(&last) || (!stepped && last != 0.) {
                            return None;
                        }
                        updated = stepped.then_some(last);
                        None
                    }
                    11 | 13 => {
                        let last = r.f64()?;
                        let dt = r.f64()?;
                        if !(-1.0..=1.).contains(&last) || !(dt > 0. || (stale && dt == 0.)) {
                            return None;
                        }
                        Some(SetpointState::from_last_step(
                            travel * input,
                            travel * last,
                            dt,
                        )?)
                    }
                    19 | 20 => {
                        let value = r.f64()?;
                        let rate = r.f64()?;
                        let clock = r.f64()?;
                        let last_x = r.f64()?;
                        let stepped = r.bool()?;
                        let updated = r.f64()?;
                        let state = SetpointState {
                            value,
                            rate,
                            clock,
                            last_x,
                            updated: stepped.then_some(updated),
                        };
                        if !state.valid()
                            || (!stepped && updated != 0.)
                            || value.abs() > travel.abs()
                            || !state.updated.is_none_or(|u| u.abs() <= travel.abs())
                        {
                            return None;
                        }
                        Some(state)
                    }
                    _ => Some(SetpointState {
                        value: travel * input,
                        ..SetpointState::default()
                    }),
                };
                if (neutral.norm() - 1.).abs() > 1e-10
                    || travel == 0.
                    || travel.abs() >= std::f64::consts::TAU
                    || !(-1.0..=1.).contains(&input)
                {
                    return None;
                }
                Kind::AngularSteering {
                    measured,
                    output_scale,
                    neutral,
                    travel,
                    input,
                    setpoint,
                    updated,
                }
            }
            tag @ (10 | 14) if speed == 0. && limit.is_none() => {
                stale = tag == 14;
                let local_a = r.vec3()?;
                let local_b = r.vec3()?;
                let kind = r.u8()?;
                let law = crate::shaft::MotorFunction::unpack(
                    kind,
                    [r.f64()?, r.f64()?, r.f64()?, r.f64()?],
                )?;
                let recovery_speed = r.f64()?;
                let setpoint_law = matches!(law, crate::shaft::MotorFunction::Setpoint(_));
                if recovery_speed < 0. || law.sample(0.).is_none() || (stale && !setpoint_law) {
                    return None;
                }
                Kind::PositionLinear {
                    local_a,
                    local_b,
                    law,
                    recovery_speed,
                }
            }
            27 if speed == 0. && limit.is_none() => {
                let (marker_a, marker_b) = (r.quat()?, r.quat()?);
                let bound = r.f64()?;
                let unit = |q: crate::math::Quat| (q.norm() - 1.).abs() <= 1e-10;
                if !unit(marker_a) || !unit(marker_b) || !(-1. ..=1.).contains(&bound) {
                    return None;
                }
                Kind::AngularStop {
                    marker_a,
                    marker_b,
                    bound,
                    upper: r.bool()?,
                }
            }
            _ => return None,
        };
        Some(Self {
            a,
            b,
            axis_a,
            speed,
            limit,
            kind,
            work: None,
            stale,
        })
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::math::Quat;

    fn restore(drive: Drive, bodies: &[Body]) -> Option<Drive> {
        let mut writer = Writer::new(*b"TEST");
        drive.write(&mut writer)?;
        let bytes = writer.finish();
        let mut reader = Reader::new(&bytes, *b"TEST")?;
        let restored = Drive::read(&mut reader, bodies)?;
        reader.done().then_some(restored)
    }

    #[test]
    fn local_motor_data_survives_motion() {
        let mut bodies = [
            Body::new(1.0, Vec3::ZERO).unwrap(),
            Body::new(1.0, Vec3::Y).unwrap(),
        ];
        bodies[0].orientation = Quat::from_axis_angle(Vec3::Y, 0.4);
        let drives = [
            Drive::rotation(0, 1, Vec3::Z, -3.0, Some(4.0), &bodies).unwrap(),
            Drive::linear(1, 0, Vec3::X, Vec3::Y, 1.0, None, &bodies).unwrap(),
            Drive::gear(0, 1, Vec3::X, Vec3::Z, -2.0, &bodies).unwrap(),
        ];
        bodies[0].orientation = Quat::IDENTITY;
        bodies[1].position = Vec3::Z;
        for drive in drives {
            assert_eq!(restore(drive, &bodies), Some(drive));
        }
    }

    #[test]
    fn angular_stops_are_restored_and_damaged_ones_refused() {
        let mut bodies = [
            Body::new(1.0, Vec3::ZERO).unwrap(),
            Body::new(1.0, Vec3::Y).unwrap(),
        ];
        bodies[1].orientation = Quat::from_axis_angle(Vec3::X, 0.3);
        let frame = Quat::from_axis_angle(Vec3::Y, 0.7);
        for upper in [false, true] {
            let stop = Drive::angular_stop(0, 1, frame, 0.4, upper, &bodies).unwrap();
            assert_eq!(restore(stop, &bodies), Some(stop));
        }
        for (frame, angle) in [(frame, f64::NAN), (Quat::new(0., 0., 0., 0.), 0.1)] {
            assert!(Drive::angular_stop(0, 1, frame, angle, true, &bodies).is_none());
        }
        let mut stop = Drive::angular_stop(0, 1, frame, 0.4, true, &bodies).unwrap();
        if let Kind::AngularStop { bound, .. } = &mut stop.kind {
            *bound = 1.5;
        }
        assert_eq!(restore(stop, &bodies), None);
    }

    #[test]
    fn rack_pinion_preserves_local_axes_and_requires_positive_radius() {
        let mut bodies = [
            Body::new(1.0, Vec3::ZERO).unwrap(),
            Body::new(1.0, -Vec3::Y).unwrap(),
        ];
        bodies[0].orientation = Quat::from_axis_angle(Vec3::Y, 0.4);
        bodies[1].orientation = Quat::from_axis_angle(Vec3::Z, 0.2);
        let drive = Drive::rack_pinion(0, 1, Vec3::Z, Vec3::X, 0.25, &bodies).unwrap();
        bodies[0].orientation = Quat::IDENTITY;
        bodies[1].position += Vec3::X;
        bodies[1].orientation = Quat::IDENTITY;
        assert_eq!(restore(drive, &bodies), Some(drive));

        let rack = |axis_b, radius| Drive {
            kind: Kind::RackPinion {
                axis_b,
                radius,
                pressure: 0.0,
                helix: 0.0,
            },
            ..drive
        };
        for invalid in [
            Drive {
                speed: 1.0,
                ..drive
            },
            Drive {
                limit: Some(0.0),
                ..drive
            },
            rack(Vec3::ZERO, 1.0),
            rack(Vec3::X * 2.0, 1.0),
            rack(Vec3::X, 0.0),
            rack(Vec3::X, -1.0),
            rack(Vec3::X, f64::NAN),
            rack(Vec3::X, f64::INFINITY),
        ] {
            assert_eq!(restore(invalid, &bodies), None);
        }
    }

    // Build an independent record so the original tag and byte layout are tested.
    fn rack_record(angles: Option<(f64, f64)>) -> Vec<u8> {
        let mut w = Writer::new(*b"TEST");
        w.usize(0).unwrap();
        w.usize(1).unwrap();
        w.vec3(Vec3::Z).unwrap();
        w.f64(0.0).unwrap();
        w.bool(false).unwrap();
        w.u8(if angles.is_some() { 4 } else { 3 }).unwrap();
        w.vec3(Vec3::X).unwrap();
        w.f64(0.25).unwrap();
        if let Some((pressure, helix)) = angles {
            w.f64(pressure).unwrap();
            w.f64(helix).unwrap();
        }
        w.finish()
    }

    #[test]
    fn rack_angles_preserve_legacy_layout_and_reject_invalid_records() {
        use std::f64::consts::FRAC_PI_2;
        let bodies = [
            Body::new(1.0, Vec3::ZERO).unwrap(),
            Body::new(1.0, -Vec3::Y).unwrap(),
        ];
        let rack = Drive::rack_pinion(0, 1, Vec3::Z, Vec3::X, 0.25, &bodies).unwrap();
        for angles in [None, Some((0.25, 0.0)), Some((0.0, -0.1)), Some((0.4, 0.2))] {
            let (pressure, helix) = angles.unwrap_or_default();
            let drive = rack.with_rack_angles(pressure, helix).unwrap();
            let mut w = Writer::new(*b"TEST");
            drive.write(&mut w).unwrap();
            assert_eq!(w.finish(), rack_record(angles));
            assert_eq!(restore(drive, &bodies), Some(drive));
        }
        for angles in [
            (0.0, 0.0),
            (-0.1, 0.0),
            (FRAC_PI_2, 0.0),
            (0.0, FRAC_PI_2),
            (0.0, -FRAC_PI_2),
        ] {
            let bytes = rack_record(Some(angles));
            let mut r = Reader::new(&bytes, *b"TEST").unwrap();
            assert_eq!(Drive::read(&mut r, &bodies), None);
        }
    }

    #[test]
    fn a_brake_locked_with_locking_disabled_keeps_its_lock() {
        let bodies = [
            Body::new(1., Vec3::ZERO).unwrap(),
            Body::new(1., Vec3::Y).unwrap(),
        ];
        let mut brake = Drive::brake(0, 1, Vec3::X, 500., true, &bodies).unwrap();
        assert!(brake.set_braking(1.) && brake.set_can_lock(false));
        assert!(brake.brake_state().unwrap().locked);
        let restored = restore(brake, &bodies).unwrap();
        assert_eq!(restored, brake);
        assert!(brake.set_braking(0.5));
        assert!(brake.brake_state().unwrap().locked);
        assert_eq!(restore(brake, &bodies), Some(brake));
        assert!(brake.set_can_lock(true) && brake.set_braking(0.5));
        assert!(!brake.brake_state().unwrap().locked);
        // The tag of that state is refused with locking enabled.
        for can_lock in [false, true] {
            let mut w = Writer::new(*b"TEST");
            w.usize(0).unwrap();
            w.usize(1).unwrap();
            w.vec3(brake.axis_a).unwrap();
            w.f64(0.).unwrap();
            w.bool(false).unwrap();
            w.u8(18).unwrap();
            w.f64(500.).unwrap();
            w.f64(0.5).unwrap();
            w.bool(can_lock).unwrap();
            let bytes = w.finish();
            let mut r = Reader::new(&bytes, *b"TEST").unwrap();
            let read = Drive::read(&mut r, &bodies);
            assert_eq!(read.is_some(), !can_lock);
            if let Some(d) = read {
                assert!(d.brake_state().unwrap().locked);
            }
        }
    }

    #[test]
    fn a_brake_with_the_torque_of_the_last_update_keeps_its_last_command() {
        let bodies = [
            Body::new(1., Vec3::ZERO).unwrap(),
            Body::new(1., Vec3::Y).unwrap(),
        ];
        let mut brake = Drive::brake(0, 1, Vec3::X, 500., false, &bodies).unwrap();
        assert!(brake.set_stale_residual(true));
        assert_eq!(restore(brake, &bodies), Some(brake));
        assert!(brake.set_braking(0.25));
        brake.advance_target(1e-3);
        assert!(brake.set_braking(0.75));
        assert_eq!(brake.brake_lagged_command(), Some(0.25));
        let back = restore(brake, &bodies).unwrap();
        assert_eq!(back, brake);
        assert_eq!(back.brake_lagged_command(), Some(0.25));
        // The record of tag 21 written field by field: it reads back with the
        // flag set and a command in 0 to 1; a clear flag with a nonzero command
        // and a command above 1 are refused.
        let record = |flag: bool, command: f64| {
            let mut w = Writer::new(*b"TEST");
            w.usize(0).unwrap();
            w.usize(1).unwrap();
            w.vec3(brake.axis_a).unwrap();
            w.f64(0.).unwrap();
            w.bool(false).unwrap();
            w.u8(21).unwrap();
            w.f64(500.).unwrap();
            w.f64(0.75).unwrap();
            w.bool(false).unwrap();
            w.bool(flag).unwrap();
            w.f64(command).unwrap();
            let bytes = w.finish();
            let mut r = Reader::new(&bytes, *b"TEST").unwrap();
            Drive::read(&mut r, &bodies).filter(|_| r.done())
        };
        assert_eq!(record(true, 0.25), Some(brake));
        assert_eq!(
            record(false, 0.),
            Some(Drive {
                kind: Kind::Brake {
                    max_torque: 500.,
                    modulation: 0.75,
                    can_lock: false,
                    locked: false,
                    updated: None,
                    tie: None,
                },
                ..brake
            })
        );
        assert_eq!(record(false, 0.25), None);
        assert_eq!(record(true, 1.5), None);
    }

    #[test]
    fn brake_records_carry_the_tie_of_the_next_step() {
        let bodies = [
            Body::new(1., Vec3::ZERO).unwrap(),
            Body::new(1., Vec3::Y).unwrap(),
        ];
        let mut brake = Drive::brake(0, 1, Vec3::X, 500., true, &bodies).unwrap();
        for (command, lock, stale) in [
            (0.5, true, false),
            (1., true, false),
            (0.5, true, true),
            (1., false, true),
        ] {
            assert!(brake.set_braking(command));
            assert!(brake.set_can_lock(lock));
            brake.set_stale_residual(stale);
            for tie in [None, Some(-2.5e-14), Some(0.), Some(3.)] {
                assert!(brake.set_brake_tie(tie));
                assert_eq!(restore(brake, &bodies), Some(brake));
            }
        }
    }

    #[test]
    fn brake_records_validate_commands_and_motor_fields() {
        let bodies = [
            Body::new(1., Vec3::ZERO).unwrap(),
            Body::new(1., Vec3::Y).unwrap(),
        ];
        let mut brake = Drive::brake(0, 1, Vec3::X, 500., true, &bodies).unwrap();
        assert!(brake.set_braking(1.));
        assert!(!brake.set_speed(0.));
        assert_eq!(restore(brake, &bodies), Some(brake));
        let kind = |max_torque, modulation| Kind::Brake {
            max_torque,
            modulation,
            can_lock: true,
            locked: false,
            updated: None,
            tie: None,
        };
        for invalid in [
            Drive { speed: 1., ..brake },
            Drive {
                limit: Some(1.),
                ..brake
            },
            Drive {
                kind: kind(0., 1.),
                ..brake
            },
            Drive {
                kind: kind(1., -0.1),
                ..brake
            },
            Drive {
                kind: kind(1., 1.1),
                ..brake
            },
        ] {
            assert!(restore(invalid, &bodies).is_none());
        }
    }

    /// The motor of the articulated connector keeps the input of its last step with the residual of the last Update, and
    /// its record is refused with an input out of range or one before the first step.
    #[test]
    fn a_connector_keeps_the_input_of_its_last_step() {
        let bodies = [
            Body::new(1., Vec3::ZERO).unwrap(),
            Body::new(1., Vec3::X).unwrap(),
        ];
        let mut drive = Drive::angular_constant(0, 1, Vec3::Z, 0.5, &bodies).unwrap();
        drive.advance_target(1e-3);
        assert_eq!(restore(drive, &bodies), Some(drive));
        assert!(!drive.stale_residual() && drive.set_stale_residual(true));
        assert_eq!(restore(drive, &bodies), Some(drive));
        assert!(drive.set_steering(0.25));
        drive.advance_target(1e-3);
        assert!(drive.set_steering(-1.));
        assert_eq!(restore(drive, &bodies), Some(drive));
        let last = |d: &Drive| match d.kind {
            Kind::AngularSteering { updated, .. } => updated,
            _ => unreachable!(),
        };
        assert_eq!(last(&drive), Some(0.25));
        for bad in [1.1, -1.1, f64::NAN] {
            let mut invalid = drive;
            if let Kind::AngularSteering { updated, .. } = &mut invalid.kind {
                *updated = Some(bad);
            }
            assert!(restore(invalid, &bodies).is_none());
        }
        drive.forget_last_input();
        assert_eq!(last(&drive), None);
    }

    #[test]
    fn steering_preserves_neutral_and_rejects_invalid_commands() {
        let mut bodies = [
            Body::new(1., Vec3::ZERO).unwrap(),
            Body::new(1., Vec3::X).unwrap(),
        ];
        let mut drive = Drive::steering(0, 1, Vec3::Y, -0.25, &bodies).unwrap();
        assert!(!drive.stale_residual() && drive.set_stale_residual(true));
        assert!(drive.set_steering(-1.));
        bodies[1].position += 0.125 * Vec3::Y;
        let copy = restore(drive, &bodies).unwrap();
        assert_eq!(drive, copy);
        let state = copy.steering_state(&bodies).unwrap();
        assert_eq!(state.target, 0.25);
        assert_eq!(state.displacement, 0.125);
        let mut limited = drive;
        assert!(limited.set_rack_speed_limit(Some(0.6)));
        assert_eq!(restore(limited, &bodies), Some(limited));
        for bad in [-1., 0.] {
            let mut invalid = limited;
            if let Kind::Steering {
                ref mut speed_limit,
                ..
            } = invalid.kind
            {
                *speed_limit = Some(bad);
            }
            assert_eq!(restore(invalid, &bodies), None);
        }
        // The residual of the last Update (tag 17) keeps the input of the last step; without it the rack keeps the
        // original tags and layout.
        let mut stepped = drive;
        stepped.advance_target(1e-3);
        assert!(stepped.set_steering(0.5));
        assert_eq!(restore(stepped, &bodies), Some(stepped));
        // A rack without the residual of the last Update keeps no input and restores exactly after a step.
        let mut fresh = Drive::steering(0, 1, Vec3::Y, -0.25, &bodies).unwrap();
        assert!(fresh.set_steering(0.5));
        fresh.advance_target(1e-3);
        assert_eq!(restore(fresh, &bodies), Some(fresh));
        let mut bad = stepped;
        if let Kind::Steering {
            ref mut updated, ..
        } = bad.kind
        {
            *updated = Some(1.5);
        }
        assert_eq!(restore(bad, &bodies), None);
        let kind = |travel, input| Kind::Steering {
            speed_limit: None,
            neutral: Vec3::X,
            travel,
            input,
            updated: None,
        };
        for invalid in [
            Drive { speed: 1., ..drive },
            Drive {
                limit: Some(0.),
                ..drive
            },
            Drive {
                kind: kind(0., 0.),
                ..drive
            },
            Drive {
                kind: kind(1., -1.1),
                ..drive
            },
            Drive {
                kind: kind(-1., 1.1),
                ..drive
            },
        ] {
            assert_eq!(restore(invalid, &bodies), None);
        }
    }

    #[test]
    fn pitman_restores_initial_orientation_and_validates_travel() {
        let mut bodies = [
            Body::new(1., Vec3::ZERO).unwrap(),
            Body::new(1., Vec3::Y).unwrap(),
        ];
        bodies[1].orientation = Quat::from_axis_angle(Vec3::X, 0.3);
        let mut arm = Drive::pitman(0, 1, Vec3::Z, -0.7, &bodies).unwrap();
        assert!(arm.set_steering(0.5));
        bodies[1].orientation = Quat::from_axis_angle(Vec3::Z, -0.2) * bodies[1].orientation;
        let copy = restore(arm, &bodies).unwrap();
        assert_eq!(copy, arm);
        let state = copy.steering_state(&bodies).unwrap();
        assert_eq!(state.target, -0.35);
        assert!((state.displacement + 0.2).abs() < 1e-12);
        let kind = |neutral, travel, input| Kind::AngularSteering {
            measured: 0.,
            output_scale: 1.,
            neutral,
            travel,
            input,
            setpoint: Some(SetpointState {
                value: input,
                ..SetpointState::default()
            }),
            updated: None,
        };
        for invalid in [
            Drive { speed: 1., ..arm },
            Drive {
                limit: Some(0.),
                ..arm
            },
            Drive {
                kind: kind(Quat::new(2., 0., 0., 0.), 0.1, 0.),
                ..arm
            },
            Drive {
                kind: kind(Quat::IDENTITY, 0., 0.),
                ..arm
            },
            Drive {
                kind: kind(Quat::IDENTITY, std::f64::consts::TAU, 0.),
                ..arm
            },
            Drive {
                kind: kind(Quat::IDENTITY, 0.1, 1.1),
                ..arm
            },
        ] {
            assert!(restore(invalid, &bodies).is_none());
        }
    }

    #[test]
    fn malformed_drive_records_are_rejected() {
        let bodies = [
            Body::new(1.0, Vec3::ZERO).unwrap(),
            Body::new(1.0, Vec3::Y).unwrap(),
        ];
        let gear = Drive::gear(0, 1, Vec3::X, Vec3::Z, -2.0, &bodies).unwrap();
        for invalid in [
            Drive { a: 1, ..gear },
            Drive { b: 2, ..gear },
            Drive {
                axis_a: Vec3::ZERO,
                ..gear
            },
            Drive { speed: 1.0, ..gear },
            Drive {
                limit: Some(1.0),
                ..gear
            },
            Drive {
                limit: Some(-1.0),
                kind: Kind::Rotation {
                    neutral: crate::math::Quat::IDENTITY,
                    measured: 0.,
                },
                ..gear
            },
            Drive {
                kind: Kind::Gear {
                    axis_b: Vec3::X * 2.0,
                    ratio: 1.0,
                },
                ..gear
            },
            Drive {
                kind: Kind::Gear {
                    axis_b: Vec3::Z,
                    ratio: 0.0,
                },
                ..gear
            },
        ] {
            assert_eq!(restore(invalid, &bodies), None);
        }
    }

    #[test]
    fn angle_output_history_is_only_valid_on_steering_records() {
        let bodies = [
            Body::new(1., Vec3::ZERO).unwrap(),
            Body::new(1., Vec3::X).unwrap(),
        ];
        for inner in [7, 12, 0, 11, 29, 30, 31] {
            let mut w = Writer::new(*b"TEST");
            w.usize(0).unwrap();
            w.usize(1).unwrap();
            w.vec3(Vec3::Z).unwrap();
            w.f64(0.).unwrap();
            w.bool(false).unwrap();
            w.u8(31).unwrap();
            w.f64(4.).unwrap();
            w.f64(0.75).unwrap();
            w.u8(inner).unwrap();
            w.quat(Quat::IDENTITY).unwrap();
            w.f64(1.).unwrap();
            w.f64(0.).unwrap();
            let bytes = w.finish();
            let mut r = Reader::new(&bytes, *b"TEST").unwrap();
            let drive = Drive::read(&mut r, &bodies);
            if matches!(inner, 7 | 12) {
                let drive = drive.unwrap();
                assert!(r.done());
                assert_eq!(drive.output_load(4.), 3.);
                assert_eq!(restore(drive, &bodies), Some(drive));
            } else {
                assert!(drive.is_none(), "unexpected steering tag {inner}");
            }
        }
    }

    /// The record of one command per step (tags 11 and 13: the value of the last step and its length) still restores:
    /// the rate is the backward difference over that step, and the residual of the last Update holds the last value.
    #[test]
    fn a_record_of_one_command_per_step_restores_its_rate() {
        let mut bodies = vec![
            Body::new(1., Vec3::ZERO).unwrap(),
            Body::new(1., Vec3::X).unwrap(),
        ];
        bodies[0].fixed = true;
        let arm = Drive::pitman(0, 1, Vec3::Z, -0.7, &bodies).unwrap();
        let Kind::AngularSteering {
            neutral, travel, ..
        } = arm.kind
        else {
            unreachable!()
        };
        for (tag, last, dt, valid) in [
            (11, 0.25, 0.002, true),
            (13, 0.5, 0.002, true),
            (13, 0.25, 0., true),
            (11, 0.25, 0., false),
            (11, 1.5, 0.002, false),
        ] {
            let mut w = Writer::new(*b"TEST");
            w.usize(0).unwrap();
            w.usize(1).unwrap();
            w.vec3(arm.axis_a).unwrap();
            w.f64(0.).unwrap();
            w.bool(false).unwrap();
            w.u8(tag).unwrap();
            w.quat(neutral).unwrap();
            w.f64(travel).unwrap();
            w.f64(0.5).unwrap();
            w.f64(last).unwrap();
            w.f64(dt).unwrap();
            let bytes = w.finish();
            let mut r = Reader::new(&bytes, *b"TEST").unwrap();
            let read = Drive::read(&mut r, &bodies).filter(|_| r.done());
            assert_eq!(read.is_some(), valid, "{tag} {last} {dt}");
            let Some(Drive {
                kind:
                    Kind::AngularSteering {
                        setpoint: Some(state),
                        ..
                    },
                stale,
                ..
            }) = read
            else {
                continue;
            };
            assert_eq!(stale, tag == 13);
            let rate = if dt > 0. {
                (travel * 0.5 - travel * last) / dt
            } else {
                0.
            };
            assert_eq!(state.rate, rate);
            assert_eq!(state.updated, (dt > 0.).then_some(travel * last));
            assert_eq!(state.since(), if dt > 0. && last == 0.5 { dt } else { 0. });
        }
    }

    #[test]
    fn angular_steering_keeps_its_setpoint_history_and_rejects_a_bad_one() {
        let mut bodies = vec![
            Body::new(1., Vec3::ZERO).unwrap(),
            Body::new(1., Vec3::X).unwrap(),
        ];
        bodies[0].fixed = true;
        let mut arm = Drive::pitman(0, 1, Vec3::Z, -0.7, &bodies).unwrap();
        assert!(arm.set_steering(0.5));
        // A motor that did not step keeps the original encoding; a stepped one stores the history of the setpoint.
        let fresh = restore(arm, &bodies).unwrap();
        assert_eq!(fresh, arm);
        arm.advance_target(0.001);
        let copy = restore(arm, &bodies).unwrap();
        assert_eq!(copy, arm);
        // Without the residual of the last Update the history has a tag of its own, apart from the stale rack (17).
        let mut updating = arm;
        assert!(updating.set_stale_residual(false));
        assert_eq!(restore(updating, &bodies), Some(updating));
        let Kind::AngularSteering {
            neutral,
            travel,
            input,
            ..
        } = arm.kind
        else {
            unreachable!()
        };
        let history = |rate, clock, updated| SetpointState {
            value: travel * input,
            rate,
            clock,
            last_x: clock,
            updated,
        };
        for setpoint in [
            history(0., 0.001, Some(1.5)),
            history(0., f64::INFINITY, Some(0.1)),
            history(f64::NAN, 0., None),
            history(0., -1e-3, None),
        ] {
            let invalid = Drive {
                kind: Kind::AngularSteering {
                    measured: 0.,
                    output_scale: 1.,
                    neutral,
                    travel,
                    input,
                    setpoint: Some(setpoint),
                    updated: None,
                },
                ..arm
            };
            assert!(restore(invalid, &bodies).is_none());
        }
    }
}
