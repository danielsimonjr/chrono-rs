//! Persist body-local motor frames directly. Reconstructing them with the
//! world-space constructors would change their reference pose after motion.
use super::{frames, Drive, Kind};
use crate::{
    archive::{Reader, Writer},
    math::Vec3,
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
            Kind::Rotation => w.u8(0),
            Kind::Linear { local_b } => {
                w.u8(1)?;
                w.vec3(local_b)
            }
            Kind::Gear { axis_b, ratio } => {
                w.u8(2)?;
                w.vec3(axis_b)?;
                w.f64(ratio)
            }
            Kind::RackPinion { axis_b, radius } => {
                w.u8(3)?;
                w.vec3(axis_b)?;
                w.f64(radius)
            }
        }
    }

    pub(crate) fn read(r: &mut Reader<'_>, bodies: &[Body]) -> Option<Self> {
        let a = r.usize()?;
        let b = r.usize()?;
        frames(a, b, bodies)?;
        let axis_a = unit_axis(r)?;
        let speed = r.f64()?;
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
            0 => Kind::Rotation,
            1 => Kind::Linear { local_b: r.vec3()? },
            2 if speed == 0.0 && limit.is_none() => {
                let axis_b = unit_axis(r)?;
                let ratio = r.f64()?;
                if ratio == 0.0 {
                    return None;
                }
                Kind::Gear { axis_b, ratio }
            }
            3 if speed == 0.0 && limit.is_none() => {
                let axis_b = unit_axis(r)?;
                let radius = r.f64()?;
                if radius <= 0.0 {
                    return None;
                }
                Kind::RackPinion { axis_b, radius }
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
            kind: Kind::RackPinion { axis_b, radius },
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
                kind: Kind::Rotation,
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
}
