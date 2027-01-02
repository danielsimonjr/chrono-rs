//! Preserve the captured rest frames and winding history. Reinitializing a
//! link from the current body poses would silently unload the spring.
use super::{AngleConvention, Link};
use crate::{
    archive::{Reader, Writer},
    physics::Body,
};
use std::f64::consts::PI;

// A u32 body count cannot include this index. Older readers reject the
// marker as an invalid body, and coaxial links keep their original layout.
const SUSPENSION: usize = u32::MAX as usize;

impl Link {
    pub(crate) fn write(&self, w: &mut Writer) -> Option<()> {
        if self.convention == AngleConvention::Suspension {
            w.usize(SUSPENSION)?;
        }
        w.usize(self.a)?;
        w.usize(self.b)?;
        w.vec3(self.axis_a)?;
        w.vec3(self.reference_a)?;
        w.vec3(self.reference_b)?;
        w.f64(self.stiffness)?;
        w.f64(self.damping)?;
        w.f64(self.preload)?;
        w.f64(self.last_angle)?;
        w.i64(self.turns)
    }

    pub(crate) fn read(r: &mut Reader<'_>, bodies: &[Body]) -> Option<Self> {
        let (convention, a) = match r.usize()? {
            SUSPENSION => (AngleConvention::Suspension, r.usize()?),
            id => (AngleConvention::Coaxial, id),
        };
        let link = Self {
            convention,
            a,
            b: r.usize()?,
            axis_a: r.vec3()?,
            reference_a: r.vec3()?,
            reference_b: r.vec3()?,
            measured: None,
            stiffness: r.f64()?,
            damping: r.f64()?,
            preload: r.f64()?,
            last_angle: r.f64()?,
            turns: r.i64()?,
        };
        // The two reference vectors live in different local frames. Only
        // reference_a is required to be transverse to axis_a in this frame.
        const TOL: f64 = 1e-12;
        if link.a == link.b
            || link.stiffness < 0.
            || link.damping < 0.
            || !(-PI..=PI).contains(&link.last_angle)
            || [link.axis_a, link.reference_a, link.reference_b]
                .iter()
                .any(|v| (v.norm() - 1.).abs() > TOL)
            || link.axis_a.dot(link.reference_a).abs() > TOL
        {
            return None;
        }
        // Check indices, orientation, winding overflow and finite torque
        // without mutating the restored state or committing a trial step.
        link.loads(bodies)?;
        Some(link)
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::math::{Quat, Vec3};

    fn encode(link: &Link) -> Vec<u8> {
        let mut w = Writer::new(*b"TEST");
        link.write(&mut w).unwrap();
        w.finish()
    }

    fn decode(bytes: &[u8], bodies: &[Body]) -> Option<Link> {
        let mut r = Reader::new(bytes, *b"TEST")?;
        let link = Link::read(&mut r, bodies)?;
        r.done().then_some(link)
    }

    #[test]
    fn restored_winding_continues_across_branch_cut() {
        let mut bodies = [
            Body::new(1., Vec3::ZERO).unwrap(),
            Body::new(2., Vec3::X).unwrap(),
        ];
        let initial = Quat::from_axis_angle(Vec3::X, PI / 2.);
        bodies[1].orientation = initial;
        bodies[1].angular_velocity = -2. * Vec3::Z;
        let mut link = Link::torsion(0, 1, Vec3::Z, 3., 0.5, &bodies)
            .unwrap()
            .with_preload(-4.)
            .unwrap();
        for i in 1..=15 {
            bodies[1].orientation = Quat::from_axis_angle(Vec3::Z, -(i as f64)) * initial;
            link.track(&bodies);
        }
        let bytes = encode(&link);
        let mut restored = decode(&bytes, &bodies).unwrap();
        assert_eq!(encode(&restored), bytes);
        assert_eq!(restored.turns, -2);
        assert_eq!(restored.loads(&bodies), link.loads(&bodies));
        bodies[1].orientation = Quat::from_axis_angle(Vec3::Z, -16.) * initial;
        restored.track(&bodies);
        assert!((restored.angle(&bodies).unwrap() + 16.).abs() < 1e-12);
        let torque = restored.loads(&bodies).unwrap()[1].2;
        assert!((torque.z - 45.).abs() < 1e-12);
    }

    #[test]
    fn rejects_truncated_records_and_invalid_link_state() {
        let bodies = [
            Body::new(1., Vec3::ZERO).unwrap(),
            Body::new(1., Vec3::X).unwrap(),
        ];
        let valid = Link::torsion(0, 1, Vec3::Z, 1., 0., &bodies).unwrap();
        let bytes = encode(&valid);
        for end in 0..bytes.len() {
            assert!(decode(&bytes[..end], &bodies).is_none());
        }
        assert!(decode(&bytes, &bodies[..1]).is_none());
        for bad in [
            Link { b: 0, ..valid },
            Link {
                axis_a: Vec3::ZERO,
                ..valid
            },
            Link {
                reference_a: Vec3::Z,
                ..valid
            },
            Link {
                reference_b: 2. * Vec3::X,
                ..valid
            },
            Link {
                stiffness: -1.,
                ..valid
            },
            Link {
                damping: -1.,
                ..valid
            },
            Link {
                last_angle: PI + 0.1,
                ..valid
            },
        ] {
            assert!(decode(&encode(&bad), &bodies).is_none());
        }
    }
}
