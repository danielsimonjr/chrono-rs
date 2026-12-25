//! ChFeeder: a vibrating feeder that imposes a tangential speed in the NSC contact rows of one body.
//!
//! ChFeeder::IntLoadConstraint_Ct (ChFeeder.cpp:68-150) visits every NSC contact that touches the feeder object.
//! The speed of the contact point B on the screw motion `v + w × r`, with `r` the point in the vibration frame, is
//! projected on the contact plane. When its normal part is positive the tangential rows get `-speed` as their `Ct`
//! term, otherwise `+speed`: the object moves with the ascending half of the vibration. The feeder adds no
//! coordinates and no bilateral constraint, and acts only in the NSC step: SMC contacts have no `Ct` term.
//!
//! The compiled feeder assigns `0` to the normal entry of `Qc` after ChContactNSC::IntLoadConstraint_C wrote the
//! gap term there, so a contact on the feeder neither closes a gap nor recovers an overlap. `compiled_quirks`
//! keeps that; by default the normal row keeps its gap term.
use crate::{
    archive::{Reader, Writer},
    math::{Frame, Vec3},
    physics::{Error, Hit, System},
    solver::Constraint,
};

/// The most feeders of one system: each one visits every contact of the step.
pub const MAX_FEEDERS: usize = 1024;

/// One vibrating feeder: the body whose contacts it drives and the screw motion of its vibration mode.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Feeder {
    body: usize,
    reference: Frame,
    velocity: Vec3,
    angular_velocity: Vec3,
    compiled_quirks: bool,
}

impl Feeder {
    /// ChFeeder::GetNumCoordsPosLevel: the feeder has no coordinates.
    pub const NUM_COORDS_POS_LEVEL: usize = 0;
    /// ChFeeder::GetNumCoordsVelLevel.
    pub const NUM_COORDS_VEL_LEVEL: usize = 0;
    /// ChFeeder::GetNumConstraintsBilateral: the feeder only writes the `Ct` terms of contact rows.
    pub const NUM_CONSTRAINTS_BILATERAL: usize = 0;

    /// A feeder of `body` with the identity vibration frame and zero speeds, as the ChFeeder constructor.
    pub fn new(body: usize) -> Self {
        Self {
            body,
            reference: Frame::IDENTITY,
            velocity: Vec3::ZERO,
            angular_velocity: Vec3::ZERO,
            compiled_quirks: false,
        }
    }

    /// ChFeeder::GetFeederObject: the body whose contacts get the imposed speed.
    pub fn body(&self) -> usize {
        self.body
    }

    /// ChFeeder::GetFeederVibration: the vibration frame, the linear speeds (v_x, v_y, v_z) and the angular speeds
    /// (w_x, w_y, w_z), both in the axes of the frame.
    pub fn vibration(&self) -> (Frame, Vec3, Vec3) {
        (self.reference, self.velocity, self.angular_velocity)
    }

    /// True when the normal row loses its gap term, as in the compiled feeder.
    pub fn compiled_quirks(&self) -> bool {
        self.compiled_quirks
    }

    /// ChFeeder::SetFeederVibration. The frame must be finite with a unit quaternion (within 1e-9) and the speeds
    /// finite; otherwise the feeder is unchanged and the call returns false.
    pub fn set_vibration(
        &mut self,
        reference: Frame,
        velocity: Vec3,
        angular_velocity: Vec3,
    ) -> bool {
        let unit = (reference.rotation.norm() - 1.).abs() <= 1e-9;
        if !reference.position.is_finite()
            || !reference.rotation.is_finite()
            || !unit
            || !velocity.is_finite()
            || !angular_velocity.is_finite()
        {
            return false;
        }
        self.reference = reference;
        self.velocity = velocity;
        self.angular_velocity = angular_velocity;
        true
    }

    /// The `Ct` term of the contact plane `axes` (normal first) at the point `point_b` on body B: the screw speed
    /// in contact axes with its sign chosen by its normal part, and the normal part set to zero.
    pub fn contact_ct(&self, point_b: Vec3, axes: [Vec3; 3]) -> Vec3 {
        let local = self.reference.inverse_transform_point(point_b);
        let speed = self
            .reference
            .rotation
            .rotate(self.velocity + self.angular_velocity.cross(local));
        let [n, u, v] = axes.map(|axis| axis.dot(speed));
        let sign = if n >= 0. { -1. } else { 1. };
        Vec3::new(0., sign * u, sign * v)
    }
}

impl Feeder {
    /// Size of [Self::write].
    pub(super) const BYTES: usize = 4 + 13 * 8 + 1;

    pub(super) fn write(&self, w: &mut Writer) -> Option<()> {
        w.usize(self.body)?;
        w.vec3(self.reference.position)?;
        w.quat(self.reference.rotation)?;
        w.vec3(self.velocity)?;
        w.vec3(self.angular_velocity)?;
        w.bool(self.compiled_quirks)
    }
}

/// Writes the `Ct` terms of every feeder that touches `hit` into its rows: the normal row, then the two tangents
/// with the directions `axes`. The last feeder wins, as each compiled feeder assigns its entries.
///
/// `swapped` tells that the compiled contact has the two bodies of `hit` in the other order. Its point B is then
/// `point_a`, its normal is the opposite one, and its `Ct` belongs to the opposite relative velocity.
pub(crate) fn feed(
    feeders: &[Feeder],
    hit: &Hit,
    swapped: bool,
    axes: [Vec3; 3],
    rows: &mut [Constraint],
) {
    let Some([normal, u, v]) = rows
        .get_mut(..3)
        .and_then(|rows| <&mut [Constraint; 3]>::try_from(rows).ok())
    else {
        return;
    };
    for feeder in feeders
        .iter()
        .filter(|f| f.body == hit.a || f.body == hit.b)
    {
        let ct = if swapped {
            -feeder.contact_ct(hit.contact.point_a, [-axes[0], axes[1], axes[2]])
        } else {
            feeder.contact_ct(hit.contact.point_b, axes)
        };
        if feeder.compiled_quirks {
            normal.bias = ct.x;
        }
        u.bias = ct.y;
        v.bias = ct.z;
    }
}

impl System {
    // For each hit, whether Bullet's manifold has its bodies in the other order. Empty without feeders.
    pub(super) fn feeder_swaps(&self) -> Vec<bool> {
        if self.feeders.is_empty() {
            return Vec::new();
        }
        self.hits
            .iter()
            .map(|hit| super::contact::dispatched_swapped(&self.sweep, &self.next, hit))
            .collect()
    }

    /// Adds a ChFeeder of `body`, with a zero vibration; returns its index, or None for a missing or removed body or past
    /// [`MAX_FEEDERS`].
    pub fn add_feeder(&mut self, body: usize) -> Option<usize> {
        if self.body(body).is_none() || self.feeders.len() >= MAX_FEEDERS {
            return None;
        }
        self.feeders.push(Feeder::new(body));
        Some(self.feeders.len() - 1)
    }

    /// Read a record of [Feeder::write] and add its feeder.
    pub(super) fn read_feeder(&mut self, r: &mut Reader<'_>) -> Option<()> {
        let id = self.add_feeder(r.usize()?)?;
        // Not [Frame::new], which would normalize the rotation again.
        let reference = Frame {
            position: r.vec3()?,
            rotation: r.quat()?,
        };
        let feeder = self.feeders.get_mut(id)?;
        feeder
            .set_vibration(reference, r.vec3()?, r.vec3()?)
            .then_some(())?;
        feeder.compiled_quirks = r.bool()?;
        Some(())
    }

    /// The feeder `id`.
    pub fn feeder(&self, id: usize) -> Option<&Feeder> {
        self.feeders.get(id)
    }

    /// The feeders in the order of their indices.
    pub fn feeders(&self) -> &[Feeder] {
        &self.feeders
    }

    /// ChFeeder::SetFeederObject: drives the contacts of `body` instead. A missing feeder, or a missing or removed body, is refused with
    /// the feeder unchanged.
    pub fn set_feeder_object(&mut self, id: usize, body: usize) -> Result<(), Error> {
        if self.body(body).is_none() {
            return Err(Error::InvalidBody);
        }
        self.feeders.get_mut(id).ok_or(Error::InvalidBody)?.body = body;
        Ok(())
    }

    /// ChFeeder::SetFeederVibration of the feeder `id`; see [`Feeder::set_vibration`]. Invalid values are refused
    /// with the feeder unchanged.
    pub fn set_feeder_vibration(
        &mut self,
        id: usize,
        reference: Frame,
        velocity: Vec3,
        angular_velocity: Vec3,
    ) -> Result<(), Error> {
        let feeder = self.feeders.get_mut(id).ok_or(Error::InvalidBody)?;
        if feeder.set_vibration(reference, velocity, angular_velocity) {
            Ok(())
        } else {
            Err(Error::InvalidBody)
        }
    }

    /// Chooses whether the feeder `id` also writes zero over the gap term of the normal row, as the compiled one.
    pub fn set_feeder_compiled_quirks(&mut self, id: usize, on: bool) -> Result<(), Error> {
        self.feeders
            .get_mut(id)
            .ok_or(Error::InvalidBody)?
            .compiled_quirks = on;
        Ok(())
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::math::Quat;

    #[test]
    fn the_sign_follows_the_normal_part_of_the_screw_speed() {
        let mut feeder = Feeder::new(0);
        assert!(feeder.set_vibration(Frame::IDENTITY, Vec3::new(0.3, 0.1, 0.05), Vec3::ZERO));
        let axes = [Vec3::Z, Vec3::X, Vec3::Y];
        assert_eq!(
            feeder.contact_ct(Vec3::ZERO, axes),
            Vec3::new(0., -0.3, -0.1)
        );
        let flipped = [-Vec3::Z, Vec3::X, Vec3::Y];
        assert_eq!(
            feeder.contact_ct(Vec3::ZERO, flipped),
            Vec3::new(0., 0.3, 0.1)
        );
        // A spin about Z adds w × r at the point.
        assert!(feeder.set_vibration(Frame::IDENTITY, Vec3::Z, Vec3::new(0., 0., 2.)));
        assert_eq!(feeder.contact_ct(Vec3::X, axes), Vec3::new(0., 0., -2.));
    }

    #[test]
    fn invalid_vibrations_leave_the_feeder_unchanged() {
        let mut feeder = Feeder::new(3);
        let before = feeder;
        let bad = Frame {
            position: Vec3::ZERO,
            rotation: Quat::new(2., 0., 0., 0.),
        };
        assert!(!feeder.set_vibration(bad, Vec3::ZERO, Vec3::ZERO));
        assert!(!feeder.set_vibration(Frame::IDENTITY, Vec3::new(f64::NAN, 0., 0.), Vec3::ZERO));
        assert!(!feeder.set_vibration(
            Frame::IDENTITY,
            Vec3::ZERO,
            Vec3::new(0., f64::INFINITY, 0.)
        ));
        assert_eq!(feeder, before);
    }
}
