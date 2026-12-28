//! ChLinkLockClearance: a pin of body 1 in a hole of body 2, as a [LinkLock] with the rows E1 and E2 and a limit on X.
//! Marker 2 sits at the hole center and turns about its Z axis at every update, so that X points to the pin center.
use super::{LinkLock, LockBodyState, LockLimitDof, LockType};
use crate::{
    archive::{Reader, Writer},
    joints::marker::clearance_axes,
    math::{Frame, Quat, Vec3},
};
use std::f64::consts::TAU;

/// ChLinkLockClearance between body 1 (the pin) and body 2 (the hole).
#[derive(Clone, Debug, PartialEq)]
pub struct LinkLockClearance {
    link: LinkLock,
    clearance: f64,
    friction: f64,
    restitution: f64,
    diameter: f64,
    contact_force: Vec3,
    contact_speed: Vec3,
    /// Wall frame in world axes at the pin's axial position at the last update.
    marker2_abs: Option<Frame>,
}

impl Default for LinkLockClearance {
    fn default() -> Self {
        Self::new()
    }
}

impl LinkLockClearance {
    /// `ChLinkLockClearance()`: clearance 0.1 m, no friction, restitution 0.9, diameter 0.8 m.
    pub fn new() -> Self {
        let mut link = LinkLock::lock_lock();
        link.kind = LockType::Clearance;
        let limit = link.limit_x();
        limit.set_active(true);
        limit.set_max(0.1);
        limit.set_min(-1000.);
        link.build_link_mask([false, false, false, false, true, true, false]);
        Self {
            link,
            clearance: 0.1,
            friction: 0.,
            restitution: 0.9,
            diameter: 0.8,
            contact_force: Vec3::ZERO,
            contact_speed: Vec3::ZERO,
            marker2_abs: None,
        }
    }

    /// The lock joint that carries the rows.
    pub fn link(&self) -> &LinkLock {
        &self.link
    }

    /// The lock joint, for `Initialize`, the lock mask and [LinkLock::set_compiled_quirks]. With legacy compiled quirks the
    /// friction acts only while the X row of the lock mask is active, which the constructor turns off
    /// (ChLinkLockClearance.cpp, `UpdateForces`), so [Self::set_friction] has no effect on the wall contact; and with
    /// that row locked the friction force on the pin points along its sliding, not against it.
    pub fn link_mut(&mut self) -> &mut LinkLock {
        &mut self.link
    }

    /// `GetClearance`: the difference of the radii, in metres.
    pub fn clearance(&self) -> f64 {
        self.clearance
    }

    /// `SetClearance`, which moves the limit on X. False, unchanged, for a value that is not positive and finite.
    pub fn set_clearance(&mut self, clearance: f64) -> bool {
        let ok = clearance.is_finite() && clearance > 0.;
        if ok {
            self.clearance = clearance;
            self.link.limit_x().set_max(clearance);
        }
        ok
    }

    /// `GetFriction`.
    pub fn friction(&self) -> f64 {
        self.friction
    }

    /// `SetFriction`: the Coulomb coefficient of the contact. False, unchanged, for a negative or non-finite value.
    pub fn set_friction(&mut self, friction: f64) -> bool {
        set(&mut self.friction, friction)
    }

    /// `GetRestitution`.
    pub fn restitution(&self) -> f64 {
        self.restitution
    }

    /// `SetRestitution` for radial wall impacts, independent of cushion stiffness. Reject negative or non-finite values.
    pub fn set_restitution(&mut self, restitution: f64) -> bool {
        set(&mut self.restitution, restitution)
    }

    /// `IntLoadConstraint_C` for the velocity solve with c = 1/dt. Apply restitution for a closing speed
    /// of at least 0.15 m/s reaching the wall within the step. Legacy compiled behavior omits restitution.
    pub fn int_load_constraint_c(&self, c: f64, do_clamp: bool, recovery_clamp: f64) -> Vec<f64> {
        let mut rhs = self.link.int_load_constraint_c(c, do_clamp, recovery_clamp);
        let approach = self.link.state.rel_m_dt.pos.x;
        if self.link.compiled_quirks || c <= 0. || self.restitution == 0. || approach < 0.15 {
            return rhs;
        }
        if let Some(l) = self.link.limit(LockLimitDof::X) {
            if l.is_active()
                && l.upper_constraint_active()
                && l.max() - self.link.state.rel_m.pos.x <= approach / c + 1e-12
            {
                let upper = self.link.mask.active() + usize::from(l.lower_constraint_active());
                rhs[upper] = rhs[upper].min(-self.restitution * approach);
            }
        }
        rhs
    }

    /// `GetDiameter`: the diameter of the pin, in metres.
    pub fn diameter(&self) -> f64 {
        self.diameter
    }

    /// `SetDiameter`; only the contact point depends on it. False, unchanged, for a negative or non-finite value.
    pub fn set_diameter(&mut self, diameter: f64) -> bool {
        set(&mut self.diameter, diameter)
    }

    /// `GetEccentricity`: the distance of the pin center from the hole center, in metres.
    pub fn eccentricity(&self) -> f64 {
        self.link.state.dist
    }

    /// `GetAxisAngularLocation`: the angle of marker 2 in body 2, turned to an axis with a positive Z component: the
    /// direction of the pin from the X axis of body 2 when the hole is along Z of body 2. In [0, 2π].
    pub fn axis_angular_location(&self) -> f64 {
        let Some((angle, axis)) = self.link.marker2.rotation.angle_axis() else {
            return 0.;
        };
        if axis.z < 0. {
            TAU - angle
        } else {
            angle
        }
    }

    /// `GetRotationAngle`: the rotation of the pin in marker 2, in radians.
    pub fn rotation_angle(&self) -> f64 {
        self.link.state.rel_angle
    }

    /// `GetContactPosAbs`: the point of the wall nearest to the pin, zero before the first update.
    pub fn contact_pos_abs(&self) -> Vec3 {
        self.marker2_abs.map_or(Vec3::ZERO, |m| {
            m.position - self.contact_normal_abs() * (self.clearance + self.diameter / 2.)
        })
    }

    /// `GetContactNormalAbs`: from the wall toward the hole center.
    pub fn contact_normal_abs(&self) -> Vec3 {
        self.marker2_abs
            .map_or(Vec3::X, |m| m.rotation.rotate(-Vec3::X))
    }

    /// `GetContactForceAbs`: the normal and the friction force of the pin on the hole, in world axes, in N.
    pub fn contact_force_abs(&self) -> Vec3 {
        self.contact_force
    }

    fn in_marker2(&self, v: Vec3) -> Vec3 {
        self.marker2_abs
            .map_or(Vec3::ZERO, |m| m.rotation.conjugate().rotate(v))
    }

    /// `GetContactForceNormal`: the contact force along X of marker 2.
    pub fn contact_force_normal(&self) -> f64 {
        self.in_marker2(self.contact_force).x
    }

    /// `GetContactForceTangential`: the contact force along Y of marker 2.
    pub fn contact_force_tangential(&self) -> f64 {
        self.in_marker2(self.contact_force).y
    }

    /// `GetContactSpeedTangential`: the speed of the pin on the wall along Y of marker 2, in m/s.
    pub fn contact_speed_tangential(&self) -> f64 {
        self.in_marker2(self.contact_speed).y
    }

    /// `Update(time)` at the body states: marker 2 turns to the pin, then the rows and the friction force from the
    /// reaction of the last [LinkLock::int_state_scatter_reactions]. None, with the link unchanged, as
    /// [LinkLock::update].
    pub fn update(
        &mut self,
        time: f64,
        body1: &LockBodyState,
        body2: &LockBodyState,
    ) -> Option<()> {
        if !body1.valid() || !body2.valid() {
            return None;
        }
        let mut next = self.clone();
        let [f1, f2] = [body1, body2].map(|b| Frame::new(b.position, b.rotation));
        let hole = f2 * self.link.marker2;
        let pin = f1.transform_point(self.link.marker1.position);
        let across = pin - hole.position;
        let axes = clearance_axes(hole.rotation.rotate(Vec3::Z), across);
        let turned = Frame {
            position: hole.position,
            rotation: Quat::from_axes(axes[0], axes[1], axes[2]),
        };
        // Project onto the hole axis before adding the radial arm. An axial offset must not
        // give the friction force an extra moment about the pin.
        next.marker2_abs = Some(if self.link.compiled_quirks {
            turned
        } else {
            Frame {
                position: hole.position + axes[2] * across.dot(axes[2]),
                ..turned
            }
        });
        next.link.marker2.rotation = (f2.rotation.conjugate() * turned.rotation).normalized();
        let friction = next.contact(body1, body2, next.in_marker2(across).x);
        let torque = if next.link.compiled_quirks {
            Vec3::ZERO
        } else {
            // The lock applies forces at marker 1. Shift the moment to the contact point.
            next.in_marker2(next.contact_pos_abs() - pin)
                .cross(friction)
        };
        let velocity = next.link.state.rel_m_dt.pos;
        // Only the in-plane velocity contributes to centripetal acceleration. The historical
        // reference used the full marker separation and included the axial component of velocity.
        let (curvature, speed2) = if next.link.compiled_quirks {
            (
                across.norm(),
                velocity.y * velocity.y + velocity.z * velocity.z,
            )
        } else {
            (axes[2].cross(across).norm(), velocity.y * velocity.y)
        };
        next.link.update_with(
            body1,
            body2,
            |l| {
                l.update_time(time)?;
                super::pulley::impose(l, Vec3::new(self.clearance, 0., 0.));
                // The centripetal acceleration of the pin about the hole center.
                if curvature > 16. * f64::EPSILON * across.norm() {
                    l.state.delta_c_dtdt.pos.x = -speed2 / curvature;
                }
                Some(())
            },
            |l| {
                l.state.c_force = friction;
                l.state.c_torque = torque;
            },
        )?;
        *self = next;
        Some(())
    }

    /// The contact force and speed of `UpdateForces`; returns the friction force on body 1 in the axes of marker 2.
    fn contact(&mut self, body1: &LockBodyState, body2: &LockBodyState, x: f64) -> Vec3 {
        let normal_force = -self.link.react_force.x;
        let normal = self.contact_normal_abs();
        let locked = self.link.mask.row(0).is_some_and(|r| r.is_active());
        let touching = !self.link.compiled_quirks
            && normal_force < 0.
            && self.link.limit(LockLimitDof::X).is_some_and(|l| {
                l.is_active() && l.upper_constraint_active() && x >= l.max() - 1e-12
            });
        if !self.link.compiled_quirks && !touching {
            self.contact_speed = Vec3::ZERO;
            self.contact_force = Vec3::ZERO;
            return Vec3::ZERO;
        }
        let mut friction = Vec3::ZERO;
        if locked || touching {
            let point = self.contact_pos_abs();
            let speed = |b: &LockBodyState| {
                let arm = b.rotation.conjugate().rotate(point - b.position);
                b.velocity + b.rotation.rotate(b.angular_velocity.cross(arm))
            };
            self.contact_speed = speed(body1) - speed(body2);
            let tangential = self.contact_speed - normal * self.contact_speed.dot(normal);
            let threshold = if self.link.compiled_quirks { 0. } else { 1e-12 };
            if tangential.norm() > threshold {
                friction = tangential.normalized() * (self.friction * -normal_force);
            }
        }
        self.contact_force = normal * normal_force + friction;
        let on_pin = self.in_marker2(friction);
        if self.link.compiled_quirks {
            on_pin
        } else {
            -on_pin
        }
    }

    /// `SupportsCheckpoint` of C++ is false, because its checkpoint does not hold marker 2. The archive holds it.
    pub fn supports_checkpoint(&self) -> bool {
        true
    }

    /// `ArchiveOut`: every setting, the contact of the last update and the lock joint ([LinkLock::write_archive]).
    pub fn write_archive(&self) -> Vec<u8> {
        let mut w = Writer::new(*b"CLEA");
        let ok = (|| {
            for v in [
                self.clearance,
                self.friction,
                self.restitution,
                self.diameter,
            ] {
                w.f64(v)?;
            }
            w.vec3(self.contact_force)?;
            w.vec3(self.contact_speed)?;
            w.bool(self.marker2_abs.is_some())?;
            super::pulley::write_frame(&mut w, self.marker2_abs.unwrap_or(Frame::IDENTITY))?;
            // The centripetal term of the next update reads this speed.
            w.vec3(self.link.state.rel_m_dt.pos)?;
            w.bytes(&self.link.write_archive())
        })();
        debug_assert!(ok.is_some());
        w.finish()
    }

    /// `ArchiveIn`: None for a damaged record or a value that a setter refuses.
    pub fn read_archive(bytes: &[u8]) -> Option<Self> {
        let mut r = Reader::new(bytes, *b"CLEA")?;
        let mut c = Self::new();
        let v = [r.f64()?, r.f64()?, r.f64()?, r.f64()?];
        c.contact_force = r.vec3()?;
        c.contact_speed = r.vec3()?;
        let placed = r.bool()?;
        let frame = super::pulley::read_frame(&mut r)?;
        c.marker2_abs = placed.then_some(frame);
        let speed = r.vec3()?;
        // The setters move the limit, which the archive of the lock joint then replaces.
        let ok = c.set_clearance(v[0])
            && c.set_friction(v[1])
            && c.set_restitution(v[2])
            && c.set_diameter(v[3]);
        c.link = LinkLock::read_archive(r.bytes()?)?;
        c.link.state.rel_m_dt.pos = speed;
        (ok && (frame.rotation.norm() - 1.).abs() <= 1e-10
            && c.link.limit(LockLimitDof::X).is_some()
            && c.link.kind == LockType::Clearance
            && r.done())
        .then_some(c)
    }
}

fn set(field: &mut f64, value: f64) -> bool {
    let ok = value.is_finite() && value >= 0.;
    if ok {
        *field = value;
    }
    ok
}
