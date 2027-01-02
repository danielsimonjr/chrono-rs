//! ChSystem and ChBody state transfer. Only active rigid bodies participate.
//! Component order is stable across calls until the active set changes.
use super::{nonnegative, Body, Error, System};
use crate::{
    chrono_checkpoint::BodyState,
    math::{Quat, Vec3},
    quaternion_rate::QuaternionRate,
    timestepper::StateLayout,
};

/// COM position, orientation (WXYZ), world translation rate and local spin.
/// Inactive (fixed or asleep) bodies do not occupy any rows, as in ChAssembly.
#[derive(Clone, Debug, PartialEq)]
pub struct RigidState {
    pub time: f64,
    pub x: Vec<f64>,
    pub v: Vec<f64>,
}

impl RigidState {
    pub fn packed(&self) -> Vec<f64> {
        [self.x.as_slice(), self.v.as_slice()].concat()
    }
}

fn triple(v: &[f64]) -> Vec3 {
    Vec3::new(v[0], v[1], v[2])
}

fn push(out: &mut Vec<f64>, v: Vec3) {
    out.extend([v.x, v.y, v.z]);
}

pub(super) fn parent_acceleration(q: Quat, qddot: Quat) -> Vec3 {
    (qddot * q.conjugate()).vector() * 2.
}

impl Body {
    // The public fields remain authoritative if directly changed.
    pub(super) fn retained_qddot(&self) -> Option<Quat> {
        let dd = self.scatter_qddot?;
        (dd.norm().is_finite()
            && self.angular_acceleration == parent_acceleration(self.orientation, dd))
        .then_some(dd)
    }

    fn scatter_motion(&mut self, x: &[f64; 7], v: &[f64; 6]) -> Result<(), Error> {
        // ChBody::IntStateScatter leaves q_dtdt untouched. Project it on the
        // updated axes, even if the new quaternion uses the opposite sign.
        let dd = self
            .retained_qddot()
            .or_else(|| {
                QuaternionRate::from_parent(
                    self.orientation,
                    self.angular_velocity,
                    self.angular_acceleration,
                )
                .map(QuaternionRate::dt2)
            })
            .ok_or(Error::InvalidBody)?;
        let q = Quat::new(x[3], x[4], x[5], x[6]);
        let spin = triple(&v[3..]) * 0.5;
        let motion = BodyState {
            position: triple(x),
            orientation: q,
            velocity: triple(v),
            orientation_rate: q * Quat::new(0., spin.x, spin.y, spin.z),
        };
        motion.apply(self).ok_or(Error::InvalidBody)?;
        if !self.clamp_speed() {
            return Err(Error::InvalidBody);
        }
        self.angular_acceleration = parent_acceleration(self.orientation, dd);
        self.scatter_qddot = Some(dd);
        self.validate()
    }

    fn scatter_acceleration(&mut self, a: &[f64; 6]) -> Result<(), Error> {
        let rate = QuaternionRate::from_local(
            self.orientation,
            self.direction_to_local(self.angular_velocity),
            triple(&a[3..]),
        )
        .ok_or(Error::InvalidBody)?;
        self.acceleration = triple(a);
        self.angular_acceleration = parent_acceleration(self.orientation, rate.dt2());
        self.scatter_qddot = Some(rate.dt2());
        self.validate()
    }
}

impl System {
    pub(super) fn active_count(&self) -> usize {
        self.bodies.iter().filter(|b| b.is_active()).count()
    }

    /// Rigid-body layout, independent of collision geometry and joint count. The shafts and the nodes of the meshes are not
    /// in it: `ancf_core::Mesh::state` has the coordinates of a mesh.
    pub fn state_layout(&self) -> Result<StateLayout, Error> {
        let nv = self
            .active_count()
            .checked_mul(6)
            .ok_or(Error::InvalidBody)?;
        if nv > 1 << 20 {
            return Err(Error::InvalidBody);
        }
        StateLayout::new(nv, &(0..nv).step_by(6).collect::<Vec<_>>())
            .map_err(|_| Error::InvalidBody)
    }

    pub fn state_gather(&self) -> Result<RigidState, Error> {
        self.refuse_spring_ode()?;
        let count = self.active_count();
        let mut x = Vec::with_capacity(7 * count);
        let mut v = Vec::with_capacity(6 * count);
        for body in self.bodies.iter().filter(|b| b.is_active()) {
            let motion = BodyState::from_body(body).ok_or(Error::InvalidBody)?;
            let q = motion.orientation;
            let local = (q.conjugate() * motion.orientation_rate).vector() * 2.;
            if !local.is_finite() {
                return Err(Error::InvalidBody);
            }
            push(&mut x, motion.position);
            x.extend([q.w, q.x, q.y, q.z]);
            push(&mut v, motion.velocity);
            push(&mut v, local);
        }
        Ok(RigidState {
            time: self.time,
            x,
            v,
        })
    }

    /// Scatter a complete x,v at the requested nonnegative simulation time.
    /// Validate on trial bodies first. Existing loads and solver history stay
    /// associated with the same bodies and no dynamics step is taken.
    /// Commit rotational spring turns at the accepted pose. Consecutive
    /// relative rotations must differ by less than pi radians.
    pub fn state_scatter(&mut self, x: &[f64], v: &[f64], time: f64) -> Result<(), Error> {
        self.scatter_motion(x, v, time)?;
        for link in &mut self.torsion {
            link.track(&self.bodies);
        }
        Ok(())
    }

    // Solver stages and checkpoint restoration manage winding history
    // separately. A trial pose must never commit a spring revolution.
    pub(crate) fn scatter_motion(&mut self, x: &[f64], v: &[f64], time: f64) -> Result<(), Error> {
        self.refuse_spring_ode()?;
        let n = self.active_count();
        if x.len() != 7 * n || v.len() != 6 * n || !nonnegative(time) {
            return Err(Error::InvalidBody);
        }
        self.next.clone_from(&self.bodies);
        for ((body, pos), vel) in self
            .next
            .iter_mut()
            .filter(|b| b.is_active())
            .zip(x.as_chunks::<7>().0)
            .zip(v.as_chunks::<6>().0)
        {
            body.scatter_motion(pos, vel)?;
        }
        std::mem::swap(&mut self.next, &mut self.bodies);
        self.edited_distance_output.clear();
        self.time = time;
        Ok(())
    }

    pub fn state_scatter_packed(&mut self, y: &[f64], time: f64) -> Result<(), Error> {
        let (x, v) = self
            .state_layout()?
            .split(y)
            .map_err(|_| Error::InvalidBody)?;
        self.state_scatter(x, v, time)
    }

    /// World linear and body-local angular accelerations in velocity order.
    pub fn state_gather_acceleration(&self) -> Result<Vec<f64>, Error> {
        let mut a = Vec::with_capacity(self.active_count() * 6);
        for body in self.bodies.iter().filter(|b| b.is_active()) {
            let angular = body.direction_to_local(body.angular_acceleration);
            if !body.acceleration.is_finite() || !angular.is_finite() {
                return Err(Error::InvalidBody);
            }
            push(&mut a, body.acceleration);
            push(&mut a, angular);
        }
        Ok(a)
    }

    pub fn state_scatter_acceleration(&mut self, a: &[f64]) -> Result<(), Error> {
        if a.len() != 6 * self.active_count() {
            return Err(Error::InvalidBody);
        }
        self.next.clone_from(&self.bodies);
        for (body, acc) in self
            .next
            .iter_mut()
            .filter(|b| b.is_active())
            .zip(a.as_chunks::<6>().0)
        {
            body.scatter_acceleration(acc)?;
        }
        std::mem::swap(&mut self.next, &mut self.bodies);
        Ok(())
    }

    /// ChIntegrableIIorder::StateScatterDerivative consumes the acceleration
    /// half only. The velocity half cannot overwrite the current body speeds.
    pub fn state_scatter_derivative(&mut self, dydt: &[f64]) -> Result<(), Error> {
        let nv = self.active_count() * 6;
        if dydt.len() != 2 * nv || !dydt.iter().all(|v| v.is_finite()) {
            return Err(Error::InvalidBody);
        }
        self.state_scatter_acceleration(&dydt[nv..])
    }
}
