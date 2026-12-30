//! The constraint vectors of a system in active rigid-body order, and the edits of its distance links. Translation columns are
//! in world axes, angular columns are in the body's principal axes.
use super::{
    rows::{ConstraintRow, JointRow},
    Body, Error, System,
};
use crate::{
    joints::{DistanceData, Mode},
    math::{Frame, Quat, Vec3},
};

mod descriptor;
mod link;
pub use link::DistanceLink;

fn finite(v: &[f64]) -> bool {
    v.iter().all(|x| x.is_finite())
}

fn accumulate(result: &mut [f64], terms: impl Iterator<Item = f64>) -> Result<(), Error> {
    let next: Vec<_> = result.iter().zip(terms).map(|(a, b)| a + b).collect();
    if !finite(&next) || next.len() != result.len() {
        return Err(Error::ConstraintFailure);
    }
    result.copy_from_slice(&next);
    Ok(())
}

/// Keep both six-DOF sides for ChSystemDescriptor, even when one side
/// is a disabled support. Active Jacobian products skip disabled sides.
pub(super) struct LinkBlocks {
    pub distance: f64,
    pub gap: f64,
    pub jacobian: [[f64; 6]; 2],
}

impl DistanceData {
    /// The row between the bodies at `frames`, one frame for each body of the system.
    pub(super) fn blocks(&self, frames: &[Frame]) -> Result<LinkBlocks, Error> {
        let frame = |id: usize| frames.get(id).copied().ok_or(Error::ConstraintFailure);
        let [fa, fb] = [frame(self.bodies[0])?, frame(self.bodies[1])?];
        let [ra, rb] = self.local;
        let delta = fa.transform_point(ra) - fb.transform_point(rb);
        let distance = delta.norm();
        if self.bodies[0] == self.bodies[1]
            || !self.length.is_finite()
            || self.length <= 0.
            || !distance.is_finite()
        {
            return Err(Error::ConstraintFailure);
        }
        let sign = if self.mode == Mode::MaxDistance {
            -1.
        } else {
            1.
        };
        let normal = delta.normalized() * sign;
        let side = |frame: Frame, arm: Vec3, n: Vec3| -> Result<[f64; 6], Error> {
            let moment = arm.cross(frame.rotation.conjugate().rotate(n));
            if !moment.is_finite() {
                return Err(Error::ConstraintFailure);
            }
            Ok([n.x, n.y, n.z, moment.x, moment.y, moment.z])
        };
        Ok(LinkBlocks {
            distance,
            gap: sign * (distance - self.length),
            jacobian: [side(fa, ra, normal)?, side(fb, rb, -normal)?],
        })
    }
}

impl System {
    /// The frames of all bodies with the active ones at the positions `x`.
    fn frames_at(&self, x: &[f64]) -> Result<Vec<Frame>, Error> {
        if x.len() != 7 * self.active_count() {
            return Err(Error::InvalidBody);
        }
        let mut poses = x.as_chunks::<7>().0.iter();
        let frame = |body: &Body| {
            if let Some(&[a, b, c, w, x, y, z]) = body.is_active().then(|| poses.next()).flatten() {
                return Ok(Frame {
                    position: Vec3::new(a, b, c),
                    rotation: Quat::new(w, x, y, z),
                });
            }
            body.validate()?;
            Ok(body.frame())
        };
        self.bodies.iter().map(frame).collect()
    }

    fn rows_at(&self, x: &[f64], time: f64) -> Result<Vec<ConstraintRow>, Error> {
        let mut next = 0;
        let offsets: Vec<Option<usize>> = self
            .bodies
            .iter()
            .map(|b| {
                b.is_active().then(|| {
                    next += 6;
                    next - 6
                })
            })
            .collect();
        let row = |r: JointRow| {
            let [a, b] = r.bodies.map(|id| offsets[id]);
            if a.is_none() && b.is_none() {
                return Err(Error::ConstraintFailure);
            }
            let mut jacobian = Vec::with_capacity(12);
            for (offset, terms) in [a, b].into_iter().zip(r.blocks) {
                if let Some(o) = offset {
                    jacobian.extend(terms.into_iter().enumerate().map(|(j, v)| (o + j, v)));
                }
            }
            Ok(ConstraintRow {
                joint: r.joint,
                unilateral: r.unilateral,
                gap: r.gap,
                rate: r.rate,
                distance: r.distance,
                jacobian,
            })
        };
        let rows = self.joint_rows(&self.frames_at(x)?, time)?;
        rows.into_iter().map(row).collect()
    }

    /// The rows of all joints in the order of the joints at the current pose and time (`LoadConstraintJacobians`). Fails for
    /// a joint that a step refuses at this pose, and for one between two bodies that are fixed or asleep.
    pub fn load_constraint_jacobians(&self) -> Result<Vec<ConstraintRow>, Error> {
        self.rows_at(&self.state_gather()?.x, self.time)
    }

    /// The rows, for a vector `qc` with one value for each.
    fn rows_for(&self, qc: &[f64], scale: f64) -> Result<Vec<ConstraintRow>, Error> {
        let rows = self.load_constraint_jacobians()?;
        if qc.len() != rows.len() || !scale.is_finite() || !finite(qc) {
            return Err(Error::ConstraintFailure);
        }
        Ok(rows)
    }

    /// Add c*C. Clamp the scaled term before accumulation. Limit constraints
    /// only clamp the negative (infeasible) side.
    pub fn load_constraint_c(
        &self,
        qc: &mut [f64],
        scale: f64,
        clamp: Option<f64>,
    ) -> Result<(), Error> {
        self.load_constraint_c_with(qc, scale, clamp, |_| {})
    }

    pub(super) fn load_constraint_c_with(
        &self,
        qc: &mut [f64],
        scale: f64,
        clamp: Option<f64>,
        update: impl FnOnce(&mut [ConstraintRow]),
    ) -> Result<(), Error> {
        let mut rows = self.rows_for(qc, scale)?;
        update(&mut rows);
        if clamp.is_some_and(|v| !v.is_finite() || v < 0.) {
            return Err(Error::ConstraintFailure);
        }
        accumulate(qc, rows.iter().map(|row| row.scaled_gap(scale, clamp)))
    }

    /// Add `scale Ct`, the partial time derivative of the driven joints.
    pub fn load_constraint_ct(&self, qc: &mut [f64], scale: f64) -> Result<(), Error> {
        let rows = self.rows_for(qc, scale)?;
        accumulate(qc, rows.iter().map(|row| scale * row.rate))
    }

    pub fn load_constraint_cqv(&self, qc: &mut [f64], w: &[f64], scale: f64) -> Result<(), Error> {
        let rows = self.rows_for(qc, scale)?;
        if w.len() != 6 * self.active_count() || !finite(w) {
            return Err(Error::ConstraintFailure);
        }
        accumulate(qc, rows.iter().map(|row| scale * row.product(w)))
    }

    pub fn load_residual_cql(
        &self,
        r: &mut [f64],
        lambda: &[f64],
        scale: f64,
    ) -> Result<(), Error> {
        let rows = self.rows_for(lambda, scale)?;
        self.add_cql(r, lambda, scale, &rows)
    }

    pub(super) fn add_cql(
        &self,
        r: &mut [f64],
        lambda: &[f64],
        scale: f64,
        rows: &[ConstraintRow],
    ) -> Result<(), Error> {
        if rows.len() != lambda.len() || r.len() != 6 * self.active_count() || !finite(r) {
            return Err(Error::ConstraintFailure);
        }
        let mut next = r.to_vec();
        for (row, l) in rows.iter().zip(lambda) {
            let factor = l * scale;
            for &(index, coefficient) in &row.jacobian {
                next[index] += coefficient * factor;
            }
        }
        if !finite(&next) {
            return Err(Error::ConstraintFailure);
        }
        r.copy_from_slice(&next);
        Ok(())
    }

    /// Add c*d(Cq*v + Ct)/dt along constant generalized speeds. Perturbing a
    /// copy of x leaves the system and its speed or contact history intact.
    pub fn load_constraint_bias(
        &self,
        qc: &mut [f64],
        scale: f64,
        interval: f64,
        look_ahead: bool,
    ) -> Result<(), Error> {
        let state = self.state_gather()?;
        self.distance_bias_at(
            qc,
            scale,
            interval,
            look_ahead,
            (&state.x, &state.v, state.time),
        )
    }

    pub(super) fn distance_bias_at(
        &self,
        qc: &mut [f64],
        scale: f64,
        interval: f64,
        look_ahead: bool,
        (x, v, time): (&[f64], &[f64], f64),
    ) -> Result<(), Error> {
        self.rows_for(qc, scale)?;
        if !interval.is_finite() {
            return Err(Error::ConstraintFailure);
        }
        if qc.is_empty() {
            return Ok(());
        }
        let layout = self.state_layout()?;
        let h = if interval > 0. { interval } else { 1e-6 };
        let delta = (time + h.max(1e-12 * time.abs())) - time;
        if !delta.is_finite() || delta <= 0. {
            return Err(Error::ConstraintFailure);
        }
        let residual = |k: f64| -> Result<Vec<f64>, Error> {
            let step = v.iter().map(|w| w * (k * delta)).collect::<Vec<_>>();
            let pos = layout
                .increment(x, &step)
                .map_err(|_| Error::ConstraintFailure)?;
            Ok(self
                .rows_at(&pos, time + k * delta)?
                .iter()
                .map(|row| row.product(v) + row.rate)
                .collect())
        };
        let c = scale / (2. * delta);
        if look_ahead {
            let two = residual(2.)?;
            let one = residual(1.)?;
            let zero = residual(0.)?;
            accumulate(
                qc,
                (0..one.len()).map(|i| c * (4. * (one[i] - zero[i]) - (two[i] - zero[i]))),
            )
        } else {
            let plus = residual(1.)?;
            let minus = residual(-1.)?;
            accumulate(qc, (0..plus.len()).map(|i| c * (plus[i] - minus[i])))
        }
    }
}
