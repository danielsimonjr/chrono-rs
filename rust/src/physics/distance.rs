//! Distance constraints in active rigid-body order. Translation columns are
//! in world axes, angular columns are in the body's principal axes.
use super::{Error, System};
use crate::{
    joints::{DistanceData, DistanceSample, Mode},
    math::{Frame, Quat, Vec3},
};

mod descriptor;
mod link;
pub use link::DistanceLink;

/// A signed distance gap and its sparse velocity Jacobian. Inactive bodies
/// contribute to the current distance but have no columns.
#[derive(Clone, Debug, PartialEq)]
pub struct DistanceRow {
    pub mode: Mode,
    pub distance: f64,
    pub gap: f64,
    pub jacobian: Vec<(usize, f64)>,
}

impl DistanceRow {
    pub(super) fn scaled_gap(&self, scale: f64, clamp: Option<f64>) -> f64 {
        let term = scale * self.gap;
        match clamp {
            Some(cap) if self.mode == Mode::Rod => term.clamp(-cap, cap),
            Some(cap) => term.max(-cap),
            None => term,
        }
    }

    fn product(&self, v: &[f64]) -> f64 {
        self.jacobian.iter().map(|&(j, a)| v[j] * a).sum()
    }
}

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
struct LinkBlocks {
    distance: f64,
    gap: f64,
    jacobian: [[f64; 6]; 2],
}

impl DistanceData {
    fn blocks(&self, frames: [Frame; 2]) -> Result<LinkBlocks, Error> {
        let [fa, fb] = frames;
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
    fn distance_rows_at(&self, x: &[f64]) -> Result<Vec<DistanceRow>, Error> {
        let mut next = 0;
        let offsets = self
            .bodies
            .iter()
            .map(|b| {
                if !b.is_active() {
                    None
                } else {
                    next += 1;
                    Some(next - 1)
                }
            })
            .collect::<Vec<_>>();
        if x.len() != 7 * next {
            return Err(Error::InvalidBody);
        }
        let pose = |id: usize| -> Result<Frame, Error> {
            let body = self.bodies.get(id).ok_or(Error::ConstraintFailure)?;
            if let Some(row) = offsets[id] {
                let j = 7 * row;
                Ok(Frame {
                    position: Vec3::new(x[j], x[j + 1], x[j + 2]),
                    rotation: Quat::new(x[j + 3], x[j + 4], x[j + 5], x[j + 6]),
                })
            } else {
                body.validate()?;
                Ok(body.frame())
            }
        };
        self.joints
            .iter()
            .map(|joint| {
                let data = joint.distance_data().ok_or(Error::ConstraintFailure)?;
                let [a, b] = data.bodies;
                let blocks = data.blocks([pose(a)?, pose(b)?])?;
                if offsets[a].is_none() && offsets[b].is_none() {
                    return Err(Error::ConstraintFailure);
                }
                let mut jacobian = Vec::with_capacity(12);
                for (id, terms) in data.bodies.into_iter().zip(blocks.jacobian) {
                    if let Some(row) = offsets[id] {
                        jacobian
                            .extend(terms.into_iter().enumerate().map(|(j, v)| (row * 6 + j, v)));
                    }
                }
                Ok(DistanceRow {
                    mode: data.mode,
                    distance: blocks.distance,
                    gap: blocks.gap,
                    jacobian,
                })
            })
            .collect()
    }

    /// Evaluate the active distance rows in joint insertion order at the
    /// current pose. Supports bilateral rods and both unilateral limits.
    pub fn load_constraint_jacobians(&self) -> Result<Vec<DistanceRow>, Error> {
        self.distance_rows_at(&self.state_gather()?.x)
    }

    fn validate_qc(&self, qc: &[f64], scale: f64) -> Result<(), Error> {
        if qc.len() != self.joints.len() || !scale.is_finite() || !finite(qc) {
            return Err(Error::ConstraintFailure);
        }
        Ok(())
    }

    /// Add c*C. Clamp the scaled term before accumulation. Limit constraints
    /// only clamp the negative (infeasible) side.
    pub fn load_constraint_c(
        &self,
        qc: &mut [f64],
        scale: f64,
        clamp: Option<f64>,
    ) -> Result<(), Error> {
        self.validate_qc(qc, scale)?;
        if clamp.is_some_and(|v| !v.is_finite() || v < 0.) {
            return Err(Error::ConstraintFailure);
        }
        let rows = self.load_constraint_jacobians()?;
        accumulate(qc, rows.iter().map(|row| row.scaled_gap(scale, clamp)))
    }

    /// The partial time derivative is zero for fixed-length rods and limits.
    pub fn load_constraint_ct(&self, qc: &mut [f64], scale: f64) -> Result<(), Error> {
        self.validate_qc(qc, scale)?;
        self.load_constraint_jacobians()?;
        Ok(())
    }

    pub fn load_constraint_cqv(&self, qc: &mut [f64], w: &[f64], scale: f64) -> Result<(), Error> {
        self.validate_qc(qc, scale)?;
        if w.len() != 6 * self.active_count() || !finite(w) {
            return Err(Error::ConstraintFailure);
        }
        let rows = self.load_constraint_jacobians()?;
        accumulate(qc, rows.iter().map(|row| scale * row.product(w)))
    }

    pub fn load_residual_cql(
        &self,
        r: &mut [f64],
        lambda: &[f64],
        scale: f64,
    ) -> Result<(), Error> {
        self.validate_qc(lambda, scale)?;
        if r.len() != 6 * self.active_count() || !finite(r) {
            return Err(Error::ConstraintFailure);
        }
        let mut next = r.to_vec();
        for (row, l) in self.load_constraint_jacobians()?.iter().zip(lambda) {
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

    /// Return multipliers in joint order. Reactions start at zero and are
    /// not persisted by rigid-body checkpoints.
    pub fn state_gather_reactions(&self) -> Result<Vec<f64>, Error> {
        Ok(self
            .load_constraint_jacobians()?
            .iter()
            .enumerate()
            .map(|(i, row)| {
                let tension = self.distance_reaction(i).unwrap_or(0.);
                if row.mode == Mode::MaxDistance {
                    tension
                } else {
                    -tension
                }
            })
            .collect())
    }

    /// ChLinkDistance stores the force on body B along B-to-A. Its sign
    /// relative to L is reversed for rods and minimum-distance limits.
    pub fn state_scatter_reactions(&mut self, lambda: &[f64]) -> Result<(), Error> {
        self.validate_qc(lambda, 1.)?;
        let rows = self.load_constraint_jacobians()?;
        let mut next = Vec::with_capacity(lambda.len());
        for (i, (&l, row)) in lambda.iter().zip(rows).enumerate() {
            let tension = if row.mode == Mode::MaxDistance { l } else { -l };
            let sample = DistanceSample::new(self.joints[i], &self.bodies, tension);
            sample.loads().ok_or(Error::ConstraintFailure)?;
            next.push((i, sample));
        }
        self.distance_reactions = next;
        Ok(())
    }

    /// Add c*d(Cq*v)/dt along constant generalized speeds. Perturbing a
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
        self.validate_qc(qc, scale)?;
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
                .distance_rows_at(&pos)?
                .iter()
                .map(|row| row.product(v))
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
