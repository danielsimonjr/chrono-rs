//! Distance constraints in active rigid-body order. Translation columns are
//! in world axes, angular columns are in the body's principal axes.
use super::{Error, System};
use crate::{
    joints::{Joint, Mode},
    math::{Frame, Quat, Vec3},
};

/// A signed distance gap and its sparse velocity Jacobian. Fixed bodies
/// contribute to the current distance but have no columns.
#[derive(Clone, Debug, PartialEq)]
pub struct DistanceRow {
    pub mode: Mode,
    pub distance: f64,
    pub gap: f64,
    pub jacobian: Vec<(usize, f64)>,
}

impl DistanceRow {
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

impl System {
    fn distance_rows_at(&self, x: &[f64]) -> Result<Vec<DistanceRow>, Error> {
        let mut next = 0;
        let offsets = self
            .bodies
            .iter()
            .map(|b| {
                if b.fixed {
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
                let (a, b, ra, rb, length, mode) = match *joint {
                    Joint::Distance { a, b, length, mode } => {
                        (a, b, Vec3::ZERO, Vec3::ZERO, length, mode)
                    }
                    Joint::DistanceAt {
                        a,
                        b,
                        local_a,
                        local_b,
                        length,
                        mode,
                    } => (a, b, local_a, local_b, length, mode),
                    _ => return Err(Error::ConstraintFailure),
                };
                let (fa, fb) = (pose(a)?, pose(b)?);
                let delta = fa.transform_point(ra) - fb.transform_point(rb);
                let distance = delta.norm();
                if a == b
                    || !length.is_finite()
                    || length <= 0.
                    || !distance.is_finite()
                    || (offsets[a].is_none() && offsets[b].is_none())
                {
                    return Err(Error::ConstraintFailure);
                }
                let sign = if mode == Mode::MaxDistance { -1. } else { 1. };
                let normal = delta.normalized() * sign;
                let mut jacobian = Vec::with_capacity(12);
                for (id, frame, arm, n) in [(a, fa, ra, normal), (b, fb, rb, -normal)] {
                    if let Some(row) = offsets[id] {
                        let moment = arm.cross(frame.rotation.conjugate().rotate(n));
                        if !moment.is_finite() {
                            return Err(Error::ConstraintFailure);
                        }
                        let terms = [n.x, n.y, n.z, moment.x, moment.y, moment.z];
                        jacobian
                            .extend(terms.into_iter().enumerate().map(|(j, v)| (row * 6 + j, v)));
                    }
                }
                Ok(DistanceRow {
                    mode,
                    distance,
                    gap: sign * (distance - length),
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
        accumulate(
            qc,
            rows.iter().map(|row| {
                let term = scale * row.gap;
                match clamp {
                    Some(cap) if row.mode == Mode::Rod => term.clamp(-cap, cap),
                    Some(cap) => term.max(-cap),
                    None => term,
                }
            }),
        )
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

    /// Add c*d(Cq*v)/dt along constant generalized speeds. Perturbing a
    /// copy of x leaves the system and its speed or contact history intact.
    pub fn load_constraint_bias(
        &self,
        qc: &mut [f64],
        scale: f64,
        interval: f64,
        look_ahead: bool,
    ) -> Result<(), Error> {
        self.validate_qc(qc, scale)?;
        if !interval.is_finite() {
            return Err(Error::ConstraintFailure);
        }
        if qc.is_empty() {
            return Ok(());
        }
        let state = self.state_gather()?;
        let layout = self.state_layout()?;
        let h = if interval > 0. { interval } else { 1e-6 };
        let delta = (state.time + h.max(1e-12 * state.time.abs())) - state.time;
        if !delta.is_finite() || delta <= 0. {
            return Err(Error::ConstraintFailure);
        }
        let residual = |k: f64| -> Result<Vec<f64>, Error> {
            let v = &state.v;
            let step = v.iter().map(|w| w * (k * delta)).collect::<Vec<_>>();
            let pos = layout
                .increment(&state.x, &step)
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
