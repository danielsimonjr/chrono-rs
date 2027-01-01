//! ChSystem force and mass residuals in active velocity order. Work on a
//! copy so that bad input or overflow cannot partially update the residual.
use super::{applied::Applied, Body, BodyAccumulator, Error, System};

fn wrench(load: BodyAccumulator) -> [f64; 6] {
    let f = load.force;
    let t = load.torque;
    [f.x, f.y, f.z, t.x, t.y, t.z]
}

pub(super) fn mass(body: &Body) -> [f64; 6] {
    let m = body.mass;
    let i = body.inertia;
    [m, m, m, i.x, i.y, i.z]
}

impl System {
    fn validate_residual(&self, r: &[f64], scale: f64) -> Result<(), Error> {
        if r.len() == 6 * self.active_count()
            && scale.is_finite()
            && r.iter().all(|v| v.is_finite())
        {
            Ok(())
        } else {
            Err(Error::InvalidBody)
        }
    }

    fn accumulate_rows(
        &self,
        r: &mut [f64],
        mut terms: impl FnMut(usize, usize, &Body) -> [f64; 6],
    ) -> Result<(), Error> {
        let mut next = r.to_vec();
        let active = self
            .bodies
            .iter()
            .enumerate()
            .filter(|(_, b)| b.is_active());
        for (row, ((id, body), block)) in active.zip(next.as_chunks_mut::<6>().0).enumerate() {
            body.validate()?;
            for (entry, term) in block.iter_mut().zip(terms(id, row, body)) {
                *entry += term;
                if !entry.is_finite() {
                    return Err(Error::InvalidBody);
                }
            }
        }
        r.copy_from_slice(&next);
        Ok(())
    }

    /// Add scale times the current force residual. Read fresh transient
    /// loads and accumulators without consuming them. Includes gravity,
    /// gyroscopic terms and supported force laws. Contact and soil terms
    /// use the last accepted step, as for the applied-load query.
    pub fn load_residual_f(&self, r: &mut [f64], scale: f64) -> Result<(), Error> {
        self.force_residual(r, scale, false, false)
    }

    pub(super) fn force_residual(
        &self,
        r: &mut [f64],
        scale: f64,
        motors: bool,
        retained_spin: bool,
    ) -> Result<(), Error> {
        self.validate_residual(r, scale)?;
        let loads = Applied::start(&self.bodies, self.gravity, self.nsc.is_none())
            .evaluate_with_motors(self, motors, retained_spin)
            .ok_or(Error::InvalidBody)?;
        self.accumulate_rows(r, |id, _, _| wrench(loads[id]).map(|f| f * scale))
    }

    /// ChBody::IntLoadResidual_F_applied over active bodies. Only body
    /// accumulators and queued body forces and torques contribute here.
    pub fn load_residual_f_applied(&self, r: &mut [f64], scale: f64) -> Result<(), Error> {
        self.validate_residual(r, scale)?;
        self.accumulate_rows(r, |_, _, body| {
            let mut load = BodyAccumulator {
                force: body.force,
                torque: body.direction_to_local(body.torque),
            };
            for slot in &body.accumulators {
                load.force += slot.force;
                load.torque += slot.torque;
            }
            wrench(load).map(|f| f * scale)
        })
    }

    /// Add scale times M*w, where w is any vector in velocity order. M holds the bodies only: a system with a stiff
    /// custom load is refused with [Error::ConstraintFailure].
    pub fn load_residual_mv(&self, r: &mut [f64], w: &[f64], scale: f64) -> Result<(), Error> {
        self.validate_residual(r, scale)?;
        if w.len() != r.len() || !w.iter().all(|v| v.is_finite()) {
            return Err(Error::InvalidBody);
        }
        if self.stiff_custom_loads() {
            return Err(Error::ConstraintFailure);
        }
        let blocks = w.as_chunks::<6>().0;
        self.accumulate_rows(r, |_, row, body| {
            let m = mass(body);
            let v = blocks[row];
            std::array::from_fn(|i| {
                if i < 3 {
                    scale * m[i] * v[i]
                } else {
                    (m[i] * v[i]) * scale
                }
            })
        })
    }

    /// Add scale times diag(M). The accumulated error is unchanged because
    /// body moments are already represented in principal axes. A stiff custom load is refused as in
    /// [Self::load_residual_mv].
    pub fn load_lumped_mass_md(
        &self,
        md: &mut [f64],
        error: f64,
        scale: f64,
    ) -> Result<f64, Error> {
        self.validate_residual(md, scale)?;
        if !error.is_finite() {
            return Err(Error::InvalidBody);
        }
        if self.stiff_custom_loads() {
            return Err(Error::ConstraintFailure);
        }
        self.accumulate_rows(md, |_, _, body| mass(body).map(|m| scale * m))?;
        Ok(error)
    }
}
