//! ChSystem descriptor transfer for rigid bodies and distance constraints.
//! The descriptor owns a snapshot of variables and Jacobians. Rebuild it
//! after changing topology, mass or pose.
use super::super::residuals::mass;
use super::{Error, Mode, System};
use crate::{
    descriptor::{ConstraintFlags, ConstraintMode, DescriptorRow, SystemDescriptor},
    variables::Variables,
};

fn window(data: &[f64], offset: usize, n: usize) -> Result<&[f64], Error> {
    data.get(offset..)
        .and_then(|tail| tail.get(..n))
        .ok_or(Error::ConstraintFailure)
}

impl System {
    /// Inject six-DOF diagonal variables and scalar link rows. off_v
    /// locates the active slices of v and R, off_l those of L and Qc.
    /// Fixed bodies keep a disabled block and consume no input coordinates.
    pub fn int_to_descriptor(
        &self,
        off_v: usize,
        v: &[f64],
        r: &[f64],
        off_l: usize,
        lambda: &[f64],
        qc: &[f64],
    ) -> Result<SystemDescriptor, Error> {
        self.check_rigid_solve(true)?;
        let nv = 6 * self.active_count();
        let nc = self.joints.len();
        let v = window(v, off_v, nv)?;
        let r = window(r, off_v, nv)?;
        let lambda = window(lambda, off_l, nc)?;
        let qc = window(qc, off_l, nc)?;
        if nv == 0 || nv + nc > 250_000 {
            return Err(Error::ConstraintFailure);
        }
        let mut variables = Vec::with_capacity(self.bodies.len());
        let mut offset = 0;
        for body in &self.bodies {
            body.validate()?;
            let mut block = Variables::diagonal(6).map_err(|_| Error::InvalidBody)?;
            block.set_disabled(body.fixed);
            block
                .set_mass(&mass(body))
                .map_err(|_| Error::InvalidBody)?;
            if !body.fixed {
                block
                    .set_state(&v[offset..offset + 6])
                    .map_err(|_| Error::InvalidBody)?;
                block
                    .set_force(&r[offset..offset + 6])
                    .map_err(|_| Error::InvalidBody)?;
                offset += 6;
            }
            variables.push(block);
        }
        let mut constraints = Vec::with_capacity(nc);
        for (i, joint) in self.joints.iter().enumerate() {
            let data = joint.distance_data().ok_or(Error::ConstraintFailure)?;
            let frames = self.distance_bodies(data.bodies)?.map(|b| b.frame());
            let blocks = data.blocks(frames)?;
            constraints.push(DescriptorRow {
                variables: data.bodies,
                jacobian: blocks.jacobian.map(Vec::from),
                bias: qc[i],
                lambda: lambda[i],
                flags: if data.mode == Mode::Rod {
                    ConstraintFlags::valid()
                } else {
                    ConstraintFlags::valid().with_mode(ConstraintMode::Unilateral)
                },
            });
        }
        SystemDescriptor::new(variables, vec![], constraints).map_err(|_| Error::ConstraintFailure)
    }

    // Validate both active and fixed sides before using caller-owned data.
    fn descriptor_gaps(&self, d: &SystemDescriptor) -> Result<Vec<f64>, Error> {
        self.check_rigid_solve(true)?;
        if d.variables().len() != self.bodies.len()
            || d.constraints().len() != self.joints.len()
            || !d.blocks().is_empty()
        {
            return Err(Error::ConstraintFailure);
        }
        for (variable, body) in d.variables().iter().zip(&self.bodies) {
            if variable.is_disabled() != body.fixed
                || !variable.is_diagonal()
                || *variable.mass() != mass(body)
            {
                return Err(Error::ConstraintFailure);
            }
        }
        self.joints
            .iter()
            .zip(d.constraints())
            .map(|(joint, row)| {
                let data = joint.distance_data().ok_or(Error::ConstraintFailure)?;
                let blocks = data.blocks(self.distance_bodies(data.bodies)?.map(|b| b.frame()))?;
                if !row.flags.is_active()
                    || row.variables != data.bodies
                    || row.flags.is_unilateral() != (data.mode != Mode::Rod)
                    || row.flags.compliance() != 0.
                    || row.jacobian[0] != blocks.jacobian[0]
                    || row.jacobian[1] != blocks.jacobian[1]
                {
                    return Err(Error::ConstraintFailure);
                }
                Ok(blocks.gap)
            })
            .collect()
    }

    /// Transfer active velocity and multiplier values back into two
    /// offset slices. Preserve padding and validate both before writing.
    pub fn int_from_descriptor(
        &self,
        d: &SystemDescriptor,
        off_v: usize,
        v: &mut [f64],
        off_l: usize,
        lambda: &mut [f64],
    ) -> Result<(), Error> {
        self.descriptor_gaps(d)?;
        let nv = d.active_dofs();
        let nc = d.active_constraints();
        window(v, off_v, nv)?;
        window(lambda, off_l, nc)?;
        v[off_v..off_v + nv].copy_from_slice(&d.state());
        lambda[off_l..off_l + nc].copy_from_slice(&d.multipliers());
        Ok(())
    }

    /// Clear only the constraint RHS. Variable forces and L are untouched.
    pub fn constraints_bi_reset(&self, d: &mut SystemDescriptor) -> Result<(), Error> {
        self.descriptor_gaps(d)?;
        d.set_biases(&vec![0.; d.active_constraints()])
            .map_err(|_| Error::ConstraintFailure)
    }

    /// Legacy ChLinkDistance::ConstraintsBiLoad_C clamps both signs even
    /// for unilateral links, unlike IntLoadConstraint_C. These autonomous
    /// links have no additional legacy Ct or Qc contributions.
    pub fn constraints_bi_load_c(
        &self,
        d: &mut SystemDescriptor,
        factor: f64,
        clamp: Option<f64>,
    ) -> Result<(), Error> {
        if !factor.is_finite() || clamp.is_some_and(|v| !v.is_finite() || v < 0.) {
            return Err(Error::ConstraintFailure);
        }
        let gaps = self.descriptor_gaps(d)?;
        let mut biases = d.biases();
        for (bias, gap) in biases.iter_mut().zip(gaps) {
            let term = factor * gap;
            *bias += clamp.map_or(term, |cap| term.clamp(-cap, cap));
        }
        d.set_biases(&biases).map_err(|_| Error::ConstraintFailure)
    }

    /// Store signed link forces from the descriptor's current multipliers.
    pub fn constraints_fetch_reactions(
        &mut self,
        d: &SystemDescriptor,
        factor: f64,
    ) -> Result<(), Error> {
        self.descriptor_gaps(d)?;
        if !factor.is_finite() {
            return Err(Error::ConstraintFailure);
        }
        let mut lambda = d.multipliers();
        for value in &mut lambda {
            *value *= factor;
        }
        self.state_scatter_reactions(&lambda)
    }
}
