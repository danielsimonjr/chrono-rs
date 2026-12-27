//! ChSystem descriptor transfer for rigid bodies and the constraints of their joints.
//! The descriptor owns a snapshot of variables and Jacobians. Rebuild it
//! after changing topology, mass or pose.
use super::super::residuals::mass;
use super::{Body, Error, JointRow, System};
use crate::{
    descriptor::{ConstraintFlags, ConstraintMode, DescriptorRow, SystemDescriptor},
    joints::{Joint, Rotation},
    variables::Variables,
};

fn window(data: &[f64], offset: usize, n: usize) -> Result<&[f64], Error> {
    data.get(offset..)
        .and_then(|tail| tail.get(..n))
        .ok_or(Error::ConstraintFailure)
}

impl System {
    /// Inject six-DOF diagonal variables and the scalar rows of the joints. off_v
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
        self.check_rigid_items()?;
        let rows = self.current_rows()?;
        let nv = 6 * self.active_count();
        let nc = rows.len();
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
        let rows = rows.into_iter().zip(qc).zip(lambda);
        let constraints = rows
            .map(|((row, &bias), &lambda)| DescriptorRow {
                variables: row.bodies,
                jacobian: row.blocks.map(Vec::from),
                bias,
                lambda,
                flags: if row.unilateral {
                    ConstraintFlags::valid().with_mode(ConstraintMode::Unilateral)
                } else {
                    ConstraintFlags::valid()
                },
            })
            .collect();
        SystemDescriptor::new(variables, vec![], constraints).map_err(|_| Error::ConstraintFailure)
    }

    fn current_rows(&self) -> Result<Vec<JointRow>, Error> {
        let frame = |body: &Body| body.validate().map(|()| body.frame());
        let frames: Vec<_> = self.bodies.iter().map(frame).collect::<Result<_, _>>()?;
        self.joint_rows(&frames, self.time)
    }

    /// The rows of the joints, when the descriptor holds the same ones and the same bodies.
    fn descriptor_rows(&self, d: &SystemDescriptor) -> Result<Vec<JointRow>, Error> {
        self.check_rigid_items()?;
        let rows = self.current_rows()?;
        if d.variables().len() != self.bodies.len()
            || d.constraints().len() != rows.len()
            || !d.blocks().is_empty()
        {
            return Err(Error::ConstraintFailure);
        }
        for (variable, body) in d.variables().iter().zip(&self.bodies) {
            if variable.is_disabled() != body.fixed
                || !variable.is_diagonal()
                || variable.mass() != mass(body)
            {
                return Err(Error::ConstraintFailure);
            }
        }
        for (own, row) in rows.iter().zip(d.constraints()) {
            if !row.flags.is_active()
                || row.variables != own.bodies
                || row.flags.is_unilateral() != own.unilateral
                || row.flags.compliance() != 0.
                || row.jacobian[0] != own.blocks[0]
                || row.jacobian[1] != own.blocks[1]
            {
                return Err(Error::ConstraintFailure);
            }
        }
        Ok(rows)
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
        self.descriptor_rows(d)?;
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
        self.descriptor_rows(d)?;
        d.set_biases(&vec![0.; d.active_constraints()])
            .map_err(|_| Error::ConstraintFailure)
    }

    /// Add `factor C` to the constraint right-hand side. The clamp holds both signs for a distance joint, also a one-sided
    /// one (ChLinkDistance::ConstraintsBiLoad_C), and only the negative sign for the limit of another joint.
    pub fn constraints_bi_load_c(
        &self,
        d: &mut SystemDescriptor,
        factor: f64,
        clamp: Option<f64>,
    ) -> Result<(), Error> {
        if !factor.is_finite() || clamp.is_some_and(|v| !v.is_finite() || v < 0.) {
            return Err(Error::ConstraintFailure);
        }
        let rows = self.descriptor_rows(d)?;
        let mut biases = d.biases();
        for (bias, row) in biases.iter_mut().zip(rows) {
            let term = factor * row.gap;
            *bias += match clamp {
                Some(cap) if row.unilateral && row.distance.is_none() => term.max(-cap),
                Some(cap) => term.clamp(-cap, cap),
                None => term,
            };
        }
        d.set_biases(&biases).map_err(|_| Error::ConstraintFailure)
    }

    /// Add `factor Ct` to the constraint right-hand side.
    pub fn constraints_bi_load_ct(
        &self,
        d: &mut SystemDescriptor,
        factor: f64,
    ) -> Result<(), Error> {
        if !factor.is_finite() {
            return Err(Error::ConstraintFailure);
        }
        let rows = self.descriptor_rows(d)?;
        let mut biases = d.biases();
        for (bias, row) in biases.iter_mut().zip(rows) {
            *bias += factor * row.rate;
        }
        d.set_biases(&biases).map_err(|_| Error::ConstraintFailure)
    }

    /// Store `factor` times the multipliers of the descriptor as the reactions of the joints. With
    /// [super::super::CompiledQuirks::gathered_multipliers] the forces of the universal, revolute-spherical and
    /// revolute-translational links follow, but not the multipliers of [System::state_gather_reactions].
    pub fn constraints_fetch_reactions(
        &mut self,
        d: &SystemDescriptor,
        factor: f64,
    ) -> Result<(), Error> {
        self.descriptor_rows(d)?;
        if !factor.is_finite() {
            return Err(Error::ConstraintFailure);
        }
        let mut lambda = d.multipliers();
        for value in &mut lambda {
            *value *= factor;
        }
        let kept: Vec<(usize, crate::joints::RowMultipliers)> =
            if self.compiled_quirks.gathered_multipliers {
                let stale = |joint: &Joint| {
                    matches!(
                        joint,
                        Joint::RevoluteSpherical { .. }
                            | Joint::RevoluteTranslational { .. }
                            | Joint::Anchored {
                                rotation: Rotation::Universal { .. }
                                    | Rotation::UniversalMarkers { .. },
                                ..
                            }
                    )
                };
                let ids = (0..self.joints.len()).filter(|&i| stale(&self.joints[i]));
                ids.map(|i| (i, self.multipliers.get(i).cloned().unwrap_or_default()))
                    .collect()
            } else {
                Vec::new()
            };
        self.state_scatter_reactions(&lambda)?;
        for (id, multipliers) in kept {
            self.multipliers[id] = multipliers;
        }
        Ok(())
    }
}
