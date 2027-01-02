//! Rigid ChIntegrableIIorder solves with optional bilateral distance links.
//! Translational and principal-axis rotational inertia are diagonal. Coupled
//! constraints are solved in one sparse system alongside these mass blocks.
use super::{nonnegative, Error, System};
use crate::{
    joints::{Joint, Mode},
    linear::{CsrMatrix, SparseLu, SparseQr},
    solver::{lumped_acceleration, Constraint},
    timestepper::ConstraintPenalty,
};

/// Factors for the same full-rank KKT equations. Keep the
/// selected method across modified Newton iterations and never fall back.
pub(super) enum CorrectionFactors {
    Lu(SparseLu),
    Qr(SparseQr),
}

impl System {
    /// Reject dependent constraints before the YAML parser commits an
    /// instance. The numerical rank can change later, so each requested
    /// factorization performs the same check at the trial configuration.
    pub(crate) fn check_rigid_qr(&self) -> Result<(), Error> {
        let n = self.active_count() * 6;
        let diagonal = self.mass_diagonal(&vec![0.; n], 1.)?;
        let rows = self.load_constraint_jacobians()?;
        self.factor_correction(diagonal, &rows, [0.; 2], true)
            .map(|_| ())
    }

    /// Unilateral distance limits require projection. Contact and actuator
    /// solves are separate paths. A single shape has no possible body pair.
    pub(super) fn check_rigid_solve(&self, projected: bool) -> Result<(), Error> {
        if !self.joints.iter().all(|joint| {
            matches!(joint, Joint::Distance { mode, .. } | Joint::DistanceAt { mode, .. } if projected || *mode == Mode::Rod)
        }) {
            return Err(Error::ConstraintFailure);
        }
        self.check_rigid_items()
    }

    /// Refuse what is neither a rigid body nor a joint and adds unknowns, stiffness or contacts.
    pub(super) fn check_rigid_items(&self) -> Result<(), Error> {
        if self.stiff_custom_loads()
            || self.has_spring_ode()
            || !self.hydraulics.is_empty()
            || !self.wheels.is_empty()
            || self.scm.is_some()
            || !self.contact_reports.is_empty()
            || self.has_mesh_or_shaft()
            || self
                .bodies
                .iter()
                .filter(|b| {
                    b.radius > 0.
                        || b.cuboid.is_some()
                        || b.capsule.is_some()
                        || b.cylinder.is_some()
                        || b.mesh.is_some()
                        || b.shapes.is_some()
                })
                .nth(1)
                .is_some()
        {
            return Err(Error::ConstraintFailure);
        }
        Ok(())
    }

    /// Whether the system holds a mesh or a shaft: the steps and solves of the rigid bodies alone would leave it behind.
    pub(super) fn has_mesh_or_shaft(&self) -> bool {
        self.mesh_count() != 0 || self.live_shaft_counts() != (0, 0)
    }

    /// Mass-only correction with zero constraint RHS.
    pub fn state_solve_correction(&self, r: &[f64], c_a: f64) -> Result<Vec<f64>, Error> {
        self.state_solve_correction_with_reactions(r, &vec![0.; self.joints.len()], c_a)
            .map(|(dv, _)| dv)
    }

    pub(super) fn mass_diagonal(&self, r: &[f64], c_a: f64) -> Result<Vec<f64>, Error> {
        if r.len() != self.active_count() * 6
            || !c_a.is_finite()
            || c_a <= 0.
            || !r.iter().all(|q| q.is_finite())
        {
            return Err(Error::InvalidBody);
        }
        let mut diagonal = vec![0.; r.len()];
        self.load_lumped_mass_md(&mut diagonal, 0., c_a)?;
        Ok(diagonal)
    }

    /// Solve c_a M dv - J' L = r and J dv = -Qc. Both return vectors are
    /// in active descriptor order. No stiffness or damping Jacobian is used.
    pub fn state_solve_correction_with_reactions(
        &self,
        r: &[f64],
        qc: &[f64],
        c_a: f64,
    ) -> Result<(Vec<f64>, Vec<f64>), Error> {
        self.check_rigid_solve(false)?;
        if qc.len() != self.joints.len() || !qc.iter().all(|q| q.is_finite()) {
            return Err(Error::ConstraintFailure);
        }
        let diagonal = self.mass_diagonal(r, c_a)?;
        if qc.is_empty() {
            return Ok((
                lumped_acceleration(&diagonal, r).map_err(|_| Error::InvalidBody)?,
                vec![],
            ));
        }
        let lu =
            self.factor_correction(diagonal, &self.load_constraint_jacobians()?, [0.; 2], false)?;
        Self::solve_correction(&lu, r, qc)
    }

    /// Factor the correction at the current pose. Elastic bushings contribute
    /// `-c_v R - c_x K` to the scaled mass block because their Jacobians are
    /// stored as the negative derivatives of the generalized force.
    pub(super) fn factor_correction(
        &self,
        diagonal: Vec<f64>,
        rows: &[super::ConstraintRow],
        [c_v, c_x]: [f64; 2],
        use_qr: bool,
    ) -> Result<CorrectionFactors, Error> {
        Self::factor_rigid(
            diagonal,
            rows.iter().map(|row| row.jacobian.iter().copied()),
            use_qr,
            |entries| {
                if !self.bushings.is_empty() && (c_v != 0. || c_x != 0.) {
                    let offsets = self.velocity_offsets();
                    for mount in &self.bushings {
                        let jac = mount.jacobians(&self.bodies).ok_or(Error::InvalidBody)?;
                        // A fixed end has no solver rows, but still owns its six
                        // local rows and columns in the twelve-coordinate block.
                        let active = [mount.a, mount.b].map(|id| offsets[id]);
                        let indices = (0..12).filter_map(|j| active[j / 6].map(|o| (j, o + j % 6)));
                        for (i, row) in indices.clone() {
                            for (j, col) in indices.clone() {
                                let value = -c_v * jac.damping[i][j] - c_x * jac.stiffness[i][j];
                                if value != 0. {
                                    entries.push((row, col, value));
                                }
                            }
                        }
                    }
                }
                Ok(())
            },
        )
    }

    /// Solve the linearized velocity equations with the same descriptor as
    /// the implicit corrections. The right hand side is now [M v_free, -bias]
    /// and the multiplier is an impulse. Fixed bodies have zero inverse mass
    /// and contribute no columns, just as in load_constraint_jacobians.
    /// Bushings replace the diagonal mass block by M + h R + h² K.
    pub(crate) fn solve_linearized_qr(
        inverse: &[f64],
        free: &[f64],
        rows: &mut [Constraint],
        stiffness: Option<&crate::joints::implicit::Stiffness>,
    ) -> Result<Vec<f64>, Error> {
        let mut columns = vec![None; inverse.len()];
        let mut mass = Vec::new();
        let mut momentum = Vec::new();
        for (i, (&inv, &v)) in inverse.iter().zip(free).enumerate() {
            if inv > 0. {
                columns[i] = Some(mass.len());
                mass.push(inv.recip());
                momentum.push(v / inv);
            }
        }
        let jacobians = rows.iter().map(|row| {
            row.jacobian()
                .iter()
                .filter_map(|&(j, value)| columns[j].map(|column| (column, value)))
        });
        let factors = Self::factor_rigid(mass, jacobians, true, |entries| {
            if let Some(loads) = stiffness {
                loads
                    .append_to_descriptor(&columns, &mut momentum, entries)
                    .ok_or(Error::ConstraintFailure)?;
            }
            Ok(())
        })?;
        let bias: Vec<_> = rows.iter().map(|row| row.bias).collect();
        let (velocity, impulses) = Self::solve_correction(&factors, &momentum, &bias)?;
        for (row, impulse) in rows.iter_mut().zip(impulses) {
            row.lambda = impulse;
        }
        Ok(columns
            .into_iter()
            .map(|column| column.map_or(0., |j| velocity[j]))
            .collect())
    }

    fn factor_rigid<R: Iterator<Item = (usize, f64)>>(
        diagonal: Vec<f64>,
        rows: impl ExactSizeIterator<Item = R>,
        use_qr: bool,
        add_bushings: impl FnOnce(&mut Vec<(usize, usize, f64)>) -> Result<(), Error>,
    ) -> Result<CorrectionFactors, Error> {
        let n = diagonal.len();
        let m = rows.len();
        // Bound assembly and sparse fill. More rows than velocities imply
        // a singular multiplier block, so reject before allocating it.
        if m > n || n + m > 32768 {
            return Err(Error::ConstraintFailure);
        }
        let mut entries: Vec<_> = diagonal
            .into_iter()
            .enumerate()
            .map(|(i, m)| (i, i, m))
            .collect();
        add_bushings(&mut entries)?;
        for (i, row) in rows.enumerate() {
            for (j, value) in row {
                entries.extend([(n + i, j, value), (j, n + i, value)]);
            }
        }
        const FILL_LIMIT: usize = 1_000_000;
        if use_qr {
            SparseQr::from_triplets_with_limit(n + m, n + m, entries, FILL_LIMIT)
                .map(CorrectionFactors::Qr)
        } else {
            CsrMatrix::from_triplets(n + m, entries)
                .and_then(|m| m.factor_lu_with_limit(FILL_LIMIT))
                .map(CorrectionFactors::Lu)
        }
        .map_err(|_| Error::ConstraintFailure)
    }

    /// Solve with the factors of [Self::factor_correction]: `Dv` and the multipliers `L` for the residuals `R` and
    /// `Qc`. The symmetric descriptor unknown is `[Dv, -L]`.
    pub(super) fn solve_correction(
        factors: &CorrectionFactors,
        r: &[f64],
        qc: &[f64],
    ) -> Result<(Vec<f64>, Vec<f64>), Error> {
        let n = r.len();
        let mut rhs = r.to_vec();
        rhs.extend(qc.iter().map(|v| -v));
        let mut solution = match factors {
            CorrectionFactors::Lu(lu) => lu.solve(&rhs),
            CorrectionFactors::Qr(qr) => qr.solve(&rhs).map(|fit| fit.x),
        }
        .map_err(|_| Error::ConstraintFailure)?;
        let mut lambda = solution.split_off(n);
        for l in &mut lambda {
            *l = -*l;
        }
        Ok((solution, lambda))
    }

    /// Compute acceleration without storing it. For free bodies the step
    /// size has no effect. See state_solve_a_with_reactions for scatter.
    pub fn state_solve_a(
        &mut self,
        x: &[f64],
        v: &[f64],
        time: f64,
        dt: f64,
        scatter: bool,
    ) -> Result<Vec<f64>, Error> {
        self.state_solve_a_with_reactions(x, v, time, dt, scatter, None)
            .map(|(a, _)| a)
    }

    /// Return acceleration and multipliers. With scatter enabled loads are
    /// evaluated at the supplied state. Otherwise they use the current state.
    /// A nonempty direct solve also restores x,v,time after evaluating bias,
    /// as in ChIntegrableIIorder. Penalties select a lumped mass solve.
    pub fn state_solve_a_with_reactions(
        &mut self,
        x: &[f64],
        v: &[f64],
        time: f64,
        dt: f64,
        scatter: bool,
        penalty: Option<ConstraintPenalty>,
    ) -> Result<(Vec<f64>, Vec<f64>), Error> {
        self.rigid_acceleration((x, v, time), dt, scatter, penalty, false)
    }

    pub(super) fn rigid_acceleration(
        &mut self,
        (x, v, time): (&[f64], &[f64], f64),
        dt: f64,
        scatter: bool,
        penalty: Option<ConstraintPenalty>,
        defer_projection: bool,
    ) -> Result<(Vec<f64>, Vec<f64>), Error> {
        self.check_rigid_solve(defer_projection)?;
        let count = self.active_count();
        if x.len() != 7 * count
            || v.len() != 6 * count
            || !nonnegative(time)
            || !dt.is_finite()
            || penalty.is_some_and(|p| !p.valid())
            || !x.iter().chain(v).all(|q| q.is_finite())
        {
            return Err(Error::InvalidBody);
        }
        let previous_time = self.time;
        let mut rhs = vec![0.; v.len()];
        if !scatter {
            self.load_residual_f(&mut rhs, 1.)?;
        }
        let restore = scatter || (penalty.is_none() && !self.joints.is_empty());
        if restore {
            self.scatter_motion(x, v, time)?;
        }
        let result = (|| {
            if scatter {
                self.load_residual_f(&mut rhs, 1.)?;
            }
            let mut qc = vec![0.; self.joints.len()];
            if defer_projection || penalty.is_some() {
                // Chrono's acceleration penalty uses only Ck, even with Cr set.
                if let Some(p) = penalty.filter(|_| !qc.is_empty()) {
                    self.load_constraint_c(&mut qc, -p.stiffness, None)?;
                    self.load_residual_cql(&mut rhs, &qc, 1.)?;
                }
                let diagonal = self.mass_diagonal(&rhs, 1.)?;
                // ChSolverLumpedPSOR with zero iterations multiplies by
                // inverse masses. The plain lumped solver divides instead.
                let a = if defer_projection {
                    let a: Vec<_> = rhs
                        .iter()
                        .zip(diagonal)
                        .map(|(r, m)| r * m.recip())
                        .collect();
                    if !a.iter().all(|a| a.is_finite()) {
                        return Err(Error::InvalidBody);
                    }
                    a
                } else {
                    lumped_acceleration(&diagonal, &rhs).map_err(|_| Error::InvalidBody)?
                };
                return Ok((a, qc));
            }
            self.distance_bias_at(&mut qc, 1., dt.abs() / 100., false, (x, v, time))?;
            self.state_solve_correction_with_reactions(&rhs, &qc, 1.)
        })();
        // state_scatter leaves the prior bodies in next. The load and matrix
        // evaluations above do not modify this buffer.
        if restore && result.is_err() {
            std::mem::swap(&mut self.bodies, &mut self.next);
            self.time = previous_time;
        }
        result
    }

    /// First-order derivative of `y = [x,v]`. The first half is the input
    /// velocity even when scattering clamps the stored body speeds, or when
    /// the acceleration is evaluated at a previously scattered state.
    pub fn state_solve(
        &mut self,
        y: &[f64],
        time: f64,
        dt: f64,
        scatter: bool,
    ) -> Result<Vec<f64>, Error> {
        let (x, v) = self
            .state_layout()?
            .split(y)
            .map_err(|_| Error::InvalidBody)?;
        let a = self.state_solve_a(x, v, time, dt, scatter)?;
        Ok([v, a.as_slice()].concat())
    }
}
