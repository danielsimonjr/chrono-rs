//! Automatic motion from the partial time derivative of XYZ constraints.
use super::{AnalysisError, LinearError, Mesh, NodeMotion, RheonomicRun, RheonomicSettings, Vec3};
use crate::linear::CsrMatrix;

#[derive(Clone, Debug, PartialEq)]
pub struct AutomaticReport {
    pub position_solves: usize,
    pub velocity_solves: usize,
    pub converged: bool,
    pub positions: Vec<Vec3>,
    pub motion: Vec<NodeMotion>,
    pub reactions: Vec<Vec3>,
}

impl Mesh {
    /// ChStaticNonLinearRheonomicAnalysis automatic speed and acceleration.
    /// Supply Ct for each coincident XYZ node pair, in link order. The
    /// velocity constraint is v_first - v_second = -Ct. Derivatives use
    /// the initial state, even if the equilibrium pose subsequently changes.
    pub fn do_automatic_rheonomic(
        &mut self,
        settings: RheonomicSettings,
        links: &[[usize; 2]],
        ct: &[Vec3],
    ) -> Result<AutomaticReport, AnalysisError> {
        if ct.len() != links.len()
            || !ct.iter().all(|v| v.is_finite())
            || settings.max_iterations == 0
        {
            return Err(LinearError::InvalidInput.into());
        }
        let mut run = RheonomicRun::new(self, settings, links)?;
        if run.report.positions.is_empty() {
            return Err(LinearError::InvalidInput.into());
        }

        // At iteration zero the reference solves for V, then for Vp and
        // Vm at X +/- dt V with the same constraint RHS. No time advance.
        const DT: f64 = 1e-5;
        run.solve_velocity(ct, false)?;
        let mut samples = |dt: f64| -> Result<Vec<Vec3>, AnalysisError> {
            for (node, (&p, rates)) in run
                .trial
                .nodes
                .iter_mut()
                .filter(|n| !n.fixed)
                .zip(run.report.positions.iter().zip(&run.report.motion))
            {
                node.position = p + rates.velocity * dt;
            }
            run.velocity_correction(ct, false)
                .map(|(velocity, _)| velocity)
        };
        let plus = samples(DT)?;
        let minus = samples(-DT)?;
        for (node, &p) in run
            .trial
            .nodes
            .iter_mut()
            .filter(|n| !n.fixed)
            .zip(&run.report.positions)
        {
            node.position = p;
        }
        for ((rates, vp), vm) in run.report.motion.iter_mut().zip(plus).zip(minus) {
            rates.acceleration = (vp - vm) / (2. * DT);
        }
        while !run.complete() {
            run.advance(run.report.motion.clone())?;
        }

        // Chrono always takes the full velocity budget at the final
        // configuration. The last homogeneous solve sets V only, retaining L.
        for _ in 0..settings.max_iterations {
            run.solve_velocity(ct, true)?;
        }
        run.solve_velocity(ct, false)?;
        let report = run.finish(self)?;
        Ok(AutomaticReport {
            position_solves: report.iterations,
            velocity_solves: settings.max_iterations + 4,
            converged: report.converged,
            positions: report.positions,
            motion: report.motion,
            reactions: report.reactions,
        })
    }
}

impl RheonomicRun {
    fn solve_velocity(&mut self, ct: &[Vec3], balance: bool) -> Result<(), AnalysisError> {
        let (velocity, delta) = self.velocity_correction(ct, balance)?;
        for ((node, rates), v) in self
            .trial
            .nodes
            .iter_mut()
            .filter(|n| !n.fixed)
            .zip(&mut self.report.motion)
            .zip(velocity)
        {
            node.velocity = v;
            rates.velocity = v;
        }
        if balance {
            for (r, d) in self.report.reactions.iter_mut().zip(delta) {
                *r -= d;
                if !r.is_finite() {
                    return Err(LinearError::NumericalBreakdown.into());
                }
            }
        }
        Ok(())
    }

    fn velocity_correction(
        &self,
        ct: &[Vec3],
        balance: bool,
    ) -> Result<(Vec<Vec3>, Vec<Vec3>), AnalysisError> {
        let (size, bases) = self.trial.equilibrium_bases();
        let mut residual = vec![0.; size + 3 * self.links.len()];
        let mut entries = Vec::new();
        self.trial
            .assemble_equilibrium(&bases, &mut residual, &mut entries)?;
        self.trial.assemble_ties(
            &bases,
            &self.links,
            &self.report.reactions,
            size,
            &mut residual,
            &mut entries,
        );
        if balance {
            self.trial
                .subtract_inertia(&self.report.motion, &mut residual[..size]);
        } else {
            residual[..size].fill(0.);
        }
        for (row, c) in residual[size..].as_chunks_mut::<3>().0.iter_mut().zip(ct) {
            *row = [-c.x, -c.y, -c.z];
        }
        let dx = CsrMatrix::from_triplets(residual.len(), entries)?
            .factor_lu()?
            .solve(&residual)?;
        let xyz = |data: &[f64]| {
            data.as_chunks::<3>()
                .0
                .iter()
                .map(|&[x, y, z]| Vec3::new(x, y, z))
                .collect()
        };
        Ok((xyz(&dx[..size]), xyz(&dx[size..])))
    }
}
