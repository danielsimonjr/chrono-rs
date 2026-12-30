//! TDPF adapter for the shared implicit Euler and HHT steppers. StateLayout
//! composes each quaternion increment separately in the Newmark predictor.
use super::{
    constraints, solve_saddle, BodyForce, FloatingAssembly, FloatingBody, FloatingSystem, Quat,
    Vec3,
};
use crate::joints::implicit::{Block, CableCorrection};
use crate::linear::LinearError;
use crate::timestepper::{
    Correction, ImplicitControls, Integrable, StateLayout, Timestepper, TimestepperKind,
};

#[derive(Clone, Debug, Default)]
pub(super) struct History {
    acceleration: Vec<f64>,
    reactions: Vec<f64>,
    adaptive: Option<(f64, usize)>,
}

struct Tangent {
    cables: Option<CableCorrection>,
    matrix: Vec<f64>,
    rows: Vec<Vec<f64>>,
}

struct Trial {
    cables: Option<Block>,
    bodies: Vec<FloatingBody>,
    assembly: Option<Box<FloatingAssembly>>,
    mass: Vec<f64>,
    force: Vec<f64>,
    rows: Vec<Vec<f64>>,
    negative_gaps: Vec<f64>,
}

struct RigidStep<'a> {
    source: &'a FloatingSystem,
    loads: &'a [BodyForce],
    cable_x: Vec<f64>,
    cable_v: Vec<f64>,
    layout: StateLayout,
    tangent: Option<Tangent>,
    constraints: usize,
    lock_rows: Vec<bool>,
    lock_mask: Vec<Vec<f64>>,
    trial: Option<Trial>,
}

impl FloatingSystem {
    pub(crate) fn enable_hht(&mut self) {
        self.hht = Some(History::default());
    }

    pub(super) fn step_implicit(
        &mut self,
        h: f64,
        loads: &[BodyForce],
        controls: ImplicitControls,
    ) -> Option<()> {
        let (mut rows, mut gaps) = constraints::rows(&self.links, &self.bodies, 1., f64::INFINITY)?;
        let link_rows = rows.len();
        let mut lock_rows = Vec::with_capacity(link_rows);
        for link in &self.links {
            let (lock, count) = match link {
                constraints::Compiled::Lock { mask, .. } => {
                    (true, mask.iter().filter(|&&enabled| enabled).count())
                }
                constraints::Compiled::Universal { link, .. } => {
                    (false, link.num_constraints_bilateral())
                }
                constraints::Compiled::Spring { .. } => continue,
            };
            lock_rows.extend(std::iter::repeat_n(lock, count));
        }
        if lock_rows.len() != link_rows {
            return None;
        }
        if let Some(state) = self.assembly.as_deref() {
            state
                .clone()
                .projection_rows(6 * self.bodies.len(), &mut rows, &mut gaps)?;
        }
        let n = 6 * self.bodies.len();
        let aux = self
            .assembly
            .as_deref()
            .map_or(0, FloatingAssembly::speed_count);
        let rigid_rows = rows.len();
        let (cable_x, cable_v) =
            if let Some(state) = self.assembly.as_deref().filter(|a| a.has_cables()) {
                let (x, v) = state.cable_state()?;
                state.clone().cable_trial(&x, &v, &mut rows, &mut gaps)?;
                (x, v)
            } else {
                (Vec::new(), Vec::new())
            };
        // ChLinkNodeFrame updates its gap at every trial but reads Cq
        // from the last LoadConstraintJacobians call. Keep the rod and
        // motor rows between the kinematic links and the cable rows live.
        if !cable_v.is_empty() {
            lock_rows.resize(rigid_rows, false);
            lock_rows.resize(rows.len(), true);
        }
        let size = cable_v.len();
        let layout =
            StateLayout::new(n + size + aux, &(0..n).step_by(6).collect::<Vec<_>>()).ok()?;
        let mut step = RigidStep {
            cable_x,
            cable_v,
            layout,
            tangent: None,
            source: self,
            loads,
            constraints: rows.len(),
            lock_rows,
            lock_mask: Vec::new(),
            trial: None,
        };
        let kind = if self.hht.is_some() {
            // PrepareStep needs the accepted mechanical loads and lock rows
            // before the first trial. The exchanged SEA wrench is already fixed.
            let (mut x, mut v) = (
                vec![0.; step.num_positions()],
                vec![0.; step.num_velocities()],
            );
            step.state_gather(&mut x, &mut v);
            step.trial = Some(step.evaluate(&x, &v, self.time)?);
            TimestepperKind::Hht { alpha: -0.2 }
        } else {
            TimestepperKind::EulerImplicit
        };
        let mut method = Timestepper::new(kind, step).ok()?;
        if let Some((dt, successes)) = self.hht.as_ref().and_then(|a| a.adaptive) {
            method.set_internal_state(dt, successes).ok()?;
        }
        method.set_controls(controls).ok()?;
        method.advance(h).ok()?;
        let mut lambda = method.lagrange_multipliers().to_vec();
        let history = self.hht.as_ref().map(|_| History {
            acceleration: method.state_acc().to_vec(),
            reactions: lambda.clone(),
            adaptive: Some(method.internal_state()),
        });
        let acc = method.state_acc().get(n..n + size)?.to_vec();
        let Trial {
            bodies,
            mut assembly,
            ..
        } = method.into_integrable().trial?;
        // Reactions, angle history and controller state belong only to the
        // accepted step. Even reaction recovery may reject the final state.
        if let Some(state) = &mut assembly {
            state.finish_trial(&lambda[..rigid_rows])?;
            if state.has_cables() {
                state.finish_cables(&acc, &lambda[rigid_rows..])?;
            }
        }
        lambda.truncate(link_rows);
        self.multipliers = lambda;
        self.hht = history;
        self.assembly = assembly;
        self.bodies = bodies;
        Some(())
    }
}

impl RigidStep<'_> {
    fn evaluate(&self, x: &[f64], v: &[f64], time: f64) -> Option<Trial> {
        let s = self.source;
        let mut bodies = s.bodies.clone();
        for (i, b) in bodies.iter_mut().enumerate() {
            if s.fixed.contains(&i) {
                continue;
            }
            let j = 6 * i;
            let k = 7 * i;
            b.position = Vec3::new(x[k], x[k + 1], x[k + 2]);
            b.rotation = Quat::new(x[k + 3], x[k + 4], x[k + 5], x[k + 6]);
            b.velocity = Vec3::new(v[j], v[j + 1], v[j + 2]);
            b.angular_velocity = Vec3::new(v[j + 3], v[j + 4], v[j + 5]);
            if !b.position.is_finite() || !b.rotation.is_finite() {
                return None;
            }
        }
        let mut poses = s.wet_poses(&bodies);
        for &i in &s.fixed {
            poses[i].angular_velocity = Vec3::ZERO;
        }
        let mut mass = s.mass_matrix_at(&poses);
        let (mut force, mut applied) = s.forces(&bodies, &poses, self.loads, time, 1.)?;
        let (mut rows, mut negative_gaps) =
            constraints::rows(&s.links, &bodies, 1., f64::INFINITY)?;
        let mut assembly = s.assembly.clone();
        let mut cables = None;
        let mut speeds = Vec::new();
        let n = 6 * bodies.len();
        if let Some(state) = &mut assembly {
            let end = n + self.cable_v.len();
            speeds = state.scatter_implicit(&bodies, time - s.time, &v[end..])?;
            state.apply_forces(&mut applied)?;
            state.append_rows(n, None, &mut rows, &mut negative_gaps)?;
            if state.has_cables() {
                let start = 7 * bodies.len();
                cables = Some(state.cable_trial(
                    &x[start..start + self.cable_x.len()],
                    &v[n..end],
                    &mut rows,
                    &mut negative_gaps,
                )?);
            }
        }
        if rows.len() != self.constraints {
            return None;
        }
        for (f, extra) in force.iter_mut().zip(applied) {
            *f += extra;
        }
        s.hold_fixed(&mut mass, &mut force, &mut rows);
        if let Some(block) = &cables {
            force.extend_from_slice(&block.rhs);
        }
        force.extend(speeds);
        if !force
            .iter()
            .chain(&mass)
            .chain(&negative_gaps)
            .all(|x| x.is_finite())
        {
            return None;
        }
        Some(Trial {
            cables,
            bodies,
            assembly,
            mass,
            force,
            rows,
            negative_gaps,
        })
    }
}

impl Integrable for RigidStep<'_> {
    fn num_positions(&self) -> usize {
        self.layout.position_size()
    }
    fn num_velocities(&self) -> usize {
        self.layout.velocity_size()
    }
    fn num_constraints(&self) -> usize {
        self.constraints
    }

    fn state_gather(&self, x: &mut [f64], v: &mut [f64]) -> f64 {
        x.fill(0.);
        v.fill(0.);
        for (i, b) in self.source.bodies.iter().enumerate() {
            let (p, q) = (b.position, b.rotation);
            x[7 * i..7 * i + 7].copy_from_slice(&[p.x, p.y, p.z, q.w, q.x, q.y, q.z]);
            if !self.source.fixed.contains(&i) {
                let u = b.velocity;
                let w = b.angular_velocity;
                v[6 * i..6 * i + 6].copy_from_slice(&[u.x, u.y, u.z, w.x, w.y, w.z]);
            }
        }
        let nx = 7 * self.source.bodies.len();
        let nv = 6 * self.source.bodies.len();
        x[nx..nx + self.cable_x.len()].copy_from_slice(&self.cable_x);
        v[nv..nv + self.cable_v.len()].copy_from_slice(&self.cable_v);
        self.source.time
    }
    fn state_scatter(&mut self, x: &[f64], v: &[f64], time: f64, _full: bool) {
        self.trial = self.evaluate(x, v, time);
    }
    fn state_increment_x(&self, next: &mut [f64], x: &[f64], dx: &[f64]) {
        match self.layout.increment(x, dx) {
            Ok(y) => next.copy_from_slice(&y),
            Err(_) => next.fill(f64::NAN),
        }
    }

    fn state_gather_acceleration(&self, a: &mut [f64]) {
        a.fill(0.);
        if let Some(h) = &self.source.hht {
            if a.len() == h.acceleration.len() {
                a.copy_from_slice(&h.acceleration);
            }
        }
    }
    fn state_scatter_acceleration(&mut self, _a: &[f64]) {}
    fn state_gather_reactions(&self, l: &mut [f64]) {
        l.fill(0.);
        if let Some(h) = &self.source.hht {
            if l.len() == h.reactions.len() {
                l.copy_from_slice(&h.reactions);
            }
        }
    }
    fn load_constraint_jacobians(&mut self) {
        if let Some(t) = &self.trial {
            self.lock_mask = t.rows[..self.lock_rows.len()].to_vec();
        }
    }

    fn load_residual_f(&self, r: &mut [f64], c: f64) {
        let Some(t) = &self.trial else {
            // A rejected trial cannot satisfy the convergence test.
            r.fill(f64::INFINITY);
            return;
        };
        for (out, f) in r.iter_mut().zip(&t.force) {
            *out += c * f;
        }
    }
    fn load_residual_mv(&self, r: &mut [f64], w: &[f64], c: f64) {
        if let Some(t) = &self.trial {
            let n = 6 * t.bodies.len();
            for (out, row) in r[..n].iter_mut().zip(t.mass.chunks_exact(n)) {
                *out += c * row.iter().zip(w).map(|(m, x)| m * x).sum::<f64>();
            }
            let end = n + self.cable_v.len();
            if let Some(block) = &t.cables {
                let mut product = vec![0.; end - n];
                for (i, (start, matrix)) in block.matrices.iter().enumerate() {
                    let upto = block.matrices.get(i + 1).map_or(product.len(), |p| p.0);
                    matrix.multiply(&w[n + start..n + upto], &mut product[*start..upto]);
                }
                for (out, x) in r[n..end].iter_mut().zip(product) {
                    *out += c * x;
                }
            }
            for (out, x) in r[end..].iter_mut().zip(&w[end..]) {
                *out += c * x;
            }
        }
    }
    fn load_residual_cql(&self, r: &mut [f64], l: &[f64], c: f64) {
        if let Some(t) = &self.trial {
            // ChLinkLock and ChLinkNodeFrame read the rows from the last
            // correction. ChLinkUniversal::Update writes directly into the
            // constraints, so universal rows follow each scatter like rods
            // and motors, even between modified Newton corrections.
            for (i, (row, l)) in t.rows.iter().zip(l).enumerate() {
                let row = if i < self.lock_mask.len() && self.lock_rows[i] {
                    &self.lock_mask[i]
                } else {
                    row
                };
                for (out, k) in r.iter_mut().zip(row) {
                    *out += c * k * l;
                }
            }
        }
    }
    fn load_constraint_c(&self, qc: &mut [f64], c: f64, _cv: f64, _clamp: Option<f64>) {
        if let Some(t) = &self.trial {
            for (out, gap) in qc.iter_mut().zip(&t.negative_gaps) {
                *out -= c * gap;
            }
        }
    }
    fn state_solve_correction(
        &mut self,
        system: Correction,
        dv: &mut [f64],
        l: &mut [f64],
    ) -> Result<(), LinearError> {
        let err = LinearError::NumericalBreakdown;
        let t = self.trial.as_mut().ok_or(err)?;
        let n = 6 * t.bodies.len();
        let [cm, cv, cx] = system.factors;
        // Modified Newton reuses the correction matrix and its constraint
        // rows, while the residual always uses the current physical mass.
        if system.setup || self.tangent.is_none() {
            self.lock_mask = t.rows[..self.lock_rows.len()].to_vec();
            let mut matrix = t.mass.iter().map(|x| x * cm).collect::<Vec<_>>();
            if let Some(state) = &t.assembly {
                state
                    .add_bushing_blocks([-cv, -cx], n, &mut matrix)
                    .ok_or(err)?;
            }
            let cables = if let Some(block) = &mut t.cables {
                t.assembly
                    .as_deref()
                    .ok_or(err)?
                    .cable_tangent(block, [-cx, -cv, cm])
                    .ok_or(err)?;
                Some(CableCorrection::new(&matrix, n, block, &t.rows).ok_or(err)?)
            } else {
                None
            };
            self.tangent = Some(Tangent {
                cables,
                matrix,
                rows: t.rows.clone(),
            });
        }
        let tangent = self.tangent.as_ref().ok_or(err)?;
        let end = n + self.cable_v.len();
        let (du, impulse) = if let Some(cables) = &tangent.cables {
            let mut result = cables
                .solve(&system.residual[..end], system.constraints)
                .ok_or(err)?;
            let impulse = result.split_off(end);
            (result, impulse)
        } else {
            let target = system.constraints.iter().map(|x| -x).collect::<Vec<_>>();
            solve_saddle(
                &tangent.matrix,
                &system.residual[..n],
                &tangent.rows,
                &target,
            )
            .ok_or(err)?
        };
        dv[..end].copy_from_slice(&du);
        for (out, rhs) in dv[end..].iter_mut().zip(&system.residual[end..]) {
            *out = rhs / cm;
        }
        for (out, x) in l.iter_mut().zip(impulse) {
            *out = -x;
        }
        Ok(())
    }
}
