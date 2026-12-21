//! Compliant gear graph with one ChShaftsClutch using Chrono's direct solver
//! stick/slip decisions. This is distinct from the bounded velocity impulse
//! in [super::advance]. All angles are unwrapped, in radians.
use super::{gear_pair::HhtStep, GearMesh, GearState, Link, Shaft};
use crate::dense::{Cholesky, MAX_DOF};

/// Observations at the last accepted step. Positive torques accelerate a
/// shaft in the positive direction. Work terms are cumulative in joules,
/// integrated over angle using endpoint torques (held external loads).
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct NetworkReport {
    /// Released clutches are also slipping, even at zero relative speed.
    pub slipping: bool,
    /// Relative angle and speed of the clutch's first shaft minus its second.
    pub angle: f64,
    pub speed: f64,
    /// Torque on each clutch shaft, in input order, in N·m.
    pub reactions: [f64; 2],
    /// Total rotational kinetic energy of the shafts.
    pub kinetic: f64,
    pub applied_work: f64,
    /// Trapezoidal estimate of work dissipated in the gear dampers.
    pub damping_loss: f64,
    /// Signed work done by the clutch on the two shafts, normally negative.
    pub clutch_work: f64,
}

#[derive(Clone, Debug)]
struct Mesh {
    link: Link,
    state: GearState,
    multiplier: f64,
}

/// Fixed-step HHT with a dense acceleration solve and a single clutch.
/// Compliant gears can share any shafts or form cycles. Stick holds the
/// relative angle, so small oscillations in speed may persist after capture.
/// A stuck clutch can exceed its limit until two consecutive overloads
/// on the same side, matching ChShaftsClutch::Setup for a linear solver.
#[derive(Clone, Debug)]
pub struct GearNetwork {
    shafts: Vec<Shaft>,
    acceleration: Vec<f64>,
    gears: Vec<Mesh>,
    clutch: [usize; 2],
    capacity: f64,
    alpha: f64,
    report: NetworkReport,
    direction: i8,
    overload: i8,
    lock: Option<f64>,
}

impl GearNetwork {
    /// Zero initial acceleration and mesh deflection. Each gear entry is
    /// (shaft A, shaft B, mesh). Supports 2–256 shafts, up to 4096 meshes,
    /// symmetric clutch capacity (N·m) and HHT alpha in `[-1/3,0]`.
    pub fn new(
        mut shafts: Vec<Shaft>,
        gears: &[(usize, usize, GearMesh)],
        clutch: [usize; 2],
        capacity: f64,
        alpha: f64,
    ) -> Option<Self> {
        let [a, b] = clutch;
        if !(2..=MAX_DOF).contains(&shafts.len())
            || gears.len() > 4096
            || a == b
            || shafts.get(a)?.fixed && shafts.get(b)?.fixed
            || !capacity.is_finite()
            || capacity < 0.
            || !(-1. / 3.0..=0.).contains(&alpha)
        {
            return None;
        }
        for s in &mut shafts {
            if !s.valid() {
                return None;
            }
            if s.fixed {
                s.speed = 0.;
            }
        }
        let angle = shafts.get(a)?.angle - shafts.get(b)?.angle;
        let speed = shafts[a].speed - shafts[b].speed;
        let kinetic = Self::kinetic(&shafts);
        if ![angle, speed, kinetic].into_iter().all(f64::is_finite) {
            return None;
        }
        let gears = gears
            .iter()
            .map(|&(a, b, g)| {
                let link = Link::compliant_gear(a, b, g.ratio, g.stiffness, g.damping, &shafts)?;
                Some(Mesh {
                    link,
                    state: link.compliant_gear_state(&shafts)?,
                    multiplier: 0.,
                })
            })
            .collect::<Option<Vec<_>>>()?;
        Some(Self {
            acceleration: vec![0.; shafts.len()],
            shafts,
            gears,
            clutch,
            capacity,
            alpha,
            report: NetworkReport {
                angle,
                speed,
                kinetic,
                ..Default::default()
            },
            direction: 0,
            overload: 0,
            lock: None,
        })
    }

    fn kinetic(shafts: &[Shaft]) -> f64 {
        shafts
            .iter()
            .map(|s| 0.5 * s.inertia * s.speed * s.speed)
            .sum()
    }
    pub fn shafts(&self) -> &[Shaft] {
        &self.shafts
    }
    pub fn acceleration(&self) -> &[f64] {
        &self.acceleration
    }
    pub fn report(&self) -> NetworkReport {
        self.report
    }

    /// Physical loads followed by ChShaftsGear::GetReaction1/2. The
    /// gathered multiplier is not the spring and damper torque.
    pub fn gear(&self, index: usize) -> Option<(GearState, [f64; 2])> {
        let m = self.gears.get(index)?;
        let Link::CompliantGear { ratio, .. } = m.link else {
            return None;
        };
        Some((m.state, [ratio * m.multiplier, -m.multiplier]))
    }

    // Called once before predicting the end state. The slip direction is
    // latched until relative speed stops or changes sign.
    fn decide(&mut self, limit: f64) {
        let old = self.report;
        let slipping = if limit == 0. || self.direction == 0 {
            self.direction = if old.speed < 0. { -1 } else { 1 };
            limit == 0. || old.speed != 0.
        } else if old.slipping {
            old.speed * f64::from(self.direction) > 0.
        } else {
            let side = if old.reactions[0] > limit {
                1
            } else if old.reactions[0] < -limit {
                -1
            } else {
                0
            };
            let repeated = side != 0 && self.overload == side;
            if repeated {
                self.direction = -side;
            }
            self.overload = side;
            repeated
        };
        if slipping {
            self.overload = 0;
            self.lock = None;
        } else if self.lock.is_none() {
            self.lock = Some(old.angle);
        }
    }

    /// Advance by dt seconds with one torque per shaft and modulation in
    /// `[0,1]`. Invalid commands or a failed solve leave all history intact.
    pub fn step(&mut self, dt: f64, torques: &[f64], modulation: f64) -> Option<NetworkReport> {
        if torques.len() != self.shafts.len() || !(0.0..=1.).contains(&modulation) {
            return None;
        }
        let h = HhtStep::new(dt, self.alpha)?;
        let dx = h.dx;
        if !dx.is_finite() || dx <= 0. {
            return None;
        }
        let mut next = self.clone();
        let limit = modulation * self.capacity;
        next.decide(limit);
        let n = self.shafts.len();
        let mut rhs = torques.to_vec();
        let mut matrix = vec![0.; n * n];
        for (i, s) in next.shafts.iter_mut().enumerate() {
            h.predict(s, torques[i], self.acceleration[i])?;
            matrix[i * n + i] = s.inertia;
            if s.fixed {
                rhs[i] = 0.;
            }
        }
        // Assemble M+(1+alpha)*sum(effective*J'J) and the predicted load.
        let weight = 1. + self.alpha;
        for mesh in &self.gears {
            let Link::CompliantGear {
                a,
                b,
                ratio,
                stiffness,
                damping,
                ..
            } = mesh.link
            else {
                return None;
            };
            let predicted = mesh.link.compliant_gear_state(&next.shafts)?;
            let load = weight * predicted.tooth_torque - self.alpha * mesh.state.tooth_torque;
            let k = weight * h.effective(stiffness, damping)?;
            let row = [(a, ratio), (b, -1.)];
            for (i, u) in row {
                if self.shafts[i].fixed {
                    continue;
                }
                rhs[i] += u * load;
                matrix[i * n + i] += k * u * u;
            }
            if !self.shafts[a].fixed && !self.shafts[b].fixed {
                matrix[a * n + b] -= k * ratio;
                matrix[b * n + a] = matrix[a * n + b];
            }
        }
        let factor = Cholesky::new(&matrix).ok()?;
        let mut acceleration = factor.solve(&rhs).ok()?;
        let [a, b] = self.clutch;
        let mut j = vec![0.; n];
        if !self.shafts[a].fixed {
            j[a] = 1.;
        }
        if !self.shafts[b].fixed {
            j[b] = -1.;
        }
        let response = factor.solve(&j).ok()?;
        let (effort, reaction) = if let Some(angle) = next.lock {
            // Enforce the end-angle equality by a scalar Schur complement.
            // The converged HHT reaction includes the previous multiplier.
            let error = next.shafts[a].angle - next.shafts[b].angle - angle;
            let compliance = response[a] - response[b];
            if !compliance.is_finite() || compliance <= 0. {
                return None;
            }
            let effort = (-error / dx - (acceleration[a] - acceleration[b])) / compliance;
            (
                effort,
                (effort + self.alpha * self.report.reactions[0]) / weight,
            )
        } else {
            let load = -f64::from(next.direction) * limit;
            (load, load)
        };
        let mut work = self.report.applied_work;
        for (i, s) in next.shafts.iter_mut().enumerate() {
            acceleration[i] += effort * response[i];
            h.correct(s, acceleration[i])?;
            work += torques[i] * (s.angle - self.shafts[i].angle);
        }
        let mut loss = self.report.damping_loss;
        for mesh in &mut next.gears {
            let Link::CompliantGear {
                a,
                b,
                ratio,
                stiffness,
                damping,
                ..
            } = mesh.link
            else {
                return None;
            };
            mesh.multiplier -=
                h.effective(stiffness, damping)? * (ratio * acceleration[a] - acceleration[b]);
            if !(ratio * mesh.multiplier).is_finite() {
                return None;
            }
            let state = mesh.link.compliant_gear_state(&next.shafts)?;
            loss += 0.5 * damping * (mesh.state.rate + state.rate) * (state.slip - mesh.state.slip);
            mesh.state = state;
        }
        let angle = next.shafts[a].angle - next.shafts[b].angle;
        let speed = next.shafts[a].speed - next.shafts[b].speed;
        let kinetic = Self::kinetic(&next.shafts);
        let clutch_work = self.report.clutch_work
            + 0.5 * (reaction + self.report.reactions[0]) * (angle - self.report.angle);
        if ![reaction, speed, angle, work, loss, kinetic, clutch_work]
            .into_iter()
            .all(f64::is_finite)
        {
            return None;
        }
        next.report = NetworkReport {
            slipping: next.lock.is_none(),
            angle,
            speed,
            reactions: [reaction, -reaction],
            kinetic,
            applied_work: work,
            damping_loss: loss,
            clutch_work,
        };
        next.acceleration = acceleration;
        *self = next;
        Some(self.report)
    }
}
