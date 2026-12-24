//! A system given by data: masses with springs, dampers and sinusoidal loads, and constraints on positions or velocities.
use super::integrable::{Correction, Integrable};
use crate::linear::{CsrMatrix, LinearError, SparseLu};

/// Spring and damper between two coordinates, or a coordinate and the ground. With `d` the difference of the positions, the
/// force on the first one is `-(k d + cubic d³ + c ḋ)`.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct NetworkLink {
    pub first: usize,
    pub second: Option<usize>,
    pub stiffness: f64,
    pub cubic: f64,
    pub damping: f64,
}

/// Force `constant + amplitude sin(ω t)` on a coordinate.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct NetworkLoad {
    pub coordinate: usize,
    pub constant: f64,
    pub amplitude: f64,
    pub angular_frequency: f64,
}

/// Constraint of a [Network].
#[derive(Clone, Debug, PartialEq)]
pub enum NetworkConstraint {
    /// `Σ a x = offset + rate t`.
    Position {
        terms: Vec<(usize, f64)>,
        offset: f64,
        rate: f64,
    },
    /// `(Σ x² - length²) / (2 length) = 0`: a point on a circle or a sphere about the origin.
    Distance {
        coordinates: Vec<usize>,
        length: f64,
    },
    /// `Σ a v = speed`: a constraint on the velocities.
    Velocity {
        terms: Vec<(usize, f64)>,
        speed: f64,
    },
}

/// Masses on scalar coordinates with [NetworkLink], [NetworkLoad] and [NetworkConstraint] items, as an [Integrable] with exact
/// tangents. Units are the ones of the caller.
#[derive(Clone, Debug)]
pub struct Network {
    masses: Vec<f64>,
    links: Vec<NetworkLink>,
    loads: Vec<NetworkLoad>,
    constraints: Vec<NetworkConstraint>,
    position: Vec<f64>,
    velocity: Vec<f64>,
    acceleration: Vec<f64>,
    multipliers: Vec<f64>,
    time: f64,
    modified: bool,
    steps: usize,
    factors: Option<SparseLu>,
}

/// Most coordinates plus constraints of a [Network].
pub const MAX_NETWORK: usize = 512;

impl Network {
    /// Refused: a mass that is not positive, an index past the coordinates, a length that is not positive, a value that is not
    /// finite, more than [MAX_NETWORK] coordinates and constraints.
    pub fn new(
        masses: Vec<f64>,
        links: Vec<NetworkLink>,
        loads: Vec<NetworkLoad>,
        constraints: Vec<NetworkConstraint>,
    ) -> Result<Self, LinearError> {
        let n = masses.len();
        let finite = |values: &[f64]| values.iter().all(|v| v.is_finite());
        let terms_ok = |terms: &[(usize, f64)]| terms.iter().all(|&(i, a)| i < n && a.is_finite());
        let valid = n > 0
            && n + constraints.len() <= MAX_NETWORK
            && finite(&masses)
            && masses.iter().all(|&m| m > 0.)
            && links.iter().all(|l| {
                l.first < n
                    && l.second.is_none_or(|j| j < n)
                    && finite(&[l.stiffness, l.cubic, l.damping])
            })
            && loads.iter().all(|l| {
                l.coordinate < n && finite(&[l.constant, l.amplitude, l.angular_frequency])
            })
            && constraints.iter().all(|c| match c {
                NetworkConstraint::Position {
                    terms,
                    offset,
                    rate,
                } => terms_ok(terms) && finite(&[*offset, *rate]),
                NetworkConstraint::Velocity { terms, speed } => {
                    terms_ok(terms) && speed.is_finite()
                }
                NetworkConstraint::Distance {
                    coordinates,
                    length,
                } => coordinates.iter().all(|&i| i < n) && length.is_finite() && *length > 0.,
            });
        if !valid {
            return Err(LinearError::InvalidInput);
        }
        Ok(Self {
            position: vec![0.; n],
            velocity: vec![0.; n],
            acceleration: vec![0.; n],
            multipliers: vec![0.; constraints.len()],
            time: 0.,
            modified: false,
            steps: 0,
            factors: None,
            masses,
            links,
            loads,
            constraints,
        })
    }

    pub fn position(&self) -> &[f64] {
        &self.position
    }
    pub fn velocity(&self) -> &[f64] {
        &self.velocity
    }
    pub fn acceleration(&self) -> &[f64] {
        &self.acceleration
    }
    pub fn multipliers(&self) -> &[f64] {
        &self.multipliers
    }
    pub fn time(&self) -> f64 {
        self.time
    }
    /// Steps completed since the construction.
    pub fn steps(&self) -> usize {
        self.steps
    }
    /// Replace the positions and velocities.
    pub fn set_state(
        &mut self,
        position: &[f64],
        velocity: &[f64],
        time: f64,
    ) -> Result<(), LinearError> {
        let n = self.masses.len();
        let finite = position
            .iter()
            .chain(velocity)
            .chain([&time])
            .all(|v| v.is_finite());
        if position.len() != n || velocity.len() != n || !finite {
            return Err(LinearError::InvalidInput);
        }
        self.position.copy_from_slice(position);
        self.velocity.copy_from_slice(velocity);
        self.time = time;
        Ok(())
    }
    /// Scale all loads, as the callback of an incremental static analysis does.
    pub fn scale_loads(&mut self, factor: f64) {
        for l in &mut self.loads {
            l.constant *= factor;
            l.amplitude *= factor;
        }
    }
    /// Report a change of the system to the next step.
    pub fn set_modified(&mut self, modified: bool) {
        self.modified = modified;
    }

    fn row(&self, c: &NetworkConstraint) -> Vec<(usize, f64)> {
        match c {
            NetworkConstraint::Position { terms, .. }
            | NetworkConstraint::Velocity { terms, .. } => terms.clone(),
            NetworkConstraint::Distance {
                coordinates,
                length,
            } => coordinates
                .iter()
                .map(|&i| (i, self.position[i] / length))
                .collect(),
        }
    }
}

impl Integrable for Network {
    fn num_positions(&self) -> usize {
        self.masses.len()
    }
    fn num_velocities(&self) -> usize {
        self.masses.len()
    }
    fn num_constraints(&self) -> usize {
        self.constraints.len()
    }
    fn state_gather(&self, x: &mut [f64], v: &mut [f64]) -> f64 {
        x.copy_from_slice(&self.position);
        v.copy_from_slice(&self.velocity);
        self.time
    }
    fn state_scatter(&mut self, x: &[f64], v: &[f64], time: f64, _full: bool) {
        self.position.copy_from_slice(x);
        self.velocity.copy_from_slice(v);
        self.time = time;
    }
    fn state_gather_acceleration(&self, a: &mut [f64]) {
        a.copy_from_slice(&self.acceleration);
    }
    fn state_scatter_acceleration(&mut self, a: &[f64]) {
        self.acceleration.copy_from_slice(a);
    }
    fn state_gather_reactions(&self, l: &mut [f64]) {
        l.copy_from_slice(&self.multipliers);
    }
    fn state_scatter_reactions(&mut self, l: &[f64]) {
        self.multipliers.copy_from_slice(l);
    }
    fn state_on_end_step(&mut self, _time: f64) {
        self.steps += 1;
        self.modified = false;
    }
    fn state_modified(&self) -> bool {
        self.modified
    }
    fn load_residual_f(&self, r: &mut [f64], c: f64) {
        for l in &self.links {
            let at = |y: &[f64]| y[l.first] - l.second.map_or(0., |j| y[j]);
            let (d, rate) = (at(&self.position), at(&self.velocity));
            let force = -(l.stiffness * d + l.cubic * d * d * d + l.damping * rate);
            r[l.first] += c * force;
            if let Some(j) = l.second {
                r[j] -= c * force;
            }
        }
        for l in &self.loads {
            r[l.coordinate] +=
                c * (l.constant + l.amplitude * (l.angular_frequency * self.time).sin());
        }
    }
    fn load_residual_mv(&self, r: &mut [f64], w: &[f64], c: f64) {
        for ((r, m), w) in r.iter_mut().zip(&self.masses).zip(w) {
            *r += c * m * w;
        }
    }
    fn load_residual_cql(&self, r: &mut [f64], l: &[f64], c: f64) {
        for (constraint, l) in self.constraints.iter().zip(l) {
            for (i, a) in self.row(constraint) {
                r[i] += c * a * l;
            }
        }
    }
    fn load_constraint_c(&self, qc: &mut [f64], c: f64, c_vel: f64, clamp: Option<f64>) {
        for (q, constraint) in qc.iter_mut().zip(&self.constraints) {
            let term = match constraint {
                NetworkConstraint::Position {
                    terms,
                    offset,
                    rate,
                } => {
                    c * (terms
                        .iter()
                        .map(|&(i, a)| a * self.position[i])
                        .sum::<f64>()
                        - offset
                        - rate * self.time)
                }
                NetworkConstraint::Distance {
                    coordinates,
                    length,
                } => {
                    let square: f64 = coordinates
                        .iter()
                        .map(|&i| self.position[i] * self.position[i])
                        .sum();
                    c * ((square - length * length) / (2. * length))
                }
                NetworkConstraint::Velocity { terms, speed } => {
                    c_vel
                        * (terms
                            .iter()
                            .map(|&(i, a)| a * self.velocity[i])
                            .sum::<f64>()
                            - speed)
                }
            };
            *q += clamp.map_or(term, |limit| term.max(-limit).min(limit));
        }
    }
    fn load_constraint_ct(&self, qc: &mut [f64], c: f64, _c_vel: f64) {
        for (q, constraint) in qc.iter_mut().zip(&self.constraints) {
            if let NetworkConstraint::Position { rate, .. } = constraint {
                *q -= c * rate;
            }
        }
    }
    fn load_constraint_cqv(&self, qc: &mut [f64], w: &[f64], c: f64) {
        for (q, constraint) in qc.iter_mut().zip(&self.constraints) {
            *q += c * self
                .row(constraint)
                .iter()
                .map(|&(i, a)| a * w[i])
                .sum::<f64>();
        }
    }
    fn state_solve_correction(
        &mut self,
        system: Correction,
        dv: &mut [f64],
        l: &mut [f64],
    ) -> Result<(), LinearError> {
        let n = self.masses.len();
        let size = n + self.constraints.len();
        if system.setup || self.factors.is_none() {
            let [c_a, c_v, c_x] = system.factors;
            let mut entries: Vec<(usize, usize, f64)> = self
                .masses
                .iter()
                .enumerate()
                .map(|(i, m)| (i, i, c_a * m))
                .collect();
            for link in &self.links {
                let d = self.position[link.first] - link.second.map_or(0., |j| self.position[j]);
                // The derivatives of the force on the first coordinate are -(k + 3 cubic d²) and -c.
                let value = -c_x * (link.stiffness + 3. * link.cubic * d * d) - c_v * link.damping;
                entries.push((link.first, link.first, value));
                if let Some(j) = link.second {
                    entries.extend([
                        (j, j, value),
                        (link.first, j, -value),
                        (j, link.first, -value),
                    ]);
                }
            }
            for (k, constraint) in self.constraints.iter().enumerate() {
                for (i, a) in self.row(constraint) {
                    entries.extend([(n + k, i, a), (i, n + k, a)]);
                }
            }
            self.factors = None;
            self.factors = Some(CsrMatrix::from_triplets(size, entries)?.factor_lu()?);
        }
        let mut rhs = system.residual.to_vec();
        rhs.extend(system.constraints.iter().map(|q| -q));
        let x = self
            .factors
            .as_ref()
            .ok_or(LinearError::InvalidInput)?
            .solve(&rhs)?;
        dv.copy_from_slice(&x[..n]);
        for (l, x) in l.iter_mut().zip(&x[n..]) {
            *l = -x;
        }
        Ok(())
    }
}
