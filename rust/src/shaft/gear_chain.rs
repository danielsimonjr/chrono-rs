//! Fixed-step HHT integration for shafts joined by compliant gears in series.
use super::{gear_pair::HhtStep, GearState, Link, Shaft};

/// Gear between successive shafts A and B. The elastic and viscous terms
/// are expressed at B. A negative ratio reverses the direction of rotation.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct GearMesh {
    /// Speed B divided by speed A at zero slip.
    pub ratio: f64,
    /// Torsional stiffness in N·m/rad.
    pub stiffness: f64,
    /// Torsional damping in N·m·s/rad.
    pub damping: f64,
}

/// A serial train of two or more shafts, one mesh per adjacent pair.
/// The HHT solve includes both tooth loads on each intermediate shaft.
/// For branches, clutches and rigid gears see the velocity solver [super::advance].
#[derive(Clone, Debug)]
pub struct GearChain {
    shafts: Vec<Shaft>,
    links: Vec<Link>,
    alpha: f64,
    acceleration: Vec<f64>,
    multipliers: Vec<f64>,
    states: Vec<GearState>,
}

impl GearChain {
    /// Start with zero elastic deflection at the supplied shaft angles.
    /// Choose HHT alpha in `[-1/3, 0]`. Chrono defaults to −0.2.
    pub fn new(mut shafts: Vec<Shaft>, gears: &[GearMesh], alpha: f64) -> Option<Self> {
        if shafts.len() < 2
            || gears.len() != shafts.len() - 1
            || !(-1. / 3.0..=0.).contains(&alpha)
            || shafts.iter().all(|s| s.fixed)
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
        let mut links = Vec::with_capacity(gears.len());
        let mut states = Vec::with_capacity(gears.len());
        for (i, g) in gears.iter().enumerate() {
            let link = Link::compliant_gear(i, i + 1, g.ratio, g.stiffness, g.damping, &shafts)?;
            states.push(link.compliant_gear_state(&shafts)?);
            links.push(link);
        }
        Some(Self {
            acceleration: vec![0.; shafts.len()],
            multipliers: vec![0.; gears.len()],
            shafts,
            links,
            alpha,
            states,
        })
    }

    /// Seed accelerations and Chrono's gathered multipliers after a rigid preload.
    /// The multipliers affect the reported reactions, not the physical tooth loads.
    pub fn with_history(mut self, acceleration: &[f64], multipliers: &[f64]) -> Option<Self> {
        if acceleration.len() != self.shafts.len()
            || multipliers.len() != self.links.len()
            || self
                .shafts
                .iter()
                .zip(acceleration)
                .any(|(s, &a)| !a.is_finite() || s.fixed && a != 0.)
        {
            return None;
        }
        self.acceleration.copy_from_slice(acceleration);
        self.multipliers.copy_from_slice(multipliers);
        for i in 0..multipliers.len() {
            self.reactions(i)?;
        }
        Some(self)
    }

    pub fn shafts(&self) -> &[Shaft] {
        &self.shafts
    }
    pub fn acceleration(&self) -> &[f64] {
        &self.acceleration
    }
    pub fn states(&self) -> &[GearState] {
        &self.states
    }
    pub fn multipliers(&self) -> &[f64] {
        &self.multipliers
    }

    /// ChShaftsGear::GetReaction1/2 at a zero-based gear index.
    /// Use [Self::states] for gear tooth forces, elastic energy and loss power.
    pub fn reactions(&self, i: usize) -> Option<[f64; 2]> {
        let Link::CompliantGear { ratio, .. } = self.links.get(i)? else {
            return None;
        };
        let m = self.multipliers[i];
        let a = ratio * m;
        (a.is_finite() && m.is_finite()).then_some([a, -m])
    }

    /// Constant external torques in N·m, one per shaft. Invalid input or
    /// arithmetic overflow leaves both the physical and solver states intact.
    pub fn step(&mut self, dt: f64, torques: &[f64]) -> Option<()> {
        let h = HhtStep::new(dt, self.alpha)?;
        if torques.len() != self.shafts.len() {
            return None;
        }
        let mut shafts = self.shafts.clone();
        let mut rhs = torques.to_vec();
        for (i, s) in shafts.iter_mut().enumerate() {
            h.predict(s, torques[i], self.acceleration[i])?;
        }

        // Each row J=[ratio,-1] adds (1+alpha)*effective*JᵀJ to the
        // diagonal inertia matrix. Assemble the shared RHS before eliminating.
        let weight = 1. + self.alpha;
        let mut terms = Vec::with_capacity(self.links.len());
        for (i, &link) in self.links.iter().enumerate() {
            let Link::CompliantGear {
                ratio,
                stiffness,
                damping,
                ..
            } = link
            else {
                return None;
            };
            let predicted = link.compliant_gear_state(&shafts)?;
            let load = weight * predicted.tooth_torque - self.alpha * self.states[i].tooth_torque;
            rhs[i] += ratio * load;
            rhs[i + 1] -= load;
            terms.push((ratio, h.effective(stiffness, damping)?));
        }
        if !rhs.iter().all(|v| v.is_finite()) {
            return None;
        }

        // Tridiagonal elimination. The positive Schur contribution to
        // shaft B is k*m/(m+r²k), avoiding cancellation on stiff teeth.
        let mut carry = 0.;
        let mut factors = Vec::with_capacity(terms.len());
        for (i, &(r, effective)) in terms.iter().enumerate() {
            let k = weight * effective;
            if shafts[i].fixed {
                rhs[i] = 0.;
                carry = k;
                factors.push(0.);
                continue;
            }
            let m = shafts[i].inertia + carry;
            let pivot = m + r * (r * k);
            if !pivot.is_finite() {
                return None;
            }
            let factor = r * k / pivot;
            rhs[i + 1] += factor * rhs[i];
            rhs[i] /= pivot;
            carry = k * (m / pivot);
            factors.push(factor);
        }
        let last = shafts.last()?;
        let denom = last.inertia + carry;
        if !denom.is_finite() {
            return None;
        }
        let a = rhs.last_mut()?;
        *a = if last.fixed { 0. } else { *a / denom };
        for (i, &factor) in factors.iter().enumerate().rev() {
            rhs[i] += factor * rhs[i + 1];
        }
        for (s, &a) in shafts.iter_mut().zip(&rhs) {
            h.correct(s, a)?;
        }

        let mut multipliers = self.multipliers.clone();
        let mut states = Vec::with_capacity(terms.len());
        for (i, (r, effective)) in terms.into_iter().enumerate() {
            multipliers[i] -= effective * (r * rhs[i] - rhs[i + 1]);
            if !(r * multipliers[i]).is_finite() {
                return None;
            }
            states.push(self.links[i].compliant_gear_state(&shafts)?);
        }
        self.multipliers = multipliers;
        self.states = states;
        self.shafts = shafts;
        self.acceleration = rhs;
        Some(())
    }
}
