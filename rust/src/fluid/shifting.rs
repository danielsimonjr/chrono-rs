//! Particle transport corrections from ShiftingAccumulateNeighborContrib
//! and Calc_Shifting_D in SphForceWCSPH.cu.
use super::{Error, Fluid, Vec3};

/// Optional particle redistribution. Both models change the velocity
/// used to move particles, leaving physical velocity and momentum alone.
/// The nominal initial spacing is in metres. It need not equal the
/// smoothing length or the cube root of mass divided by rest density.
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum Shifting {
    /// Particle shifting based on fictitious spheres. Chrono's default
    /// dimensionless push and pull coefficients are 3 and 1.
    Ppst { spacing: f64, push: f64, pull: f64 },
    /// Concentration-gradient shifting with a linear free-surface taper.
    /// The coefficient defaults to 1 in Chrono. Position divergence at or
    /// below the lower threshold (2) suppresses shifting. At or above the
    /// upper threshold (2.9) the full correction applies.
    Diffusion {
        spacing: f64,
        coefficient: f64,
        lower: f64,
        upper: f64,
    },
}

impl Fluid {
    /// Configure redistribution independently of [Self::set_stabilization].
    /// Pass `None` to disable it. Coefficients and thresholds must be finite
    /// and nonnegative, spacing positive and the upper threshold strictly
    /// above the lower one. A rejected setting leaves the old one intact.
    pub fn set_shifting(&mut self, method: Option<Shifting>) -> bool {
        let nonnegative = |x: f64| x.is_finite() && x >= 0.;
        let valid = match method {
            None => true,
            Some(Shifting::Ppst {
                spacing,
                push,
                pull,
            }) => {
                spacing > 0.
                    && (1.25 * (1.241 * spacing)).is_finite()
                    && nonnegative(push)
                    && nonnegative(pull)
            }
            Some(Shifting::Diffusion {
                spacing,
                coefficient,
                lower,
                upper,
            }) => {
                let volume = spacing.powi(3);
                volume > 0.
                    && volume.is_finite()
                    && nonnegative(coefficient)
                    && nonnegative(lower)
                    && upper.is_finite()
                    && upper > lower
            }
        };
        if valid {
            self.model.shifting = method;
        }
        valid
    }
}

/// Raw sums are kept until the Courant and acceleration limits are known.
/// PPST limits the displacement using the accepted full step, including
/// when calculating a half-step predictor.
#[derive(Clone, Copy, Default, Debug)]
pub(super) struct ShiftSum {
    sum: Vec3,
    divergence: f64,
    speed: f64,
    pub(super) xsph: Vec3,
}

impl ShiftSum {
    pub(super) fn new(speed: f64) -> Self {
        Self {
            speed,
            ..Self::default()
        }
    }

    pub(super) fn accumulate(
        &mut self,
        method: Shifting,
        mass: f64,
        r: Vec3,
        grad: Vec3,
        density: f64,
        wall: bool,
    ) {
        match method {
            Shifting::Ppst {
                spacing,
                push,
                pull,
            } => {
                if wall {
                    return;
                }
                let diameter = 1.241 * spacing;
                let d = r.norm_squared().sqrt();
                if d > 0. && d < 1.25 * diameter {
                    let overlap = (diameter - d) / diameter;
                    let beta = if overlap > 0. { push } else { pull };
                    // The CUDA constants are single-precision literals
                    // even when Chrono is compiled with double precision.
                    self.sum += (beta * overlap.max(-0.1_f32 as f64)) * (r / d);
                }
            }
            Shifting::Diffusion { spacing, .. } => {
                // Adami ghosts contribute to both sums. CfdCalcRHS_D uses
                // nominal volume for divergence and current volume in the
                // concentration gradient.
                self.divergence -= spacing.powi(3) * r.dot(grad);
                self.sum += (mass / density) * grad;
            }
        }
    }

    pub(super) fn velocity(self, method: Shifting, h: f64, dt: f64) -> Result<Vec3, Error> {
        if !self.sum.is_finite() || !self.divergence.is_finite() || !self.speed.is_finite() {
            return Err(Error::InvalidState);
        }
        let shift = match method {
            Shifting::Ppst { .. } => {
                let travel = self.speed * dt;
                let displacement = travel * self.sum;
                let cap = 0.05_f32 as f64 * travel;
                let length = displacement.norm();
                if length > cap {
                    displacement * (cap / (length + 1e-9_f32 as f64)) / dt
                } else {
                    displacement / dt
                }
            }
            Shifting::Diffusion {
                coefficient,
                lower,
                upper,
                ..
            } => {
                let ramp = ((self.divergence - lower) / (upper - lower)).clamp(0., 1.);
                -coefficient * h * self.sum * self.speed * ramp
            }
        };
        if shift.is_finite() {
            Ok(shift)
        } else {
            Err(Error::InvalidState)
        }
    }
}
