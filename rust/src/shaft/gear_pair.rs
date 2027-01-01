//! Compliant ChShaftsGear observations and fixed-step ChTimestepperHHT
//! for one isolated pair, including the separately gathered constraint multiplier.
use super::{valid_gear, Link, Shaft};

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct GearState {
    /// Excess rotation of B in radians, i.e. the negative of Chrono's
    /// GetConstraintViolation. Positive for positive torque applied to a held pair's B.
    pub slip: f64,
    /// Speed of B minus ratio times speed of A, in rad/s.
    pub rate: f64,
    /// Signed tooth load times the pitch radius of B in N·m.
    pub tooth_torque: f64,
    /// Physical torques applied to A and B by the gear teeth, in N·m.
    pub torques: [f64; 2],
    /// Elastic energy stored in the gear mesh in joules.
    pub energy: f64,
    /// Dissipation by the torsional damper in watts.
    pub loss_power: f64,
}

impl GearState {
    /// ChShaftsGear::GetContactForceTangential, in N. Radius in metres.
    pub fn tangential_force(self, radius_b: f64) -> Option<f64> {
        let force = self.tooth_torque / radius_b;
        (radius_b.is_finite() && radius_b > 0. && force.is_finite()).then_some(force)
    }
}

/// The parameters of ChShaftsElasticGear (`src/chrono/physics/ChShaftsLoads.h`): tooth stiffness and damping along
/// the tangent of the primitive circles, the primitive radius of gear A, the signed ratio `w2 / w1` and the rest phase
/// of shaft A. The C++ constructor comment calls a negative ratio an outer gear (`ChShaftsLoads.h`), but
/// `SetTransmissionRatioFromRadii` gives a positive ratio for an outer pair and a negative one for an inner pair
/// (`ChShaftsLoads.cpp`); [ElasticGear::ratio_from_radii] follows that code.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct ElasticGear {
    /// `SetTeethStiffness`, in N/m.
    pub stiffness: f64,
    /// `SetTeethDamping`, in N·s/m.
    pub damping: f64,
    /// `GetGearRadius1`, the primitive radius of gear A, in m.
    pub radius_a: f64,
    /// `GetTransmissionRatio`, the speed of B over the speed of A at zero compression. The C++ default is -1.
    pub ratio: f64,
    /// `SetRestPhase`, in rad, subtracted from the angle of shaft A only.
    pub rest: f64,
    /// Step and report as the compiled class in a ChSystem with ChTimestepperEulerImplicitLinearized. The timestepper
    /// solves `(M + dt R + dt² K) v = M v0 + dt Q(x0, v0)` without `-dt R v0` (ChTimestepperImplicit.cpp:565-576), so
    /// the damper acts at the start speeds and again at the end speeds; `ChLoadBase::Update` leaves `Q` and
    /// `GetContactForce` at the speed of B plus 1e-8 rad/s, the last evaluation of the numerical Jacobian
    /// (ChLoad.cpp:45-51, :449-457); and `ComputeQ` reads the stored speed of a fixed shaft. False, the default, takes one
    /// Newton iteration of the implicit Euler method (`-dt R v0` included), at the state, with a fixed shaft at rest
    /// for the step; the loads still read its stored speed.
    pub compiled_quirks: bool,
}

impl ElasticGear {
    // GetGearRadius2 and ComputeQ form the inverse first. A finite quotient
    // ra / ratio alone can hide an overflowing reciprocal.
    fn valid_geometry(ra: f64, ratio: f64) -> bool {
        let inverse = ratio.recip();
        let rb = ra * inverse;
        ratio.is_finite() && inverse.is_finite() && rb.is_finite() && rb != 0.
    }

    /// `SetTransmissionRatioFromRadii`: the ratio `|ra / rb|`, negated for an internal gear, with `ra` kept as the
    /// radius of A. Both radii, the ratio and the reciprocal must be finite and nonzero.
    pub fn ratio_from_radii(ra: f64, rb: f64, internal: bool) -> Option<f64> {
        let ratio = (ra / rb).abs();
        Self::valid_geometry(ra, ratio).then_some(if internal { -ratio } else { ratio })
    }

    /// The ChShaftsElasticGear behind a compliant gear of [Link::elastic_gear]: `GetTeethStiffness`, `GetTeethDamping`,
    /// `GetRestPhase` and `GetTransmissionRatio`, with `GetGearRadius1` given, because the link keeps the torsional
    /// coefficients `k (Ra / ratio)²` and `d (Ra / ratio)²` and not the radius. None for another link, a phase on B, or a
    /// radius that is not positive and finite.
    pub fn of_link(link: Link, radius_a: f64) -> Option<Self> {
        let Link::CompliantGear {
            ratio,
            stiffness,
            damping,
            phase_a,
            phase_b,
            compiled_quirks,
            ..
        } = link
        else {
            return None;
        };
        let lever = radius_a / ratio;
        let scale = lever * lever;
        let gear = Self {
            stiffness: stiffness / scale,
            damping: damping / scale,
            radius_a,
            ratio,
            rest: phase_a,
            compiled_quirks,
        };
        (Self::valid_geometry(radius_a, ratio)
            && radius_a > 0.
            && phase_b == 0.
            && gear.stiffness.is_finite()
            && gear.damping.is_finite())
        .then_some(gear)
    }

    /// `GetGearRadius2`: `Ra · |1 / ratio|`, in m.
    pub fn radius_b(self) -> f64 {
        self.radius_a * (1. / self.ratio).abs()
    }

    /// `GetContactForce` in N for the state of the equivalent compliant gear: the tooth torque on B divided by the
    /// signed lever `Ra / ratio`. C++ computes `-k c - d c'` for the compression `c = Ra (θa - rest) - Ra θb / ratio`.
    pub fn contact_force(self, state: GearState) -> Option<f64> {
        let force = state.tooth_torque * self.ratio / self.radius_a;
        force.is_finite().then_some(force)
    }
}

impl Link {
    /// ChShaftsElasticGear between shafts A and B, as the compliant gear with torsional stiffness `k (Ra / ratio)²`
    /// and damping `d (Ra / ratio)²` on the side of B, phase `rest` on A and zero on B. The generalized loads are
    /// those of `ChShaftsElasticGear::ComputeQ`: `ratio · T` on A and `-T` on B for the tooth torque T of
    /// [Link::compliant_gear_state]. The stepping is the backward Euler row of the compliant gear. Rejects a ratio or
    /// radius of zero, unrepresentable geometry, negative or non-finite coefficients, two zero coefficients, and
    /// shaft indices that are equal or out of range.
    pub fn elastic_gear(a: usize, b: usize, gear: ElasticGear, shafts: &[Shaft]) -> Option<Self> {
        let lever = gear.radius_a / gear.ratio;
        let scale = lever * lever;
        let link = Self::CompliantGear {
            a,
            b,
            ratio: gear.ratio,
            stiffness: gear.stiffness * scale,
            damping: gear.damping * scale,
            phase_a: gear.rest,
            phase_b: 0.,
            compiled_quirks: gear.compiled_quirks,
        };
        (ElasticGear::valid_geometry(gear.radius_a, gear.ratio)
            && gear.radius_a > 0.
            && gear.rest.is_finite()
            && gear.damping >= 0.)
            .then_some(())
            .and(link.compliant_gear_state(shafts))
            .map(|_| link)
    }
}

impl Link {
    /// Instantaneous compliant gear loads at the current shaft angles and speeds; a fixed shaft turns at the speed that
    /// it stores, as ChShaft::GetPosDt reads it. With compiled quirks, the loads of the last `ComputeQ` of the compiled
    /// class, at the speed of B plus 1e-8 rad/s.
    pub fn compliant_gear_state(self, shafts: &[Shaft]) -> Option<GearState> {
        let Self::CompliantGear {
            a,
            b,
            ratio,
            stiffness,
            damping,
            phase_a,
            phase_b,
            compiled_quirks,
        } = self
        else {
            return None;
        };
        if a == b || !valid_gear(ratio, stiffness, damping) {
            return None;
        }
        let (first, second) = (shafts.get(a)?, shafts.get(b)?);
        // With compiled quirks: the last ComputeQ of ChLoadBase::Update, at B's speed plus 1e-8.
        let speed = |s: &Shaft| s.speed;
        let offset = if compiled_quirks {
            crate::loads::JACOBIAN_DELTA
        } else {
            0.
        };
        let slip = (second.angle - phase_b) - ratio * (first.angle - phase_a);
        let rate = speed(second) + offset - ratio * speed(first);
        let spring = stiffness * slip;
        let damper = damping * rate;
        let tooth_torque = spring + damper;
        let torques = [ratio * tooth_torque, -tooth_torque];
        let energy = 0.5 * spring * slip;
        let loss_power = damper * rate;
        [slip, rate, tooth_torque, torques[0], energy, loss_power]
            .into_iter()
            .all(f64::is_finite)
            .then_some(GearState {
                slip,
                rate,
                tooth_torque,
                torques,
                energy,
                loss_power,
            })
    }
}

// Both isolated pairs and serial trains use the HHT acceleration form.
pub(super) struct HhtStep {
    dt: f64,
    beta: f64,
    gamma: f64,
    pub(super) dx: f64,
    dv: f64,
}

impl HhtStep {
    pub(super) fn new(dt: f64, alpha: f64) -> Option<Self> {
        if dt <= 0. || !dt.is_finite() {
            return None;
        }
        let gamma = 0.5 - alpha;
        let beta = (1. - alpha).powi(2) * 0.25;
        Some(Self {
            dt,
            gamma,
            beta,
            dx: dt * dt * beta,
            dv: dt * gamma,
        })
    }

    pub(super) fn effective(&self, stiffness: f64, damping: f64) -> Option<f64> {
        let k = stiffness * self.dx + damping * self.dv;
        (k.is_finite() && k > 0.).then_some(k)
    }

    pub(super) fn predict(&self, s: &mut Shaft, torque: f64, a: f64) -> Option<()> {
        s.torque = torque;
        s.angle += self.dt * s.speed;
        s.angle += self.dt * self.dt * (0.5 - self.beta) * a;
        s.speed += self.dt * (1. - self.gamma) * a;
        s.valid().then_some(())
    }

    pub(super) fn correct(&self, s: &mut Shaft, a: f64) -> Option<()> {
        s.angle += self.dx * a;
        s.speed += self.dv * a;
        s.valid().then_some(())
    }
}

/// Two shafts joined by compliant teeth. Uses the HHT acceleration equations
/// with no adaptive step control. See [super::GearChain] for serial trains.
/// The initial shaft angles define zero elastic deflection.
#[derive(Debug, Clone)]
pub struct GearPair {
    shafts: [Shaft; 2],
    link: Link,
    alpha: f64,
    acceleration: [f64; 2],
    multiplier: f64,
    state: GearState,
}

impl GearPair {
    /// Signed ratio B/A, stiffness in N·m/rad and damping in N·m·s/rad.
    /// Choose HHT alpha in `[-1/3,0]`. Chrono defaults to −0.2.
    pub fn new(
        mut shafts: [Shaft; 2],
        ratio: f64,
        stiffness: f64,
        damping: f64,
        alpha: f64,
    ) -> Option<Self> {
        if !(-1.0 / 3.0..=0.0).contains(&alpha) || shafts.iter().all(|s| s.fixed) {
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
        let link = Link::compliant_gear(0, 1, ratio, stiffness, damping, &shafts)?;
        let state = link.compliant_gear_state(&shafts)?;
        Some(Self {
            shafts,
            link,
            alpha,
            acceleration: [0.; 2],
            multiplier: 0.,
            state,
        })
    }

    /// Seed the HHT acceleration and constraint multiplier when switching
    /// from rigid to compliant operation. Both start at zero by default.
    pub fn with_history(mut self, acceleration: [f64; 2], multiplier: f64) -> Option<Self> {
        for (s, a) in self.shafts.iter().zip(acceleration) {
            if !a.is_finite() || (s.fixed && a != 0.) {
                return None;
            }
        }
        self.acceleration = acceleration;
        self.multiplier = multiplier;
        self.reactions()
            .into_iter()
            .all(f64::is_finite)
            .then_some(self)
    }

    pub fn shafts(&self) -> &[Shaft; 2] {
        &self.shafts
    }
    pub fn acceleration(&self) -> [f64; 2] {
        self.acceleration
    }
    pub fn state(&self) -> GearState {
        self.state
    }
    pub fn multiplier(&self) -> f64 {
        self.multiplier
    }

    /// Match GetReaction1 and GetReaction2. For a compliant ChShaftsGear
    /// these use the accumulated solver multiplier. Use `state().torques`
    /// for the physical tooth torques applied to the two shafts.
    pub fn reactions(&self) -> [f64; 2] {
        let Link::CompliantGear { ratio, .. } = self.link else {
            unreachable!()
        };
        [ratio * self.multiplier, -self.multiplier]
    }

    /// Apply constant external torques over one step. As in Chrono a load
    /// reversal before stepping affects both endpoint residuals. Failure
    /// leaves the angles, speeds and solver history untouched.
    pub fn step(&mut self, dt: f64, torques: [f64; 2]) -> Option<()> {
        let step = HhtStep::new(dt, self.alpha)?;
        let Link::CompliantGear {
            ratio,
            stiffness,
            damping,
            ..
        } = self.link
        else {
            return None;
        };
        let weight = 1. + self.alpha;
        let effective = step.effective(stiffness, damping)?;
        let mut shafts = self.shafts;
        for (i, s) in shafts.iter_mut().enumerate() {
            step.predict(s, torques[i], self.acceleration[i])?;
        }
        let predicted = self.link.compliant_gear_state(&shafts)?;
        // The two-by-two matrix is diagonal inertia plus a rank-one
        // correction along J=[ratio,-1]. Eliminate J*a in one scalar solve.
        let [ia, ib] = shafts.map(|s| if s.fixed { 0. } else { 1. / s.inertia });
        let free = ratio * ia * torques[0] - ib * torques[1];
        let inv = ratio * ratio * ia + ib;
        let k = weight * effective;
        let denominator = 1. + k * inv;
        if !denominator.is_finite() {
            return None;
        }
        let torque =
            (weight * predicted.tooth_torque - self.alpha * self.state.tooth_torque - k * free)
                / denominator;
        let acceleration = [
            ia * (torques[0] + ratio * torque),
            ib * (torques[1] - torque),
        ];
        for (s, a) in shafts.iter_mut().zip(acceleration) {
            step.correct(s, a)?;
        }
        // Lnew starts at L. For these linear teeth the sum of all HHT
        // correction multipliers is -effective * J * (a_new - 0).
        let multiplier = self.multiplier - effective * (ratio * acceleration[0] - acceleration[1]);
        if !multiplier.is_finite() || !(ratio * multiplier).is_finite() {
            return None;
        }
        let state = self.link.compliant_gear_state(&shafts)?;
        self.shafts = shafts;
        self.acceleration = acceleration;
        self.multiplier = multiplier;
        self.state = state;
        Some(())
    }
}
