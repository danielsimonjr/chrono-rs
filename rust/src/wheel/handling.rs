//! Parts shared by the ChForceElementTire handling models Pac89, Pac02 and
//! TMsimple: the Dahl bristle, the contact exchange with a mounted wheel and the
//! checkpoint record. The mounted wheel keeps the state in [TMeasyState].
use super::{pac02::Pac02Tire, pac89::Pac89Tire, tmsimple::TMsimpleTire};
use super::{tmeasy, TMeasyState, WheelState};
use crate::{
    archive::{Reader, Writer},
    math::Vec3,
    terrain::DiscContact,
};

/// Bristle stiffness of the Dahl friction model in N/m (`sigma0`).
pub(super) const SIGMA0: f64 = 100_000.;
/// Bristle damping of the Dahl friction model in N s/m (`sigma1`).
pub(super) const SIGMA1: f64 = 5_000.;

/// Integration rule of the bristle ODE `dz/dt = v - sigma0 z |v| / fc`.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(super) enum Rule {
    /// Backward Euler, used by ChPac89Tire.
    BackwardEuler,
    /// Trapezoidal rule, used by ChTMsimpleTire, ChPac02Tire and ChTMeasyTire.
    Trapezoid,
}

/// Dahl friction force and the bristle state after one step of length `dt`.
/// `slip` is the slip velocity pair in m/s and `limit` the Coulomb force in N.
/// A zero step leaves the state unchanged. The force is clipped to the friction
/// circle of radius `limit`, normalized as ChVector2::Normalize does.
/// A nonpositive or nonfinite limit gives None.
pub(super) fn dahl(
    old: [f64; 2],
    slip: [f64; 2],
    limit: f64,
    dt: f64,
    rule: Rule,
) -> Option<([f64; 2], [f64; 2])> {
    if !limit.is_finite() || limit <= 0. {
        return None;
    }
    let mut next = old;
    let mut force = [0.; 2];
    for i in 0..2 {
        let (v, z) = (slip[i], old[i]);
        let rate = v - SIGMA0 * z * v.abs() / limit;
        force[i] = -(SIGMA0 * z + SIGMA1 * rate);
        if dt > 0. {
            next[i] = match rule {
                Rule::BackwardEuler => {
                    (limit * z + limit * dt * v) / (limit + dt * SIGMA0 * v.abs())
                }
                Rule::Trapezoid => {
                    (2. * z * limit + 2. * limit * dt * v - z * dt * SIGMA0 * v.abs())
                        / (2. * limit + dt * SIGMA0 * v.abs())
                }
            };
        }
    }
    let length = (force[0] * force[0] + force[1] * force[1]).sqrt();
    if !length.is_finite() || !next.into_iter().all(f64::is_finite) {
        return None;
    }
    if length > limit {
        let scale = 1. / length;
        force = force.map(|x| x * scale * limit);
    }
    Some((force, next))
}

/// Cycloidal blend of Chrono's ChFunctionSineStep from (x1, 0) to (x2, 1).
pub(super) fn blend(x: f64, x1: f64, x2: f64) -> f64 {
    crate::functions::sine_step(x, x1, 0., x2, 1.)[0]
}

/// ChSignum: -1, 0 or 1.
pub(super) fn signum(x: f64) -> f64 {
    if x > 0. {
        1.
    } else if x < 0. {
        -1.
    } else {
        0.
    }
}

/// Linear interpolation in an increasing table. The value is constant outside
/// the table, as for a ChFunctionInterp without extrapolation.
pub(super) fn interpolate(table: &[[f64; 2]], x: f64) -> f64 {
    crate::shaft::lookup(table, x)
}

/// Least-squares coefficients `[a, b]` of `y = a x + b x²` through the points,
/// by Householder QR as in Eigen's `householderQr` (`pivot` false) and
/// `colPivHouseholderQr` (`pivot` true). Rank-deficient data give None.
pub(super) fn fit_quadratic(points: &[[f64; 2]], pivot: bool) -> Option<[f64; 2]> {
    if points.len() < 2 || points.iter().flatten().any(|v| !v.is_finite()) {
        return None;
    }
    let mut cols = [
        points.iter().map(|p| p[0]).collect::<Vec<_>>(),
        points.iter().map(|p| p[0] * p[0]).collect::<Vec<_>>(),
    ];
    let mut b: Vec<f64> = points.iter().map(|p| p[1]).collect();
    let mut order = [0, 1];
    let norm = |v: &[f64]| v.iter().map(|x| x * x).sum::<f64>();
    if pivot && norm(&cols[1]) > norm(&cols[0]) {
        cols.swap(0, 1);
        order.swap(0, 1);
    }
    for k in 0..2 {
        let x0 = cols[k][k];
        let tail: f64 = cols[k][k + 1..].iter().map(|x| x * x).sum();
        let (beta, tau, essential) = if tail <= f64::MIN_POSITIVE {
            (x0, 0., Vec::new())
        } else {
            let mut beta = (x0 * x0 + tail).sqrt();
            if x0 >= 0. {
                beta = -beta;
            }
            let scale = x0 - beta;
            let essential: Vec<f64> = cols[k][k + 1..].iter().map(|x| x / scale).collect();
            (beta, (beta - x0) / beta, essential)
        };
        let apply = |v: &mut [f64]| {
            if tau != 0. {
                let s = v[k]
                    + essential
                        .iter()
                        .zip(&v[k + 1..])
                        .map(|(e, x)| e * x)
                        .sum::<f64>();
                v[k] -= tau * s;
                for (x, e) in v[k + 1..].iter_mut().zip(&essential) {
                    *x -= tau * e * s;
                }
            }
        };
        for col in &mut cols[k + 1..2] {
            apply(col);
        }
        apply(&mut b);
        cols[k][k] = beta;
    }
    let (r11, r12, r22) = (cols[0][0], cols[1][0], cols[1][1]);
    if r11 == 0. || r22.abs() <= f64::EPSILON * points.len() as f64 * r11.abs() {
        return None;
    }
    let second = b[1] / r22;
    let first = (b[0] - r12 * second) / r11;
    let mut out = [0.; 2];
    out[order[0]] = first;
    out[order[1]] = second;
    out.iter().all(|v| v.is_finite()).then_some(out)
}

/// A table with strictly increasing, finite abscissas and finite ordinates.
pub(super) fn valid_table(table: &[[f64; 2]]) -> bool {
    table.iter().flatten().all(|v| v.is_finite()) && table.windows(2).all(|w| w[0][0] < w[1][0])
}

/// Quantities of a mounted handling tire, in the ISO contact frame.
/// In flight every entry except `effective_radius` is zero.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct HandlingKinematics {
    /// Geometric overlap with the terrain.
    pub in_contact: bool,
    /// True when the overlap produces a vertical load. A rapid unloading can
    /// keep the overlap with a negative damped load, which gives no force.
    pub loaded: bool,
    /// Geometric deflection in metres.
    pub depth: f64,
    /// Effective rolling radius of the model in metres.
    pub effective_radius: f64,
    /// Spin rate about the spindle's local Y axis in rad/s.
    pub omega: f64,
    /// ChTire longitudinal slip, from the radius of the previous step.
    pub longitudinal_slip: f64,
    /// ChTire slip angle in radians.
    pub slip_angle: f64,
    /// Longitudinal slip used by the force law.
    pub internal_slip: f64,
    /// Slip angle used by the force law in radians, with the model's sign.
    pub internal_angle: f64,
    /// ChTire camber angle in radians.
    pub camber: f64,
    /// Longitudinal and lateral force of the pure slip over its peak, 0 to 1
    /// (`ChPac02Tire::GetLongitudinalGripSaturation` and its lateral
    /// counterpart). Zero for the other models.
    pub grip_saturation: [f64; 2],
}

/// Wheel-side inputs of one Synchronize and Advance cycle.
pub(super) struct Inputs {
    pub depth: f64,
    /// Wheel center velocity in the contact frame, in m/s.
    pub velocity: [f64; 3],
    pub omega: f64,
    /// World Z component of the unit axle vector.
    pub axle_z: f64,
    /// ChTire camber angle in the contact frame, in radians.
    pub camber: f64,
    /// Road friction after ChTire's float clamp to 0.1..1.
    pub friction: f64,
    /// Integration interval in seconds.
    pub step: f64,
}

/// Forces and moments are in the contact frame, at the contact point.
pub(super) struct Contact {
    pub force: [f64; 3],
    pub moment: [f64; 3],
    pub next: TMeasyState,
    pub kin: HandlingKinematics,
}

impl Contact {
    /// Contact without load: the bristles and heading stay, the radius advances.
    pub(super) fn unloaded(i: &Inputs, old: &TMeasyState, kin: HandlingKinematics) -> Self {
        Self {
            force: [0.; 3],
            moment: [0.; 3],
            next: TMeasyState {
                radius: kin.effective_radius,
                ..*old
            },
            kin: HandlingKinematics {
                depth: i.depth,
                ..kin
            },
        }
    }
}

/// ChTire slip angle and longitudinal slip, using the radius of the last step.
pub(super) fn reported(i: &Inputs, previous_radius: f64) -> Option<(f64, f64)> {
    let vx = i.velocity[0];
    let slip = tmeasy::reported_slip(vx, i.omega, previous_radius)?;
    let angle = if vx.abs() > 1e-4 {
        (i.velocity[1] / vx.abs()).atan()
    } else {
        0.
    };
    Some((slip, angle))
}

/// One of the three ChForceElementTire handling models.
#[derive(Clone, Debug, PartialEq)]
pub enum HandlingModel {
    TMsimple(Box<TMsimpleTire>),
    Pac89(Box<Pac89Tire>),
    Pac02(Box<Pac02Tire>),
}

impl From<TMsimpleTire> for HandlingModel {
    fn from(tire: TMsimpleTire) -> Self {
        Self::TMsimple(Box::new(tire))
    }
}

impl From<Pac89Tire> for HandlingModel {
    fn from(tire: Pac89Tire) -> Self {
        Self::Pac89(Box::new(tire))
    }
}

impl From<Pac02Tire> for HandlingModel {
    fn from(tire: Pac02Tire) -> Self {
        Self::Pac02(Box::new(tire))
    }
}

impl HandlingModel {
    /// Parse a TMsimpleTire, Pac89Tire or Pac02Tire description by its Template.
    /// A Pac02 description naming a TIR file needs [HandlingModel::from_json_with].
    pub fn from_json(text: &str) -> Option<Self> {
        Self::from_json_with(text, false, |_| None)
    }

    /// As [HandlingModel::from_json]. `tir` maps the TIR file name of a Pac02
    /// description to its text, and `compiled_quirks` selects the Pac02 library as built.
    pub fn from_json_with(
        text: &str,
        compiled_quirks: bool,
        tir: impl FnOnce(&str) -> Option<String>,
    ) -> Option<Self> {
        let template = crate::vehicle_json::Object::parse_tabulated(text)?
            .string("Template")?
            .to_owned();
        match template.as_str() {
            "TMsimpleTire" => TMsimpleTire::from_json(text).map(Self::from),
            "Pac89Tire" => Pac89Tire::from_json(text).map(Self::from),
            "Pac02Tire" => Pac02Tire::from_json_with(text, compiled_quirks, tir).map(Self::from),
            _ => None,
        }
    }

    pub fn valid(&self) -> bool {
        match self {
            Self::TMsimple(t) => t.valid(),
            Self::Pac89(t) => t.valid(),
            Self::Pac02(t) => t.valid(),
        }
    }

    /// Unloaded radius in metres.
    pub fn radius(&self) -> f64 {
        match self {
            Self::TMsimple(t) => t.radius,
            Self::Pac89(t) => t.radius,
            Self::Pac02(t) => t.radius(),
        }
    }

    /// Tire width in metres.
    pub fn width(&self) -> f64 {
        match self {
            Self::TMsimple(t) => t.width,
            Self::Pac89(t) => t.width,
            Self::Pac02(t) => t.width(),
        }
    }

    /// Tire mass in kg and diagonal inertia in kg m², added to the spindle.
    pub fn mass_properties(&self) -> (f64, Vec3) {
        match self {
            Self::TMsimple(t) => (t.mass, t.inertia),
            Self::Pac89(t) => (t.mass, t.inertia),
            Self::Pac02(t) => (t.mass, t.inertia),
        }
    }

    /// Model name as in the JSON Template field.
    pub fn template(&self) -> &'static str {
        match self {
            Self::TMsimple(_) => "TMsimpleTire",
            Self::Pac89(_) => "Pac89Tire",
            Self::Pac02(_) => "Pac02Tire",
        }
    }

    pub(super) fn unloaded_state(&self) -> TMeasyState {
        TMeasyState {
            bristles: [0.; 2],
            radius: self.radius(),
            forward: Vec3::X,
            dpi: 0.,
            lagged: None,
        }
    }

    fn contact(&self, i: &Inputs, old: &TMeasyState) -> Option<Contact> {
        let contact = match self {
            Self::TMsimple(t) => t.contact(i, old),
            Self::Pac89(t) => t.contact(i, old),
            Self::Pac02(t) => t.contact(i, old),
        }?;
        let finite = contact
            .force
            .iter()
            .chain(&contact.moment)
            .all(|v| v.is_finite())
            && contact.next.bristles.into_iter().all(f64::is_finite)
            && contact.next.radius.is_finite()
            && contact.next.dpi.is_finite();
        finite.then_some(contact)
    }

    /// State of a tire that has left the terrain: no bristles, the free radius.
    /// ChTire keeps the heading of the last overlap for its slip report.
    pub(super) fn separated_state(&self, old: &TMeasyState) -> TMeasyState {
        TMeasyState {
            forward: old.forward,
            dpi: match self {
                // ChPac02Tire stores 1 after separation, see Pac02Tire::contact.
                Self::Pac02(t) if t.compiled_quirks => 1.,
                _ => 0.,
            },
            ..self.unloaded_state()
        }
    }

    /// Kinematics at the wheel state, with the preceding step's history.
    pub(super) fn kinematics(
        &self,
        state: &WheelState,
        patch: DiscContact,
        axes: [Vec3; 3],
        old: &TMeasyState,
    ) -> Option<HandlingKinematics> {
        Some(self.exchange(state, patch, axes, old, 0.)?.kin)
    }

    fn exchange(
        &self,
        state: &WheelState,
        patch: DiscContact,
        [forward, lateral, normal]: [Vec3; 3],
        old: &TMeasyState,
        dt: f64,
    ) -> Option<Contact> {
        let axle = state.orientation.rotate(Vec3::Y);
        let inputs = Inputs {
            depth: patch.depth,
            velocity: [
                state.velocity.dot(forward),
                state.velocity.dot(lateral),
                state.velocity.dot(normal),
            ],
            omega: state.omega,
            axle_z: axle.z,
            camber: axle.dot(normal).atan2(axle.dot(lateral)),
            friction: patch.friction.clamp(f64::from(0.1_f32), 1.),
            step: dt,
        };
        let mut contact = self.contact(&inputs, old)?;
        contact.next.forward = forward;
        Some(contact)
    }

    /// Fill the wheel load and return the history after this step.
    /// Wheel-state queries use `dt = 0` and discard the returned history.
    pub(super) fn apply(
        &self,
        state: &mut WheelState,
        patch: DiscContact,
        axes: [Vec3; 3],
        old: &TMeasyState,
        dt: f64,
    ) -> Option<TMeasyState> {
        let contact = self.exchange(state, patch, axes, old, dt)?;
        let [forward, lateral, normal] = axes;
        let [fx, fy, fz] = contact.force;
        let [mx, my, mz] = contact.moment;
        if fz > 0. {
            state.depth = patch.depth;
        }
        state.force = forward * fx + lateral * fy + normal * fz;
        state.moment = forward * mx
            + lateral * my
            + normal * mz
            + (patch.point - state.position).cross(state.force);
        (state.force.is_finite() && state.moment.is_finite()).then_some(contact.next)
    }

    pub(super) fn write(&self, w: &mut Writer) -> Option<()> {
        match self {
            Self::TMsimple(t) => t.write(w),
            Self::Pac89(t) => t.write(w),
            Self::Pac02(t) => t.write(w),
        }
    }

    pub(super) fn read(kind: u8, r: &mut Reader<'_>) -> Option<Self> {
        let model = match kind {
            0 => Self::TMsimple(Box::new(TMsimpleTire::read(r)?)),
            1 => Self::Pac89(Box::new(Pac89Tire::read(r)?)),
            2 => Self::Pac02(Box::new(Pac02Tire::read(r)?)),
            _ => return None,
        };
        model.valid().then_some(model)
    }

    pub(super) fn kind(&self) -> u8 {
        match self {
            Self::TMsimple(_) => 0,
            Self::Pac89(_) => 1,
            Self::Pac02(_) => 2,
        }
    }
}

pub(super) fn write_state(w: &mut Writer, s: &TMeasyState) -> Option<()> {
    w.f64(s.bristles[0])?;
    w.f64(s.bristles[1])?;
    w.f64(s.radius)?;
    w.vec3(s.forward)?;
    w.f64(s.dpi)
}

pub(super) fn read_state(r: &mut Reader<'_>, free_radius: f64) -> Option<TMeasyState> {
    let state = TMeasyState {
        bristles: [r.f64()?, r.f64()?],
        radius: r.f64()?,
        forward: r.vec3()?,
        dpi: r.f64()?,
        lagged: None,
    };
    let good = state.bristles.into_iter().all(f64::is_finite)
        && state.radius > 0.
        && state.radius <= free_radius
        && state.forward != Vec3::ZERO
        && state.forward.norm() <= 1. + 1e-10
        && state.dpi.is_finite();
    good.then_some(state)
}

pub(super) fn write_numbers(w: &mut Writer, values: &[f64]) -> Option<()> {
    w.usize(values.len())?;
    values.iter().try_for_each(|&v| w.f64(v))
}

pub(super) fn read_numbers(r: &mut Reader<'_>, expected: Option<usize>) -> Option<Vec<f64>> {
    let count = r.count(8)?;
    if expected.is_some_and(|n| n != count) {
        return None;
    }
    (0..count).map(|_| r.f64()).collect()
}
