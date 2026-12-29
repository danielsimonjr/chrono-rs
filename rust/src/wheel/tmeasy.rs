//! Chrono's estimated and fully parameterized ChTMeasyTire (Rainer Gericke, Project Chrono,
//! BSD-3-Clause). Includes the default trapezoidal Dahl bristle integrator.
use super::{TMeasyState, WheelState};
use crate::{math::Vec3, terrain::DiscContact, vehicle_json::Object};

mod full;

/// A load-estimated tire or the complete set of TMeasy handling curves.
/// Convert an existing [TMeasyTire] with `into()`, or parse either JSON form
/// with [TMeasyModel::from_json]. Bristle and rolling history belong to the mount.
#[derive(Clone, Debug, PartialEq)]
pub struct TMeasyModel {
    pub(super) design: TMeasyTire,
    parameters: Option<Box<Parameters>>,
}

#[derive(Clone, Debug, PartialEq)]
struct Parameters {
    vertical: TMeasyVertical,
    pattern: Pattern,
}

/// Vertical tire characteristics in SI units.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct TMeasyVertical {
    pub nominal_load: f64,
    /// Limits the handling curves only. The vertical force is not saturated.
    pub maximum_load: f64,
    /// Coefficients `[d1, d2]` in F = d1 × depth + d2 × depth².
    pub stiffness: [f64; 2],
    pub damping: f64,
    pub bottom_radius: f64,
    pub bottom_stiffness: f64,
}

impl From<TMeasyTire> for TMeasyModel {
    fn from(design: TMeasyTire) -> Self {
        Self {
            design,
            parameters: None,
        }
    }
}

/// Estimated truck or passenger tire. The evolving bristles belong to each
/// mount, so the same specification can be used for independent wheels.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct TMeasyTire {
    pub mass: f64,
    pub inertia: Vec3,
    pub radius: f64,
    pub width: f64,
    pub rim_radius: f64,
    pub nominal_load: f64,
    pub stiffness: f64,
    pub rolling_resistance: f64,
    pub friction: f64,
    pub passenger: bool,
}

/// Kinematics of a mounted TMeasy tire before the next force update.
/// A geometric overlap can still have zero load during rapid unloading.
/// In flight all entries are zero except the unloaded effective radius.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct TMeasyKinematics {
    pub in_contact: bool,
    /// Geometric deflection in metres, including unloaded overlap.
    pub depth: f64,
    /// Effective rolling radius used to calculate slip, in metres.
    pub effective_radius: f64,
    /// Tire spin about local Y in rad/s. ChTMeasyTire resets it in flight.
    pub omega: f64,
    /// ChTire slip uses the last synchronized effective radius (initially
    /// unloaded) and absolute forward speed. Zero below the reporting threshold.
    pub longitudinal_slip: f64,
    /// Longitudinal slip used by the force law, positive when driving.
    pub internal_slip: f64,
    /// Slip angle using rolling transport speed, in radians.
    pub internal_angle: f64,
    /// ChTire slip angle using absolute forward speed, in radians.
    pub slip_angle: f64,
    /// Inclination in the contact frame, in radians.
    pub camber: f64,
}

struct RollingSlip {
    radius: f64,
    velocity: [f64; 2],
    sx: f64,
    sy: f64,
}

impl TMeasyTire {
    /// Read the load index or maximum bearing capacity form of TMeasyTire.
    /// For full parameter sets use [TMeasyModel::from_json].
    pub fn from_json(text: &str) -> Option<Self> {
        Self::from_load(&Object::parse_tabulated(text)?)
    }

    fn from_load(p: &Object) -> Option<Self> {
        if p.part()? != ("Tire", "TMeasyTire") || p.contains("Parameters") {
            return None;
        }
        let d = p.object("Design")?;
        let &[x, y, z] = d.numbers("Inertia [kg.m2]")? else {
            return None;
        };
        let pattern = p.string("Vehicle Type")?;
        let passenger = pattern.eq_ignore_ascii_case("passenger");
        if !passenger && !pattern.eq_ignore_ascii_case("truck") {
            return None;
        }
        let load = if p.contains("Load Index") {
            let index = p.number("Load Index")?;
            if index.fract() != 0. || !(0. ..=f64::from(u32::MAX)).contains(&index) {
                return None;
            }
            max_load(index as u32)
        } else {
            p.number("Maximum Bearing Capacity [N]")?
        };
        let design = p.number_or("Inflation Pressure Design [Pa]", 0.)?;
        let actual = p.number_or("Inflation Pressure Use [Pa]", 0.)?;
        let pressure = if design > 0. && actual > 0. {
            actual / design
        } else {
            1.
        };
        let width = d.number("Width [m]")?;
        let rim_radius = d.number("Rim Radius [m]")?;
        let section = width * ((d.number("Unloaded Radius [m]")? - rim_radius) / width);
        let tire = Self {
            mass: d.number("Mass [kg]")?,
            inertia: Vec3::new(x, y, z),
            width,
            rim_radius,
            radius: rim_radius + section,
            nominal_load: 0.5 * load * pressure.powf(0.8),
            stiffness: load / (0.16 * section),
            rolling_resistance: p.number_or("Rolling Resistance Coefficient", 0.015)?,
            friction: p.number_or("Coefficient of Friction", 0.8)?,
            passenger,
        };
        tire.valid().then_some(tire)
    }

    pub fn valid(&self) -> bool {
        [
            self.mass,
            self.inertia.x,
            self.inertia.y,
            self.inertia.z,
            self.radius,
            self.width,
            self.rim_radius,
            self.nominal_load * 3.5,
            self.stiffness * self.mass,
            self.stiffness,
            self.friction,
        ]
        .into_iter()
        .all(|x| x.is_finite() && x > 0.)
            && self.rim_radius < self.radius
            && self.rolling_resistance.is_finite()
            && self.rolling_resistance >= 0.
    }

    fn slip(&self, depth: f64, vx: f64, vy: f64, omega: f64) -> Option<RollingSlip> {
        let radius = (2. * self.radius + (self.radius - depth)) * (1. / 3.);
        if !radius.is_finite() || radius <= 0. {
            return None;
        }
        // A grazing contact can round one ulp above the unloaded radius.
        let radius = radius.min(self.radius);
        let transport = radius * omega.abs() + 0.01;
        let velocity = [vx - omega * radius, vy];
        let sx = -velocity[0] / transport;
        let sy = -velocity[1] / transport;
        (transport.is_finite() && sx.is_finite() && sy.is_finite()).then_some(RollingSlip {
            radius,
            velocity,
            sx,
            sy,
        })
    }

    pub(super) fn kinematics(
        &self,
        state: &WheelState,
        patch: DiscContact,
        [forward, lateral, normal]: [Vec3; 3],
        previous_radius: f64,
    ) -> Option<TMeasyKinematics> {
        let axle = state.orientation.rotate(Vec3::Y);
        let vx = state.velocity.dot(forward);
        let vy = state.velocity.dot(lateral);
        let slip = self.slip(patch.depth, vx, vy, state.omega)?;
        // ChTMeasyTire::Synchronize calls ChTire::CalculateKinematics
        // before updating R_eff for its internal transport speed.
        let longitudinal_slip = reported_slip(vx, state.omega, previous_radius)?;
        Some(TMeasyKinematics {
            in_contact: true,
            longitudinal_slip,
            depth: patch.depth,
            effective_radius: slip.radius,
            omega: state.omega,
            internal_slip: slip.sx,
            internal_angle: (-slip.sy).atan(),
            slip_angle: if vx.abs() > 1e-4 {
                (vy / vx.abs()).atan()
            } else {
                0.
            },
            camber: camber_angle(axle.dot(normal), axle.dot(lateral)),
        })
    }
}

impl TMeasyModel {
    // Wheel-state queries use dt=0 and discard the trial bristles. Their
    // wrench is evaluated at the incoming state, exactly as for a step.
    /// Steady-state force `[Fx, Fy]` in N at the slips (`sx`, `sy`) under the
    /// load `fz` in N, on a road with the friction of the parameters. The load
    /// is limited to the maximum load.
    pub fn steady_force(&self, sx: f64, sy: f64, fz: f64) -> [f64; 2] {
        self.response(sx, sy, fz.min(self.vertical().maximum_load), 1.)
            .0
    }

    fn response(&self, sx: f64, sy: f64, load: f64, scale: f64) -> ([f64; 2], f64) {
        let tire = &self.design;
        let (pattern, normalized_by) = match &self.parameters {
            Some(full) => (&full.pattern, None),
            None if tire.passenger => (&PASSENGER, Some(tire.nominal_load)),
            None => (&TRUCK, Some(tire.nominal_load)),
        };
        pattern.response(sx, sy, load / tire.nominal_load, normalized_by, scale)
    }

    pub(super) fn contact(
        &self,
        state: &mut WheelState,
        patch: DiscContact,
        axes: [Vec3; 3],
        old: [f64; 2],
        dt: f64,
    ) -> Option<TMeasyState> {
        let tire = &self.design;
        let depth = patch.depth;
        let axle = state.orientation.rotate(Vec3::Y);
        let [forward, lateral, normal] = axes;
        let vx = state.velocity.dot(forward);
        let vy = state.velocity.dot(lateral);
        let vz = state.velocity.dot(normal);
        let vertical = self.vertical();
        let [d1, d2] = vertical.stiffness;
        let bottom = (depth - (tire.radius - vertical.bottom_radius)).max(0.);
        let fz = depth * d1 + depth * depth * d2 + bottom * vertical.bottom_stiffness
            - vertical.damping * vz;
        if !fz.is_finite() {
            return None;
        }
        let RollingSlip {
            radius,
            velocity,
            sx,
            sy,
        } = tire.slip(depth, vx, vy, state.omega)?;
        // A negative damped load while still touching advances R_eff
        // and keeps the old bristles. Separation resets both in Wheel.
        if fz <= 0. {
            return Some(TMeasyState {
                bristles: old,
                forward,
                radius,
                dpi: 0.,
                lagged: None,
            });
        }
        let scale = patch.friction.clamp(f64::from(0.1_f32), 1.) / tire.friction;
        let load = fz.min(vertical.maximum_load);
        let (slow, next) = bristles(old, velocity, load * scale, dt)?;
        let (fast, trail) = self.response(sx, sy, load, scale);
        // ChFunctionSineStep blends on signed forward speed.
        let u = ((vx - 1.) / 2.).clamp(0., 1.);
        let tau = std::f64::consts::TAU;
        let wave = if cfg!(windows) {
            crate::math::turn_sin_cos(tau * u).0
        } else {
            (tau * u).sin()
        };
        let wave = match crate::math::ANGLE_PROBE.get() {
            Some(probe) => probe(
                "blend",
                tau * u,
                0.,
                wave,
                crate::math::turn_sin_cos(tau * u).0,
            ),
            None => wave,
        };
        let blend = u - wave / tau;
        let fx = (1. - blend) * slow[0] + blend * fast[0];
        let fy = (1. - blend) * slow[1] + blend * fast[1];
        let gamma = camber_angle(axle.dot(normal), axle.dot(lateral));
        let mx = -(tire.width * tire.width * (d1 + 2. * d2 * depth) / 12.) * gamma;
        let my = -tire.rolling_resistance * fz * tire.radius * rolling_factor(state.omega);
        let mz = if vx >= 1. {
            -fy * (2. * (tire.radius * depth).sqrt()) * trail
        } else {
            0.
        };
        state.depth = depth;
        state.force = forward * fx + lateral * fy + normal * fz;
        state.moment = forward * mx
            + lateral * my
            + normal * mz
            + (patch.point - state.position).cross(state.force);
        (state.force.is_finite() && state.moment.is_finite()).then_some(TMeasyState {
            bristles: next,
            forward,
            radius,
            dpi: 0.,
            lagged: None,
        })
    }
}

pub(super) fn reported_slip(vx: f64, omega: f64, previous_radius: f64) -> Option<f64> {
    let slip = if vx.abs() > 1e-4 {
        (omega * previous_radius - vx) / vx.abs()
    } else {
        0.
    };
    (vx.is_finite() && slip.is_finite()).then_some(slip)
}

// The Windows CRT rounds both moments differently near standstill. In the
// coupled HMMWV solve that changes the BB iteration path before steering.
// Preserve the existing Linux and Wasm arithmetic for their paired replays.
fn camber_angle(z: f64, y: f64) -> f64 {
    let result = if cfg!(windows) {
        crate::math::camber_atan2(z, y)
    } else {
        z.atan2(y)
    };
    match crate::math::ANGLE_PROBE.get() {
        Some(probe) => probe("camber", z, y, result, crate::math::camber_atan2(z, y)),
        None => result,
    }
}

fn rolling_factor(omega: f64) -> f64 {
    let result = if cfg!(windows) {
        crate::math::rolling_tanh(omega)
    } else {
        omega.tanh()
    };
    match crate::math::ANGLE_PROBE.get() {
        Some(probe) => probe(
            "rolling",
            omega,
            0.,
            result,
            crate::math::rolling_tanh(omega),
        ),
        None => result,
    }
}

fn bristles(old: [f64; 2], slip: [f64; 2], limit: f64, dt: f64) -> Option<([f64; 2], [f64; 2])> {
    const K: f64 = 100_000.;
    const C: f64 = 5000.;
    if !limit.is_finite() || limit <= 0. {
        return None;
    }
    let mut next = old;
    let mut force = [0.; 2];
    for i in 0..2 {
        let v = slip[i];
        let z = old[i];
        let rate = v - K * z * v.abs() / limit;
        force[i] = -(K * z + C * rate);
        if dt > 0. {
            next[i] = (2. * z * limit + 2. * limit * dt * v - z * dt * K * v.abs())
                / (2. * limit + dt * K * v.abs());
        }
    }
    let length = crate::math::hypot(force[0], force[1]);
    if !length.is_finite() || !next.into_iter().all(f64::is_finite) {
        return None;
    }
    if length > limit {
        force = force.map(|x| x / length * limit);
    }
    Some((force, next))
}

// Pairs are measured at one and two nominal loads. Estimated patterns use
// normalized slopes and loads. Full JSON tables already supply values in N.
#[derive(Clone, Debug, PartialEq)]
struct Axis {
    slope: [f64; 2],
    peak: [f64; 2],
    sliding: [f64; 2],
    peak_slip: [f64; 2],
    sliding_slip: [f64; 2],
}
#[derive(Clone, Debug, PartialEq)]
struct Pattern {
    x: Axis,
    y: Axis,
    trail: [f64; 2],
    zero: [f64; 2],
    end: [f64; 2],
}
const TRUCK: Pattern = Pattern {
    x: Axis {
        slope: [17.7764, 14.5301],
        peak: [0.89965, 0.77751],
        sliding: [0.46183, 0.42349],
        peak_slip: [0.10811, 0.12389],
        sliding_slip: [0.66667; 2],
    },
    y: Axis {
        slope: [7.4013, 6.8505],
        peak: [0.75876, 0.72628],
        sliding: [0.68276, 0.65319],
        peak_slip: [0.33167, 0.33216],
        sliding_slip: [1.0296; 2],
    },
    trail: [0.178, 0.19],
    zero: [0.36484, 0.36538],
    end: [1.0296; 2],
};
const PASSENGER: Pattern = Pattern {
    x: Axis {
        slope: [18.3741, 19.4669],
        peak: [1.1292, 1.0896],
        sliding: [0.80149, 0.76917],
        peak_slip: [0.13913; 2],
        sliding_slip: [0.66667; 2],
    },
    y: Axis {
        slope: [15.9826, 12.8509],
        peak: [1.0009, 0.91367],
        sliding: [0.8336, 0.77336],
        peak_slip: [0.14852, 0.18504],
        sliding_slip: [0.96524, 1.0714],
    },
    trail: [0.178, 0.19],
    zero: [0.16337, 0.20355],
    end: [0.96524, 1.0714],
};
impl Pattern {
    fn response(
        &self,
        sx: f64,
        sy: f64,
        q: f64,
        normalized_by: Option<f64>,
        scale: f64,
    ) -> ([f64; 2], f64) {
        let s = crate::math::hypot(sx, sy);
        if s == 0. {
            return ([0.; 2], 0.);
        }
        let lin = |[a, b]: [f64; 2]| a + (b - a) * (q - 1.);
        let quad = |[a, b]: [f64; 2]| {
            let (x, y) = normalized_by.map_or((a, b), |pn| (a * pn, b * 2. * pn));
            q * (2. * x - 0.5 * y - (x - 0.5 * y) * q)
        };
        let (c, d) = (sx / s, sy / s);
        let along = |x: f64, y: f64| crate::math::hypot(x * c, y * d);
        let (x, y) = (&self.x, &self.y);
        let force = combined(
            s,
            along(quad(x.slope), quad(y.slope)),
            scale * along(lin(x.peak_slip), lin(y.peak_slip)),
            scale * along(quad(x.peak), quad(y.peak)),
            scale * along(lin(x.sliding_slip), lin(y.sliding_slip)),
            scale * along(quad(x.sliding), quad(y.sliding)),
        );
        let zero = lin(self.zero);
        let end = lin(self.end).max(zero);
        let y = sy.abs();
        let w = zero / end;
        let trail = if y >= end {
            0.
        } else if y <= zero {
            let t = y / zero;
            (1. - w) * (1. - t) + w * (1. - (3. - 2. * t) * t * t)
        } else {
            -(1. - w) * (y - zero) / zero * ((end - y) / (end - zero)).powi(2)
        };
        ([force * c, force * d], lin(self.trail) * trail)
    }
}

fn combined(s: f64, slope: f64, sm: f64, fm: f64, ss: f64, fs: f64) -> f64 {
    let slope = slope.max(2. * fm / sm);
    if s > ss {
        return fs;
    }
    if s < sm {
        let p = slope * sm / fm - 2.;
        let t = s / sm;
        return slope * sm * t / (1. + (t + p) * t);
    }
    let a = (fm / sm).powi(2) / (slope * sm);
    let join = sm + (fm - fs) / (a * (ss - sm));
    if join > ss {
        let t = (s - sm) / (ss - sm);
        fm - (fm - fs) * t * t * (3. - 2. * t)
    } else if s <= join {
        fm - a * (s - sm) * (s - sm)
    } else {
        let b = a * (join - sm) / (ss - join);
        fs + b * (ss - s) * (ss - s)
    }
}

/// ChTMeasyTire::GetTireMaxLoad and ChTMsimpleTire::GetTireMaxLoad, in N: the
/// load of [LOADS] at the load index, or its last entry for an index beyond
/// the table.
pub(super) fn max_load(index: u32) -> f64 {
    let last = LOADS.len() - 1;
    LOADS[(index as usize).min(last)] * 9.81
}

// ChTMeasyTire::GetTireMaxLoad lookup, kilograms per tire by load index.
pub(super) const LOADS: &[f64] = &[
    45.0, 46.5, 47.5, 48.7, 50.0, 51.5, 53.0, 54.5, 56.0, 58.0, 60.0, 61.5, 63.0, 65.0, 67.0, 69.0,
    71.0, 73.0, 75.0, 77.5, 80.0, 82.5, 85.0, 87.5, 90.0, 92.5, 95.0, 97.5, 100.0, 103.0, 106.0,
    109.0, 112.0, 115.0, 118.0, 121.0, 125.0, 128.0, 132.0, 136.0, 140.0, 145.0, 150.0, 155.0,
    160.0, 165.0, 170.0, 175.0, 180.0, 185.0, 190.0, 195.0, 200.0, 206.0, 212.0, 218.0, 224.0,
    230.0, 236.0, 243.0, 250.0, 257.0, 265.0, 272.0, 280.0, 290.0, 300.0, 307.0, 315.0, 325.0,
    335.0, 345.0, 355.0, 365.0, 375.0, 387.0, 400.0, 412.0, 425.0, 437.0, 450.0, 462.0, 475.0,
    487.0, 500.0, 515.0, 530.0, 545.0, 560.0, 580.0, 600.0, 615.0, 630.0, 650.0, 670.0, 690.0,
    710.0, 730.0, 750.0, 775.0, 800.0, 825.0, 850.0, 875.0, 900.0, 925.0, 950.0, 975.0, 1000.0,
    1030.0, 1060.0, 1090.0, 1120.0, 1150.0, 1180.0, 1215.0, 1250.0, 1285.0, 1320.0, 1360.0, 1400.0,
    1450.0, 1500.0, 1550.0, 1600.0, 1650.0, 1700.0, 1750.0, 1800.0, 1850.0, 1900.0, 1950.0, 2000.0,
    2060.0, 2120.0, 2180.0, 2240.0, 2300.0, 2360.0, 2430.0, 2500.0, 2575.0, 2650.0, 2725.0, 2800.0,
    2900.0, 3000.0, 3075.0, 3150.0, 3250.0, 3350.0, 3450.0, 3550.0, 3650.0, 3750.0, 3875.0, 4000.0,
    4125.0, 4250.0, 4375.0, 4500.0, 4625.0, 4750.0, 4875.0, 5000.0, 5150.0, 5300.0, 5450.0, 5600.0,
    5850.0, 6000.0, 6150.0, 6300.0, 6500.0, 6700.0, 6900.0, 7100.0, 7300.0, 7500.0, 7750.0, 8000.0,
    8250.0, 8500.0, 8750.0, 9000.0, 9250.0, 9500.0, 9750.0, 10000.0, 10300.0, 10600.0, 10900.0,
    11200.0, 11500.0, 11800.0, 12150.0, 12500.0, 12850.0, 13200.0, 13600.0, 14000.0, 14500.0,
    15000.0, 15550.0, 16000.0, 16500.0, 17000.0, 17500.0, 18000.0, 18500.0, 19000.0, 19500.0,
    20000.0, 20600.0, 21200.0, 21800.0, 22400.0, 23000.0, 23600.0, 24300.0, 25000.0, 25750.0,
    26500.0, 27250.0, 28000.0, 29000.0, 30000.0, 30750.0, 31500.0, 32500.0, 33500.0, 34500.0,
    35500.0, 36500.0, 37500.0, 38750.0, 40000.0, 41250.0, 42500.0, 43750.0, 45000.0, 46250.0,
    47500.0, 48750.0, 50000.0, 51500.0, 53000.0, 54500.0, 56000.0, 58000.0, 60000.0, 61500.0,
    63000.0, 65000.0, 67000.0, 69000.0, 71000.0, 73000.0, 75000.0, 77500.0, 80000.0, 82500.0,
    85000.0, 87500.0, 90000.0, 92500.0, 95000.0, 97500.0, 100000.0, 103000.0, 106000.0, 109000.0,
    112000.0, 115000.0, 118000.0, 121000.0, 125000.0, 128500.0, 132000.0, 136000.0,
];
