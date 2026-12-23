//! Chrono's ChTMsimpleTire and TMsimpleTire (Rainer Gericke, Project Chrono,
//! BSD-3-Clause): the handling tire of the TMeasy family with one combined-slip
//! saturation curve, a Dahl bristle for low speed and load-based estimation.
use super::handling::{
    blend, dahl, read_numbers, reported, write_numbers, Contact, HandlingKinematics, Inputs, Rule,
};
use super::{tmeasy::LOADS, TMeasyState};
use crate::{
    archive::{Reader, Writer},
    math::Vec3,
    vehicle_json::Object,
};

/// Handling values of one axis, each at the nominal load and at twice that load.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct TMsimpleAxis {
    /// Initial slope dF/ds in N.
    pub slope: [f64; 2],
    /// Maximum force in N.
    pub peak: [f64; 2],
    /// Sliding force in N.
    pub sliding: [f64; 2],
}

impl TMsimpleAxis {
    // Coefficients of F(q) = c1 q + c2 q², fitted through the two loads.
    fn coefficients(pair: [f64; 2]) -> [f64; 2] {
        [2. * pair[0] - 0.5 * pair[1], 0.5 * pair[1] - pair[0]]
    }

    fn valid(&self) -> bool {
        self.slope
            .into_iter()
            .chain(self.peak)
            .all(|v| v.is_finite() && v > 0.)
            && self.sliding.into_iter().all(|v| v.is_finite() && v >= 0.)
    }
}

/// ChTMsimpleTire parameters in SI units. Create one from a JSON description,
/// or estimate it with [TMsimpleTire::truck80] and [TMsimpleTire::passenger70].
/// The bristle history belongs to the mounted wheel.
#[derive(Clone, Debug, PartialEq)]
pub struct TMsimpleTire {
    pub mass: f64,
    pub inertia: Vec3,
    /// Unloaded radius in metres.
    pub radius: f64,
    pub rim_radius: f64,
    pub width: f64,
    /// Vertical force coefficients `[d1, d2]` in F = d1 depth + d2 depth².
    pub stiffness: [f64; 2],
    /// Vertical damping in N s/m.
    pub damping: f64,
    /// Radius at which the tire bottoms out. Zero selects rim radius plus 10 mm.
    pub bottom_radius: f64,
    /// Bottoming stiffness in N/m. Zero selects five times `d1`.
    pub bottom_stiffness: f64,
    pub rolling_resistance: f64,
    /// Friction coefficient of the road used for the parameters.
    pub friction: f64,
    /// Nominal vertical force in N.
    pub nominal_load: f64,
    /// Vertical force above which the handling curves stop growing, in N.
    pub maximum_load: f64,
    pub longitudinal: TMsimpleAxis,
    pub lateral: TMsimpleAxis,
}

/// Slip speed that keeps the transport speed positive, in m/s.
const VNUM: f64 = 0.01;

impl TMsimpleTire {
    /// ChTMsimpleTire::GetTireMaxLoad, in N. A load index beyond the table
    /// selects the last entry.
    pub fn max_load(index: u32) -> f64 {
        let last = LOADS.len() - 1;
        LOADS[(index as usize).min(last)] * 9.81
    }

    /// Truck pattern with aspect ratio 80 % from the maximum tire load.
    /// `ratio` is section height over width. The two pressures scale the
    /// nominal load. The mass sets the vertical damping at `damping_ratio`.
    #[allow(clippy::too_many_arguments)]
    pub fn truck80(
        load: f64,
        width: f64,
        ratio: f64,
        rim_diameter: f64,
        pressures: [f64; 2],
        damping_ratio: f64,
        mass: f64,
        inertia: Vec3,
    ) -> Option<Self> {
        Self::guess(
            load,
            width,
            ratio,
            rim_diameter,
            pressures,
            damping_ratio,
            mass,
            inertia,
            [
                [19.1677, 15.1285],
                [0.91432, 0.79538],
                [0.52273, 0.48517],
                [6.8392, 6.4235],
                [0.75948, 0.72714],
                [0.68739, 0.65594],
            ],
        )
    }

    /// Passenger car pattern with aspect ratio 70 %. See [TMsimpleTire::truck80].
    #[allow(clippy::too_many_arguments)]
    pub fn passenger70(
        load: f64,
        width: f64,
        ratio: f64,
        rim_diameter: f64,
        pressures: [f64; 2],
        damping_ratio: f64,
        mass: f64,
        inertia: Vec3,
    ) -> Option<Self> {
        Self::guess(
            load,
            width,
            ratio,
            rim_diameter,
            pressures,
            damping_ratio,
            mass,
            inertia,
            [
                [19.9774, 20.8424],
                [1.1404, 1.1045],
                [0.84482, 0.82041],
                [16.7895, 12.9866],
                [1.0107, 0.91902],
                [0.84864, 0.78702],
            ],
        )
    }

    // pattern: normalized slope, peak and sliding force of x, then of y,
    // each at the nominal load and at twice the nominal load.
    #[allow(clippy::too_many_arguments)]
    fn guess(
        load: f64,
        width: f64,
        ratio: f64,
        rim_diameter: f64,
        [p_li, p_use]: [f64; 2],
        damping_ratio: f64,
        mass: f64,
        inertia: Vec3,
        pattern: [[f64; 2]; 6],
    ) -> Option<Self> {
        let section = width * ratio;
        let rim_radius = 0.5 * rim_diameter;
        let pn = 0.5 * load * (p_use / p_li).powf(0.8);
        let stiffness = load / (0.16 * section);
        let axis = |[slope, peak, sliding]: [[f64; 2]; 3]| TMsimpleAxis {
            slope: [slope[0] * pn, slope[1] * 2. * pn],
            peak: [peak[0] * pn, peak[1] * 2. * pn],
            sliding: [sliding[0] * pn, sliding[1] * 2. * pn],
        };
        let tire = Self {
            mass,
            inertia,
            radius: rim_radius + section,
            rim_radius,
            width,
            stiffness: [stiffness, 0.],
            damping: 2. * damping_ratio * (stiffness * mass).sqrt(),
            bottom_radius: 0.,
            bottom_stiffness: 0.,
            rolling_resistance: 0.015,
            friction: 0.8,
            nominal_load: pn,
            maximum_load: 3.5 * pn,
            longitudinal: axis([pattern[0], pattern[1], pattern[2]]),
            lateral: axis([pattern[3], pattern[4], pattern[5]]),
        }
        .resolved();
        tire.valid().then_some(tire)
    }

    // ChTMsimpleTire::Initialize replaces unset bottoming data.
    fn resolved(mut self) -> Self {
        if self.bottom_radius == 0. {
            self.bottom_radius = self.rim_radius + 0.01;
        }
        if self.bottom_stiffness == 0. {
            self.bottom_stiffness = 5. * self.stiffness[0];
        }
        self
    }

    pub fn valid(&self) -> bool {
        [
            self.mass,
            self.inertia.x,
            self.inertia.y,
            self.inertia.z,
            self.radius,
            self.rim_radius,
            self.width,
            self.stiffness[0],
            self.friction,
            self.nominal_load,
            self.maximum_load,
            self.bottom_radius,
        ]
        .into_iter()
        .all(|x| x.is_finite() && x > 0.)
            && self.rim_radius < self.radius
            && self.stiffness[1].is_finite()
            && [self.damping, self.bottom_stiffness, self.rolling_resistance]
                .into_iter()
                .all(|x| x.is_finite() && x >= 0.)
            && self.longitudinal.valid()
            && self.lateral.valid()
    }

    /// ChTMsimpleTire::CheckParameters: nominal load at least the load of index
    /// zero, positive vertical stiffness, friction and damping.
    pub fn check_parameters(&self) -> bool {
        self.nominal_load >= Self::max_load(0)
            && self.stiffness[0] > 0.
            && self.friction > 0.
            && self.damping > 0.
    }

    /// Parse a TMsimpleTire description. A `Parameters` section takes
    /// precedence over `Load Index`, which precedes `Maximum Bearing Capacity [N]`.
    /// A load index beyond the table selects the last entry; a negative or
    /// fractional index is rejected.
    pub fn from_json(text: &str) -> Option<Self> {
        let p = Object::parse_tabulated(text)?;
        if p.part()? != ("Tire", "TMsimpleTire") {
            return None;
        }
        let d = p.object("Design")?;
        let &[x, y, z] = d.numbers("Inertia [kg.m2]")? else {
            return None;
        };
        let (mass, inertia) = (d.number("Mass [kg]")?, Vec3::new(x, y, z));
        let (radius, rim_radius, width) = (
            d.number("Unloaded Radius [m]")?,
            d.number("Rim Radius [m]")?,
            d.number("Width [m]")?,
        );
        let mut tire = if p.contains("Parameters") {
            let params = p.object("Parameters")?;
            let v = params.object("Vertical")?;
            let stiffness = if v.contains("Vertical Tire Stiffness [N/m]") {
                [v.number("Vertical Tire Stiffness [N/m]")?, 0.]
            } else {
                super::handling::fit_quadratic(v.pairs("Tire Spring Curve Data")?, true)?
            };
            let nominal_load = v.number("Nominal Vertical Force [N]")?;
            let axis = |part: &Object, slope, peak, sliding| -> Option<TMsimpleAxis> {
                let pair = |key| match part.numbers(key)? {
                    &[a, b] => Some([a, b]),
                    _ => None,
                };
                Some(TMsimpleAxis {
                    slope: pair(slope)?,
                    peak: pair(peak)?,
                    sliding: pair(sliding)?,
                })
            };
            Self {
                mass,
                inertia,
                radius,
                rim_radius,
                width,
                stiffness,
                damping: v.number("Vertical Tire Damping [Ns/m]")?,
                bottom_radius: v.number_or("Tire Bottoming Radius [m]", 0.)?,
                bottom_stiffness: v.number_or("Tire Bottoming Stiffness [N/m]", 0.)?,
                rolling_resistance: 0.01,
                friction: 0.8,
                nominal_load,
                maximum_load: v.number_or("Maximum Vertical Force [N]", 3.5 * nominal_load)?,
                longitudinal: axis(
                    params.object("Longitudinal")?,
                    "Initial Slopes dFx/dsx [N]",
                    "Maximum Fx Load [N]",
                    "Sliding Fx Load [N]",
                )?,
                lateral: axis(
                    params.object("Lateral")?,
                    "Initial Slopes dFy/dsy [N]",
                    "Maximum Fy Load [N]",
                    "Sliding Fy Load [N]",
                )?,
            }
        } else if p.contains("Load Index") || p.contains("Maximum Bearing Capacity [N]") {
            let load = if p.contains("Load Index") {
                let index = p.number("Load Index")?;
                if index.fract() != 0. || !(0. ..=f64::from(u32::MAX)).contains(&index) {
                    return None;
                }
                Self::max_load(index as u32)
            } else {
                p.number("Maximum Bearing Capacity [N]")?
            };
            // Inflation pressures count only when both are present and positive.
            let pressures = if p.contains("Inflation Pressure Design [Pa]")
                && p.contains("Inflation Pressure Use [Pa]")
            {
                let design = p.number("Inflation Pressure Design [Pa]")?;
                let actual = p.number("Inflation Pressure Use [Pa]")?;
                if design > 0. && actual > 0. {
                    [design, actual]
                } else {
                    [1., 1.]
                }
            } else {
                [1., 1.]
            };
            let ratio = (radius - rim_radius) / width;
            let pattern = p.string("Vehicle Type")?;
            let guess = if pattern.eq_ignore_ascii_case("truck") {
                Self::truck80
            } else {
                Self::passenger70
            };
            guess(
                load,
                width,
                ratio,
                2. * rim_radius,
                pressures,
                0.5,
                mass,
                inertia,
            )?
        } else {
            return None;
        };
        // Set after the estimate so that they are not overwritten.
        tire.friction = p.number_or("Coefficient of Friction", tire.friction)?;
        tire.rolling_resistance =
            p.number_or("Rolling Resistance Coefficient", tire.rolling_resistance)?;
        let tire = tire.resolved();
        tire.valid().then_some(tire)
    }

    // ChTMsimpleTire::GetNormalStiffnessForce
    fn vertical_force(&self, depth: f64) -> f64 {
        let mut force = depth * self.stiffness[0] + depth * depth * self.stiffness[1];
        let free = self.radius - self.bottom_radius;
        if depth - free > 0. {
            force += (depth - free) * self.bottom_stiffness;
        }
        force
    }

    // ChTMsimpleTire::TMcombinedForces. The C++ divides zero by zero when both
    // slips vanish while the wheel spins; the documented behaviour is the
    // diagonal direction, which gives zero force, as at standstill.
    fn combined(&self, sx: f64, sy: f64, fz: f64, muscale: f64) -> [f64; 2] {
        let q = fz / self.nominal_load;
        let q2 = q * q;
        let [ax1, ax2] = TMsimpleAxis::coefficients(self.longitudinal.peak);
        let [ay1, ay2] = TMsimpleAxis::coefficients(self.lateral.peak);
        let [bx1, bx2] = TMsimpleAxis::coefficients(self.longitudinal.slope);
        let [by1, by2] = TMsimpleAxis::coefficients(self.lateral.slope);
        let [cx1, cx2] = TMsimpleAxis::coefficients(self.longitudinal.sliding);
        let [cy1, cy2] = TMsimpleAxis::coefficients(self.lateral.sliding);
        let (fx_max, fy_max) = (ax1 * q + ax2 * q2, ay1 * q + ay2 * q2);
        let (dfx0, dfy0) = (bx1 * q + bx2 * q2, by1 * q + by2 * q2);
        let (fxs, fys) = (cx1 * q + cx2 * q2, cy1 * q + cy2 * q2);
        let s = crate::math::hypot(sx, sy);
        let (cbeta, sbeta) = if s == 0. {
            let c = 0.5 * 2_f64.sqrt();
            (c, c)
        } else {
            (sx / s, sy / s)
        };
        let f_max = crate::math::hypot(fx_max * cbeta, fy_max * sbeta);
        let df0 = crate::math::hypot(dfx0 * cbeta, dfy0 * sbeta);
        let fs = crate::math::hypot(fxs * cbeta, fys * sbeta);
        let q_crit = (fs / f_max).clamp(-1., 1.);
        let k = f_max;
        let b = std::f64::consts::PI - q_crit.asin();
        let a = k * b / df0;
        let fa = muscale * k * (b * (1. - (-s / a).exp())).sin();
        [fa * cbeta, fa * sbeta]
    }

    // ChTMsimpleTire::Synchronize and Advance for one contact sample.
    pub(super) fn contact(&self, i: &Inputs, old: &TMeasyState) -> Option<Contact> {
        let [vx, vy, vz] = i.velocity;
        let r_eff = (2. * self.radius + (self.radius - i.depth)) * (1. / 3.);
        let (slip, angle) = reported(i, old.radius)?;
        let vta = r_eff * i.omega.abs() + VNUM;
        let vsx = vx - i.omega * r_eff;
        let (sx, sy) = (-vsx / vta, -vy / vta);
        let normal_force = self.vertical_force(i.depth) + self.damping * -vz;
        let kin = HandlingKinematics {
            in_contact: true,
            loaded: normal_force >= 0.,
            depth: i.depth,
            effective_radius: r_eff,
            omega: i.omega,
            longitudinal_slip: slip,
            slip_angle: angle,
            internal_slip: sx,
            internal_angle: (-sy).atan(),
            camber: i.camber,
        };
        // A negative or vanishing load gives no force. The C++ keeps the
        // contact at exactly zero load and then divides zero by zero.
        if normal_force.is_nan() || normal_force <= 0. {
            return Some(Contact::unloaded(i, old, kin));
        }
        let muscale = i.friction / self.friction;
        let fz = normal_force.min(self.maximum_load);
        let (slow, bristles) = dahl(
            old.bristles,
            [vsx, vy],
            fz * muscale,
            i.step,
            Rule::Trapezoid,
        )?;
        let fast = self.combined(sx, sy, fz, muscale);
        let b = blend(vx, 1., 3.);
        let fx = (1. - b) * slow[0] + b * fast[0];
        let fy = (1. - b) * slow[1] + b * fast[1];
        let my = -self.rolling_resistance * normal_force * self.radius * i.omega.tanh();
        let cg = self.width.powi(2) * (self.stiffness[0] + 2. * self.stiffness[1] * i.depth) / 12.;
        Some(Contact {
            force: [fx, fy, normal_force],
            moment: [-cg * i.camber, my, 0.],
            next: TMeasyState {
                bristles,
                radius: r_eff,
                ..*old
            },
            kin,
        })
    }

    pub(super) fn write(&self, w: &mut Writer) -> Option<()> {
        w.vec3(self.inertia)?;
        let mut values = vec![
            self.mass,
            self.radius,
            self.rim_radius,
            self.width,
            self.stiffness[0],
            self.stiffness[1],
            self.damping,
            self.bottom_radius,
            self.bottom_stiffness,
            self.rolling_resistance,
            self.friction,
            self.nominal_load,
            self.maximum_load,
        ];
        for axis in [&self.longitudinal, &self.lateral] {
            values.extend(axis.slope.into_iter().chain(axis.peak).chain(axis.sliding));
        }
        write_numbers(w, &values)
    }

    pub(super) fn read(r: &mut Reader<'_>) -> Option<Self> {
        let inertia = r.vec3()?;
        let v = read_numbers(r, Some(25))?;
        let axis = |s: &[f64]| TMsimpleAxis {
            slope: [s[0], s[1]],
            peak: [s[2], s[3]],
            sliding: [s[4], s[5]],
        };
        Some(Self {
            mass: v[0],
            inertia,
            radius: v[1],
            rim_radius: v[2],
            width: v[3],
            stiffness: [v[4], v[5]],
            damping: v[6],
            bottom_radius: v[7],
            bottom_stiffness: v[8],
            rolling_resistance: v[9],
            friction: v[10],
            nominal_load: v[11],
            maximum_load: v[12],
            longitudinal: axis(&v[13..19]),
            lateral: axis(&v[19..25]),
        })
    }

    /// Steady-state combined-slip force `[Fx, Fy]` in N at slips (`sx`, `sy`)
    /// and vertical force `fz` in N. `muscale` is the road friction over the
    /// friction of the parameters. The load is limited to `maximum_load`.
    pub fn handling_force(&self, sx: f64, sy: f64, fz: f64, muscale: f64) -> [f64; 2] {
        self.combined(sx, sy, fz.min(self.maximum_load), muscale)
    }
}
