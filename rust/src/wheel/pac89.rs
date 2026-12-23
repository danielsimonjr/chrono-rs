//! Chrono's ChPac89Tire and Pac89Tire (Radu Serban and Michael Taylor, Project
//! Chrono, BSD-3-Clause): the Pacejka 1989 force element tire of MSC Adams/Tire
//! with a Dahl bristle that holds the wheel at low speed. Forces use the Adams
//! modified SAE axes and are converted to the ISO contact frame.
use super::handling::{
    blend, dahl, interpolate, read_numbers, reported, signum, valid_table, write_numbers, Contact,
    HandlingKinematics, Inputs, Rule,
};
use super::TMeasyState;
use crate::{
    archive::{Reader, Writer},
    math::Vec3,
    vehicle_json::Object,
};
use std::f64::consts::{FRAC_PI_2, PI};

const DEG_TO_RAD: f64 = PI / 180.0;
const RAD_TO_DEG: f64 = 180.0 / PI;

/// ChPac89Tire parameters in SI units. The coefficients are `a0..a13`
/// (lateral), `b0..b10` (longitudinal) and `c0..c17` (aligning). The bristle
/// history belongs to the mounted wheel.
#[derive(Clone, Debug, PartialEq)]
pub struct Pac89Tire {
    pub mass: f64,
    pub inertia: Vec3,
    /// Unloaded radius in metres.
    pub radius: f64,
    pub width: f64,
    /// Lateral stiffness in N/m, used for the overturning moment.
    pub lateral_stiffness: f64,
    /// Linear vertical stiffness in N/m, used when `vertical_curve` is empty.
    pub vertical_stiffness: f64,
    /// Optional `[depth, force]` table. The force stays at the last value
    /// beyond the table, as for a ChFunctionInterp without extrapolation.
    pub vertical_curve: Vec<[f64; 2]>,
    pub damping: f64,
    pub rolling_resistance: f64,
    /// Friction coefficient of the road used to measure the coefficients.
    pub friction: f64,
    /// Largest camber, in radians, that reaches the force law.
    pub gamma_limit: f64,
    pub a: [f64; 14],
    pub b: [f64; 11],
    pub c: [f64; 18],
}

impl Pac89Tire {
    pub fn valid(&self) -> bool {
        [
            self.mass,
            self.inertia.x,
            self.inertia.y,
            self.inertia.z,
            self.radius,
            self.width,
            self.lateral_stiffness,
            self.friction,
        ]
        .into_iter()
        .all(|x| x.is_finite() && x > 0.)
            && self.gamma_limit.is_finite()
            && self.gamma_limit >= 0.
            && [
                self.vertical_stiffness,
                self.damping,
                self.rolling_resistance,
            ]
            .into_iter()
            .all(|x| x.is_finite() && x >= 0.)
            && (self.vertical_curve.is_empty() || self.vertical_curve.len() >= 2)
            && valid_table(&self.vertical_curve)
            && self
                .a
                .iter()
                .chain(&self.b)
                .chain(&self.c)
                .all(|x| x.is_finite())
    }

    /// Parse a Pac89Tire description. All three coefficient sections and the
    /// design parameters are required; the C++ leaves omitted ones uninitialized.
    pub fn from_json(text: &str) -> Option<Self> {
        let p = Object::parse_tabulated(text)?;
        if p.part()? != ("Tire", "Pac89Tire") {
            return None;
        }
        let &[x, y, z] = p.numbers("Inertia")? else {
            return None;
        };
        let design = p.object("Design Parameters")?;
        let curve = if design.contains("Vertical Curve Data") {
            design.pairs("Vertical Curve Data")?.to_vec()
        } else {
            Vec::new()
        };
        let list = |section: &str, prefix: &str, out: &mut [f64]| -> Option<()> {
            let object = p.object(section)?;
            for (n, slot) in out.iter_mut().enumerate() {
                *slot = object.number(&format!("{prefix}{n}"))?;
            }
            Some(())
        };
        let (mut a, mut b, mut c) = ([0.; 14], [0.; 11], [0.; 18]);
        list("Lateral Coefficients", "a", &mut a)?;
        list("Longitudinal Coefficients", "b", &mut b)?;
        list("Aligning Coefficients", "c", &mut c)?;
        let tire = Self {
            mass: p.number("Mass")?,
            inertia: Vec3::new(x, y, z),
            radius: design.number("Unloaded Radius")?,
            width: design.number("Width")?,
            lateral_stiffness: design.number("Lateral Stiffness")?,
            vertical_stiffness: design.number("Vertical Stiffness")?,
            vertical_curve: curve,
            damping: design.number("Vertical Damping")?,
            rolling_resistance: design.number("Rolling Resistance")?,
            friction: p.number_or("Coefficient of Friction", 0.8)?,
            gamma_limit: 3.0 * DEG_TO_RAD,
            a,
            b,
            c,
        };
        tire.valid().then_some(tire)
    }

    /// Set the camber limit in degrees (ChPac89Tire::SetGammaLimit).
    pub fn set_gamma_limit(&mut self, degrees: f64) {
        self.gamma_limit = degrees * DEG_TO_RAD;
    }

    fn vertical_force(&self, depth: f64) -> f64 {
        if self.vertical_curve.is_empty() {
            self.vertical_stiffness * depth
        } else {
            interpolate(&self.vertical_curve, depth)
        }
    }

    // The Magic Formula y = D sin(C atan(B x - E (B x - atan(B x)))).
    fn magic(b: f64, c: f64, d: f64, e: f64, x: f64) -> f64 {
        d * (c * (b * x - e * (b * x - (b * x).atan())).atan()).sin()
    }

    /// Steady-state forces `[Fx, Fy, Mz]` in N and N m in the Adams axes at
    /// vertical force `fz_n` (N), slip ratio `kappa` (percent), slip angle and
    /// camber (degrees). `mu_scale` is the road friction over the friction of
    /// the measurement. It scales the Magic Formula but not the vertical shifts.
    pub fn pure_slip(
        &self,
        fz_n: f64,
        kappa: f64,
        alpha: f64,
        gamma: f64,
        mu_scale: f64,
    ) -> [f64; 3] {
        let (a, b, c) = (&self.a, &self.b, &self.c);
        let fz = fz_n / 1000.;
        let fx = {
            let shape = b[0];
            let peak = b[1] * fz.powi(2) + b[2] * fz;
            let bcd = (b[3] * fz.powi(2) + b[4] * fz) * (-b[5] * fz).exp();
            let stiff = bcd / (shape * peak);
            let shift = b[9] * fz + b[10];
            let curv = b[6] * fz.powi(2) + b[7] * fz + b[8];
            mu_scale * Self::magic(stiff, shape, peak, curv, kappa + shift)
        };
        let fy = {
            let peak = a[1] * fz.powi(2) + a[2] * fz;
            let bcd = a[3] * ((fz / a[4]).atan() * 2.0).sin() * (1.0 - a[5] * gamma.abs());
            let shift = a[9] * fz + a[10] + a[8] * gamma;
            let vert = a[11] * fz * gamma + a[12] * fz + a[13];
            let x1 = (alpha + shift).clamp(-89.5, 89.5);
            mu_scale * Self::magic(bcd / (a[0] * peak), a[0], peak, a[6] * fz + a[7], x1) + vert
        };
        let mz = {
            let peak = c[1] * fz.powi(2) + c[2] * fz;
            let bcd =
                (c[3] * fz.powi(2) + c[4] * fz) * (1. - c[6] * gamma.abs()) * (-c[5] * fz).exp();
            let shift = c[11] * gamma + c[12] * fz + c[13];
            let vert = (c[14] * fz.powi(2) + c[15] * fz) * gamma + c[16] * fz + c[17];
            let curv = (c[7] * fz.powi(2) + c[8] * fz + c[9]) * (1.0 - c[10] * gamma.abs());
            let x1 = (alpha + shift).clamp(-89.5, 89.5);
            mu_scale * Self::magic(bcd / (c[0] * peak), c[0], peak, curv, x1) + vert
        };
        [fx, fy, mz]
    }

    // ChPac89Tire::Synchronize and Advance for one contact sample.
    pub(super) fn contact(&self, i: &Inputs, old: &TMeasyState) -> Option<Contact> {
        let [vx, vy, vz] = i.velocity;
        let r_eff = self.radius - i.depth;
        let (slip, angle) = reported(i, old.radius)?;
        let normal_force = self.vertical_force(i.depth) + self.damping * -vz;
        let vsx = vx - i.omega * r_eff;
        let vsy = -vy;
        let kappa_raw = if vx.abs() != 0. { -vsx / vx.abs() } else { 0. };
        let alpha_raw = if i.omega != 0. {
            (vsy / (i.omega * r_eff).abs()).atan()
        } else {
            0.
        };
        let kappa_c = kappa_raw.clamp(-1., 1.);
        let alpha_c = alpha_raw.clamp(-FRAC_PI_2 + 0.001, FRAC_PI_2 - 0.001);
        let kin = HandlingKinematics {
            in_contact: true,
            loaded: normal_force >= 0.,
            depth: i.depth,
            effective_radius: r_eff,
            omega: i.omega,
            longitudinal_slip: slip,
            slip_angle: angle,
            internal_slip: kappa_c,
            internal_angle: alpha_c,
            camber: i.camber,
            grip_saturation: [0.; 2],
        };
        // A negative or vanishing load gives no force. At exactly zero the C++
        // keeps the contact and evaluates 0/0 in the Magic Formula stiffness.
        if normal_force.is_nan() || normal_force <= 0. {
            return Some(Contact::unloaded(i, old, kin));
        }
        let mu_scale = i.friction / self.friction;
        let (slow, bristles) = dahl(
            old.bristles,
            [vsx, vsy],
            normal_force * mu_scale,
            i.step,
            Rule::BackwardEuler,
        )?;
        let gamma_rad = (FRAC_PI_2 - i.axle_z.acos()).clamp(-self.gamma_limit, self.gamma_limit);
        let [fx_raw, fy_raw, mz_raw] = self.pure_slip(
            normal_force,
            kappa_c * 100.0,
            -alpha_c * RAD_TO_DEG,
            gamma_rad * RAD_TO_DEG,
            mu_scale,
        );
        let fz = normal_force / 1000.;
        let b = blend(vx, 1., 3.);
        let fx = (1. - b) * slow[0] + b * fx_raw;
        let fy = (1. - b) * slow[1] + b * fy_raw;
        let deflection = fy / self.lateral_stiffness;
        let mx = -(fz * 1000.) * deflection;
        let mz = mz_raw + fx * deflection;
        let start = blend(vx.abs(), 0.125, 0.5);
        let my = start
            * self.rolling_resistance
            * normal_force
            * (self.radius - i.depth)
            * signum(i.omega);
        Some(Contact {
            force: [fx, -fy, normal_force],
            moment: [mx, -my, -mz],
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
        let head = [
            self.mass,
            self.radius,
            self.width,
            self.lateral_stiffness,
            self.vertical_stiffness,
            self.damping,
            self.rolling_resistance,
            self.friction,
            self.gamma_limit,
        ];
        let mut values = head.to_vec();
        values.extend(self.a.iter().chain(&self.b).chain(&self.c));
        write_numbers(w, &values)?;
        w.usize(self.vertical_curve.len())?;
        self.vertical_curve
            .iter()
            .flatten()
            .try_for_each(|&v| w.f64(v))
    }

    pub(super) fn read(r: &mut Reader<'_>) -> Option<Self> {
        let inertia = r.vec3()?;
        let v = read_numbers(r, Some(9 + 14 + 11 + 18))?;
        let count = r.count(16)?;
        let curve = (0..count)
            .map(|_| Some([r.f64()?, r.f64()?]))
            .collect::<Option<Vec<_>>>()?;
        Some(Self {
            mass: v[0],
            inertia,
            radius: v[1],
            width: v[2],
            lateral_stiffness: v[3],
            vertical_stiffness: v[4],
            vertical_curve: curve,
            damping: v[5],
            rolling_resistance: v[6],
            friction: v[7],
            gamma_limit: v[8],
            a: v[9..23].try_into().ok()?,
            b: v[23..34].try_into().ok()?,
            c: v[34..52].try_into().ok()?,
        })
    }
}
