//! Full-parameter TMeasyTire JSON and the corresponding WH01 extension.

use super::{Axis, Parameters, Pattern, TMeasyModel, TMeasyTire, TMeasyVertical};
use crate::{
    archive::{Reader, Writer},
    math::Vec3,
    vehicle_json::Object,
};

impl TMeasyModel {
    /// Parse a full TMeasyTire description or a load-estimated specification.
    /// As in TMeasyTire.cpp, a supplied Parameters section takes precedence
    /// over load index, pressure, vehicle type and maximum bearing capacity.
    pub fn from_json(text: &str) -> Option<Self> {
        let p = Object::parse_tabulated(text)?;
        if !p.contains("Parameters") {
            return TMeasyTire::from_load(&p).map(Self::from);
        }
        if p.part()? != ("Tire", "TMeasyTire") {
            return None;
        }
        let d = p.object("Design")?;
        let &[x, y, z] = d.numbers("Inertia [kg.m2]")? else {
            return None;
        };
        let params = p.object("Parameters")?;
        let v = params.object("Vertical")?;
        let stiffness = if v.contains("Vertical Tire Stiffness [N/m]") {
            [v.number("Vertical Tire Stiffness [N/m]")?, 0.]
        } else {
            fit_spring(v.pairs("Tire Spring Curve Data")?)?
        };
        let nominal_load = v.number("Nominal Vertical Force [N]")?;
        let rim_radius = d.number("Rim Radius [m]")?;
        // The VW Microbus example uses the alternate word order. Reject
        // ambiguous documents rather than silently overriding either value.
        let key = "Tire Vertical Damping [Ns/m]";
        let alias = "Vertical Tire Damping [Ns/m]";
        let damping = match (v.contains(key), v.contains(alias)) {
            (true, false) => v.number(key)?,
            (false, true) => v.number(alias)?,
            _ => return None,
        };
        let defaulted = |key, default| {
            let value = v.number_or(key, 0.)?;
            Some(if value == 0. { default } else { value })
        };
        let vertical = TMeasyVertical {
            nominal_load,
            maximum_load: v.number_or("Maximum Vertical Force [N]", 3.5 * nominal_load)?,
            stiffness,
            damping,
            bottom_radius: defaulted("Tire Bottoming Radius [m]", rim_radius + 0.01)?,
            bottom_stiffness: defaulted("Tire Bottoming Stiffness [N/m]", 5. * stiffness[0])?,
        };
        let design = TMeasyTire {
            mass: d.number("Mass [kg]")?,
            inertia: Vec3::new(x, y, z),
            width: d.number("Width [m]")?,
            rim_radius,
            radius: d.number("Unloaded Radius [m]")?,
            nominal_load,
            stiffness: stiffness[0],
            rolling_resistance: p.number_or("Rolling Resistance Coefficient", 0.01)?,
            friction: p.number_or("Coefficient of Friction", 0.8)?,
            passenger: false,
        };
        let pair = |o: &Object, key| o.numbers(key)?.try_into().ok();
        let x = params.object("Longitudinal")?;
        let y = params.object("Lateral")?;
        let a = params.object("Aligning")?;
        let pattern = Pattern {
            x: Axis {
                slope: pair(x, "Initial Slopes dFx/dsx [N]")?,
                peak: pair(x, "Maximum Fx Load [N]")?,
                sliding: pair(x, "Sliding Fx Load [N]")?,
                peak_slip: pair(x, "Slip sx at Maximum Fx")?,
                sliding_slip: pair(x, "Slip sx where sliding begins")?,
            },
            y: Axis {
                slope: pair(y, "Initial Slopes dFy/dsy [N]")?,
                peak: pair(y, "Maximum Fy Load [N]")?,
                sliding: pair(y, "Sliding Fy Load [N]")?,
                peak_slip: pair(y, "Slip sy at Maximum Fy")?,
                sliding_slip: pair(y, "Slip sy where sliding begins")?,
            },
            trail: pair(a, "Normalized Trail at Zero Slip sy")?,
            zero: pair(a, "Slip sy where Trail Changes Sign")?,
            end: pair(a, "Slip sy where Trail Tends to Zero")?,
        };
        Self::full(design, vertical, pattern)
    }

    fn full(design: TMeasyTire, vertical: TMeasyVertical, pattern: Pattern) -> Option<Self> {
        let tire = Self {
            design,
            parameters: Some(Box::new(Parameters { vertical, pattern })),
        };
        tire.valid().then_some(tire)
    }

    /// Does this tire use explicit handling curves instead of load estimates?
    pub fn is_full(&self) -> bool {
        self.parameters.is_some()
    }

    /// Vertical force parameters after fitting the curve and applying defaults.
    pub fn vertical(&self) -> TMeasyVertical {
        if let Some(full) = &self.parameters {
            return full.vertical;
        }
        let t = &self.design;
        TMeasyVertical {
            nominal_load: t.nominal_load,
            maximum_load: 3.5 * t.nominal_load,
            stiffness: [t.stiffness, 0.],
            damping: (t.mass * t.stiffness).sqrt(),
            bottom_radius: t.rim_radius + 0.01,
            bottom_stiffness: 5. * t.stiffness,
        }
    }

    pub fn valid(&self) -> bool {
        if !self.design.valid() {
            return false;
        }
        let Some(full) = &self.parameters else {
            return true;
        };
        let v = full.vertical;
        let q_max = v.maximum_load / v.nominal_load;
        // Chrono permits a bottoming radius larger than the unloaded tire
        // radius, as in the distributed VW data. Keep that preload.
        v.maximum_load.is_finite()
            && v.maximum_load > 0.
            && v.stiffness[1].is_finite()
            && v.damping >= 0.
            && v.bottom_radius > 0.
            && v.bottom_radius.is_finite()
            && v.bottom_stiffness > 0.
            && v.bottom_stiffness.is_finite()
            && q_max.is_finite()
            && q_max > 0.
            && full.pattern.valid(q_max)
    }

    pub(crate) fn write_parameters(&self, w: &mut Writer) -> Option<()> {
        let Some(full) = &self.parameters else {
            return Some(());
        };
        let v = full.vertical;
        for x in [
            v.maximum_load,
            v.stiffness[1],
            v.damping,
            v.bottom_radius,
            v.bottom_stiffness,
        ] {
            w.f64(x)?;
        }
        let p = &full.pattern;
        for axis in [&p.x, &p.y] {
            for [a, b] in [
                axis.slope,
                axis.peak,
                axis.sliding,
                axis.peak_slip,
                axis.sliding_slip,
            ] {
                w.f64(a)?;
                w.f64(b)?;
            }
        }
        for [a, b] in [p.trail, p.zero, p.end] {
            w.f64(a)?;
            w.f64(b)?;
        }
        Some(())
    }

    pub(crate) fn read_parameters(design: TMeasyTire, r: &mut Reader<'_>) -> Option<Self> {
        let vertical = TMeasyVertical {
            nominal_load: design.nominal_load,
            maximum_load: r.f64()?,
            stiffness: [design.stiffness, r.f64()?],
            damping: r.f64()?,
            bottom_radius: r.f64()?,
            bottom_stiffness: r.f64()?,
        };
        let mut pair = || Some([r.f64()?, r.f64()?]);
        let mut axis = || {
            Some(Axis {
                slope: pair()?,
                peak: pair()?,
                sliding: pair()?,
                peak_slip: pair()?,
                sliding_slip: pair()?,
            })
        };
        let pattern = Pattern {
            x: axis()?,
            y: axis()?,
            trail: pair()?,
            zero: pair()?,
            end: pair()?,
        };
        Self::full(design, vertical, pattern)
    }
}

impl Pattern {
    fn valid(&self, q_max: f64) -> bool {
        // Check the linearly interpolated transition slips at the ends of
        // the supported load range. Equal peak and sliding slips make the
        // connecting parabolas singular. The trail's zero slip is a divisor.
        for q in [0., 1., 2., q_max] {
            let linear = |[x, y]: [f64; 2]| x + (y - x) * (q - 1.);
            let zero = linear(self.zero);
            if zero <= 0.
                || !zero.is_finite()
                || !linear(self.end).is_finite()
                || !linear(self.trail).is_finite()
            {
                return false;
            }
            for axis in [&self.x, &self.y] {
                let peak = linear(axis.peak_slip);
                let slide = linear(axis.sliding_slip);
                if peak <= 0. || slide <= peak || !slide.is_finite() {
                    return false;
                }
                for [x, y] in [axis.slope, axis.peak, axis.sliding] {
                    let coefficient = 2. * x - 0.5 * y - (x - 0.5 * y) * q;
                    if coefficient <= 0.
                        || !coefficient.is_finite()
                        || !(coefficient * q).is_finite()
                    {
                        return false;
                    }
                }
            }
        }
        true
    }
}

// Least-squares fit of F(d) = a*d + b*d² with no constant term. Givens
// rotations triangularize the two columns as rows arrive without squaring
// the condition number or allocating a second copy of the spring table.
fn fit_spring(rows: &[[f64; 2]]) -> Option<[f64; 2]> {
    let (mut r11, mut r12, mut r22) = (0_f64, 0_f64, 0_f64);
    let (mut f1, mut f2) = (0., 0.);
    for &[depth, load] in rows {
        if depth < 0. || load < 0. {
            return None;
        }
        if depth == 0. {
            continue;
        }
        let norm = crate::math::hypot(r11, depth);
        let (c, s) = (r11 / norm, depth / norm);
        let square = depth * depth;
        let x = c * square - s * r12;
        let y = c * load - s * f1;
        r11 = norm;
        r12 = c * r12 + s * square;
        f1 = c * f1 + s * load;
        if x != 0. {
            let norm = crate::math::hypot(r22, x);
            f2 = (r22 / norm) * f2 + (x / norm) * y;
            r22 = norm;
        }
    }
    if r22 <= 32. * f64::EPSILON * r11.max(r12.abs()) {
        return None;
    }
    let b = f2 / r22;
    let a = (f1 - r12 * b) / r11;
    (a.is_finite() && b.is_finite()).then_some([a, b])
}
