//! The rotational spring and damper torque functors of
//! `chrono/utils/ChForceFunctors.h` that drive a ChLinkRSDA: linear and
//! tabulated springs and dampers, and their sums. Angles are in radians,
//! angular speeds in rad/s and torques in N·m; a positive torque opens the
//! angle. Tables are ChFunctionInterp ([Interpolator]) without
//! extrapolation, so the nearest end holds outside them. Rejected input
//! returns None and leaves the functor unchanged.
use crate::{functions::Interpolator, json::Value};

/// One ChLinkRSDA::TorqueFunctor of ChForceFunctors.h.
#[derive(Clone, Debug)]
pub enum TorqueFunctor {
    /// LinearSpringTorque: `P - k (angle - rest)`.
    LinearSpring { k: f64, preload: f64 },
    /// NonlinearSpringTorque: `P - K(angle - rest)` from a table.
    NonlinearSpring { k: Interpolator, preload: f64 },
    /// LinearDamperTorque: `-c vel`.
    LinearDamper { c: f64 },
    /// NonlinearDamperTorque: `-C(vel)` from a table.
    NonlinearDamper { c: Interpolator },
    /// LinearSpringDamperTorque: `P - k (angle - rest) - c vel`.
    LinearSpringDamper { k: f64, c: f64, preload: f64 },
    /// NonlinearSpringDamperTorque: `P - K(angle - rest) - C(vel)`.
    NonlinearSpringDamper {
        k: Interpolator,
        c: Interpolator,
        preload: f64,
    },
}

fn table(points: &[(f64, f64)]) -> Option<Interpolator> {
    let mut t = Interpolator::default();
    for &(x, y) in points {
        // ChFunctionInterp::AddPoint without overwrite throws on a repeated
        // abscissa; the port refuses the whole table.
        t.add_point(x, y, false)?;
    }
    Some(t)
}

fn finite(values: &[f64]) -> bool {
    values.iter().all(|v| v.is_finite())
}

fn table_json(t: &Interpolator) -> Value {
    Value::Array(
        t.table()
            .iter()
            .map(|&(x, y)| Value::Array(vec![Value::Float(x), Value::Float(y)]))
            .collect(),
    )
}

impl TorqueFunctor {
    /// LinearSpringTorque(k, preload).
    pub fn linear_spring(k: f64, preload: f64) -> Option<Self> {
        finite(&[k, preload]).then_some(Self::LinearSpring { k, preload })
    }
    /// NonlinearSpringTorque(dataK, preload); an empty table gives zero.
    pub fn nonlinear_spring(points: &[(f64, f64)], preload: f64) -> Option<Self> {
        finite(&[preload]).then_some(())?;
        Some(Self::NonlinearSpring {
            k: table(points)?,
            preload,
        })
    }
    /// LinearDamperTorque(c).
    pub fn linear_damper(c: f64) -> Option<Self> {
        finite(&[c]).then_some(Self::LinearDamper { c })
    }
    /// NonlinearDamperTorque(dataC); an empty table gives zero.
    pub fn nonlinear_damper(points: &[(f64, f64)]) -> Option<Self> {
        Some(Self::NonlinearDamper { c: table(points)? })
    }
    /// LinearSpringDamperTorque(k, c, preload).
    pub fn linear_spring_damper(k: f64, c: f64, preload: f64) -> Option<Self> {
        finite(&[k, c, preload]).then_some(Self::LinearSpringDamper { k, c, preload })
    }
    /// NonlinearSpringDamperTorque(dataK, dataC, preload).
    pub fn nonlinear_spring_damper(
        k: &[(f64, f64)],
        c: &[(f64, f64)],
        preload: f64,
    ) -> Option<Self> {
        finite(&[preload]).then_some(())?;
        Some(Self::NonlinearSpringDamper {
            k: table(k)?,
            c: table(c)?,
            preload,
        })
    }

    /// The C++ class name, as exportJSON writes it under "type".
    pub fn type_name(&self) -> &'static str {
        match self {
            Self::LinearSpring { .. } => "LinearSpringTorque",
            Self::NonlinearSpring { .. } => "NonlinearSpringTorque",
            Self::LinearDamper { .. } => "LinearDamperTorque",
            Self::NonlinearDamper { .. } => "NonlinearDamperTorque",
            Self::LinearSpringDamper { .. } => "LinearSpringDamperTorque",
            Self::NonlinearSpringDamper { .. } => "NonlinearSpringDamperTorque",
        }
    }

    /// evaluate(time, rest_angle, angle, vel, link): the time and the link
    /// do not enter any of these laws.
    pub fn evaluate(&self, _time: f64, rest_angle: f64, angle: f64, vel: f64) -> f64 {
        let x = angle - rest_angle;
        match self {
            Self::LinearSpring { k, preload } => preload - k * x,
            Self::NonlinearSpring { k, preload } => preload - k.get_val(x),
            Self::LinearDamper { c } => -c * vel,
            Self::NonlinearDamper { c } => -c.get_val(vel),
            Self::LinearSpringDamper { k, c, preload } => preload - k * x - c * vel,
            Self::NonlinearSpringDamper { k, c, preload } => {
                preload - k.get_val(x) - c.get_val(vel)
            }
        }
    }

    /// SetSpringCoefficient of the linear spring and spring-damper.
    pub fn set_spring_coefficient(&mut self, value: f64) -> Option<()> {
        match self {
            Self::LinearSpring { k, .. } | Self::LinearSpringDamper { k, .. }
                if value.is_finite() =>
            {
                *k = value
            }
            _ => return None,
        }
        Some(())
    }

    /// SetDampingCoefficient of the linear damper and spring-damper.
    pub fn set_damping_coefficient(&mut self, value: f64) -> Option<()> {
        match self {
            Self::LinearDamper { c } | Self::LinearSpringDamper { c, .. } if value.is_finite() => {
                *c = value
            }
            _ => return None,
        }
        Some(())
    }

    /// SetPreload of every functor with a spring.
    pub fn set_preload(&mut self, value: f64) -> Option<()> {
        match self {
            Self::LinearSpring { preload, .. }
            | Self::NonlinearSpring { preload, .. }
            | Self::LinearSpringDamper { preload, .. }
            | Self::NonlinearSpringDamper { preload, .. }
                if value.is_finite() =>
            {
                *preload = value
            }
            _ => return None,
        }
        Some(())
    }

    /// add_pointK of the tabulated springs. A repeated abscissa, which C++
    /// rejects with an exception, returns None.
    pub fn add_point_k(&mut self, x: f64, y: f64) -> Option<()> {
        match self {
            Self::NonlinearSpring { k, .. } | Self::NonlinearSpringDamper { k, .. } => {
                k.add_point(x, y, false)
            }
            _ => None,
        }
    }

    /// add_pointC of the tabulated dampers.
    pub fn add_point_c(&mut self, x: f64, y: f64) -> Option<()> {
        match self {
            Self::NonlinearDamper { c } | Self::NonlinearSpringDamper { c, .. } => {
                c.add_point(x, y, false)
            }
            _ => None,
        }
    }

    /// exportJSON: the members in the order of the C++ class.
    pub fn to_json(&self) -> Value {
        let mut fields = vec![("type", Value::Str(self.type_name().to_owned()))];
        match self {
            Self::LinearSpring { k, preload } => {
                fields.push(("spring coefficient", Value::Float(*k)));
                fields.push(("preload", Value::Float(*preload)));
            }
            Self::NonlinearSpring { k, preload } => {
                fields.push(("spring curve data", table_json(k)));
                fields.push(("preload", Value::Float(*preload)));
            }
            Self::LinearDamper { c } => fields.push(("damping coefficient", Value::Float(*c))),
            Self::NonlinearDamper { c } => fields.push(("damping curve data", table_json(c))),
            Self::LinearSpringDamper { k, c, preload } => {
                fields.push(("spring coefficient", Value::Float(*k)));
                fields.push(("damping coefficient", Value::Float(*c)));
                fields.push(("preload", Value::Float(*preload)));
            }
            Self::NonlinearSpringDamper { k, c, preload } => {
                fields.push(("spring curve data", table_json(k)));
                fields.push(("damping curve data", table_json(c)));
                fields.push(("preload", Value::Float(*preload)));
            }
        }
        Value::object(fields)
    }

    /// exportJSON written as the compact rapidjson Writer does: each double
    /// laid out by rapidjson's Prettify. The digits are the shortest
    /// round-trip ones; rapidjson's Grisu2 now and then writes a longer form
    /// of the same double (1.2499999999999999e22 for 1.25e22), so a text can
    /// differ in such digits while every value is the same.
    pub fn export_json(&self) -> String {
        fn write(v: &Value, out: &mut String) {
            match v {
                Value::Float(x) => out.push_str(&rapidjson_double(*x)),
                Value::Str(s) => {
                    out.push('"');
                    out.push_str(s);
                    out.push('"');
                }
                Value::Array(items) => {
                    out.push('[');
                    for (i, item) in items.iter().enumerate() {
                        if i > 0 {
                            out.push(',');
                        }
                        write(item, out);
                    }
                    out.push(']');
                }
                Value::Object(fields) => {
                    out.push('{');
                    for (i, (key, value)) in fields.iter().enumerate() {
                        if i > 0 {
                            out.push(',');
                        }
                        out.push('"');
                        out.push_str(key);
                        out.push_str("\":");
                        write(value, out);
                    }
                    out.push('}');
                }
                other => other.write(out),
            }
        }
        let mut out = String::new();
        write(&self.to_json(), &mut out);
        out
    }
}

/// A finite double as the rapidjson Writer prints it (Grisu shortest
/// digits, then Prettify): decimal notation with `.0` for integers up to
/// 21 digits, `0.000ddd` down to 1e-6, else `d.ddde-7` style exponents
/// without a plus sign.
pub fn rapidjson_double(x: f64) -> String {
    if x == 0.0 {
        return if x.is_sign_negative() { "-0.0" } else { "0.0" }.to_owned();
    }
    let sci = format!("{:e}", x.abs());
    let (mantissa, exp) = sci.split_once('e').expect("exponent form");
    let digits: String = mantissa.chars().filter(|c| *c != '.').collect();
    let length = digits.len() as i32;
    // Value = digits x 10^k, and kk = length + k is the decimal point.
    let kk = exp.parse::<i32>().expect("exponent") + 1;
    let k = kk - length;
    let mut out = String::from(if x < 0.0 { "-" } else { "" });
    if 0 <= k && kk <= 21 {
        out.push_str(&digits);
        out.extend(std::iter::repeat_n('0', k as usize));
        out.push_str(".0");
    } else if 0 < kk && kk <= 21 {
        out.push_str(&digits[..kk as usize]);
        out.push('.');
        out.push_str(&digits[kk as usize..]);
    } else if -6 < kk && kk <= 0 {
        out.push_str("0.");
        out.extend(std::iter::repeat_n('0', (-kk) as usize));
        out.push_str(&digits);
    } else {
        out.push_str(&digits[..1]);
        if length > 1 {
            out.push('.');
            out.push_str(&digits[1..]);
        }
        out.push('e');
        out.push_str(&(kk - 1).to_string());
    }
    out
}
