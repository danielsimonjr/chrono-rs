//! A small model-exchange unit with an integer input, an integer output, a text and a vector, for
//! the accessors of `ChExternalFmu` that the Van der Pol demo units have no variables for.
use super::{
    Causality as C, Exporter, Family, FamilyKind, Initial, Value, Variability as V, Version,
};
use crate::fmi2::units::Model;

/// A cable on a drum: the length `x` (m) grows with `der(x) = gear u + offset.x + 2 offset.y + 3 offset.z`
/// (m/s), where the integer `gear`, `u` (m/s) and the vector `offset` (m/s) are inputs. The output
/// `turns` is `2 gear + 1` after each evaluation of the derivative; `label` is a text without effect.
#[derive(Clone, Debug)]
pub struct Winch {
    version: Version,
    x: f64,
    u: f64,
    offset: [f64; 3],
    gear: i64,
    turns: i64,
    label: String,
}

impl Winch {
    /// The unit of `version` with `x = 0.5`, `gear = 3` and no input.
    pub fn new(version: Version) -> Self {
        Self {
            version,
            x: 0.5,
            u: 0.,
            offset: [0.; 3],
            gear: 3,
            turns: 0,
            label: "winch".into(),
        }
    }

    fn rate(&self) -> f64 {
        let [x, y, z] = self.offset;
        self.gear as f64 * self.u + x + 2. * y + 3. * z
    }

    fn component(name: &str) -> Option<usize> {
        let names = FamilyKind::Vector.components("offset");
        names.iter().position(|n| n == name)
    }
}

impl Model for Winch {
    fn table(&self) -> Result<Exporter, String> {
        let name = match self.version {
            Version::Fmi2 => "FMU2me_winch",
            Version::Fmi3 => "FMU3me_winch",
        };
        let real = Value::Real;
        let exact = Some(Initial::Exact);
        let mut e = Exporter::new(self.version, name, "", false, true);
        let text = Value::Text(self.label.clone());
        let (gear, turns) = (Value::Integer(self.gear), Value::Integer(self.turns));
        e.add("gear", gear, "1", "ratio", C::Input, V::Discrete, None)?;
        e.add(
            "turns",
            turns,
            "1",
            "counter",
            C::Output,
            V::Discrete,
            exact,
        )?;
        e.add("label", text, "1", "name", C::Parameter, V::Fixed, exact)?;
        e.add(
            "x",
            real(self.x),
            "m",
            "length",
            C::Output,
            V::Continuous,
            exact,
        )?;
        let calculated = Some(Initial::Calculated);
        let rate = real(self.rate());
        e.add(
            "der(x)",
            rate,
            "m/s",
            "rate",
            C::Local,
            V::Continuous,
            calculated,
        )?;
        e.add(
            "u",
            real(self.u),
            "m/s",
            "speed",
            C::Input,
            V::Continuous,
            None,
        )?;
        let offset = Family::Vector(self.offset);
        e.add_family(
            &offset,
            "offset",
            "m/s",
            "m/s2",
            "offset",
            C::Input,
            V::Continuous,
            None,
        )?;
        e.declare_derivative("der(x)", "x", &["u", "offset", "gear"])?;
        Ok(e)
    }

    fn get(&self, name: &str) -> Option<Value> {
        Some(match name {
            "time" => Value::Real(0.),
            "gear" => Value::Integer(self.gear),
            "turns" => Value::Integer(self.turns),
            "label" => Value::Text(self.label.clone()),
            "x" => Value::Real(self.x),
            "der(x)" => Value::Real(self.rate()),
            "u" => Value::Real(self.u),
            _ => Value::Real(self.offset[Self::component(name)?]),
        })
    }

    fn set(&mut self, name: &str, value: Value) -> Option<()> {
        match (name, value) {
            ("gear", Value::Integer(n)) => self.gear = i64::from(i32::try_from(n).ok()?),
            ("label", Value::Text(t)) => self.label = t,
            ("x", Value::Real(x)) if x.is_finite() => self.x = x,
            ("u", Value::Real(x)) if x.is_finite() => self.u = x,
            (n, Value::Real(x)) if x.is_finite() => self.offset[Self::component(n)?] = x,
            _ => return None,
        }
        Some(())
    }

    fn initialize(&mut self) -> Option<()> {
        Some(())
    }

    fn synchronize(&mut self, _time: f64) {}

    fn outputs(&mut self) {
        self.turns = 2 * self.gear + 1;
    }

    fn advance(&mut self, _time: &mut f64, _current: f64, _interval: f64) -> Option<()> {
        None
    }

    fn states(&self) -> Vec<f64> {
        vec![self.x]
    }

    fn set_states(&mut self, x: &[f64]) -> Option<()> {
        self.x = *x.first()?;
        Some(())
    }

    fn derivatives(&mut self) -> Vec<f64> {
        vec![self.rate()]
    }
}
