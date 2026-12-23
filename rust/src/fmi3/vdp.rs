//! The Van der Pol model-exchange FMUs of the Chrono::FMI demos
//! (`src/demos/fmi/modex/fmu2_vdp` and `fmu3_vdp`, `FMU2me_vdp` and `FMU3me_vdp`), as
//! [Model]s of the FMI unit life cycle: `x'' = mu (1 - x²) x' - x + u`.
use super::{Causality as C, Exporter, Initial, Value, Variability as V, Version};
use crate::fmi2::units::Model;

/// The demo unit: states `x`, `v` (`der(x)` is an alias of `v`), the parameter `mu`, the
/// continuous input `u` and the local `der(v)`, which the post-step callback
/// `calcAcceleration` sets to `mu (1 - x²) v - x` without `u`, as the C++ does; the
/// derivatives of `getDerivativesIMPL` include `u`. All quantities are dimensionless.
#[derive(Clone, Debug)]
pub struct VanDerPol {
    version: Version,
    q: [f64; 2],
    a: f64,
    u: f64,
    mu: f64,
}

impl VanDerPol {
    /// The unit of `version` with the constructor values `x = 2`, `v = 0`, `mu = 1`, `u = 0`.
    /// `der(v)` starts at 0; the C++ leaves it uninitialized until the first derivatives.
    pub fn new(version: Version) -> Self {
        Self {
            version,
            q: [2., 0.],
            a: 0.,
            u: 0.,
            mu: 1.,
        }
    }
}

impl Model for VanDerPol {
    fn table(&self) -> Result<Exporter, String> {
        let name = match self.version {
            Version::Fmi2 => "FMU2me_vdp",
            Version::Fmi3 => "FMU3me_vdp",
        };
        let mut e = Exporter::new(self.version, name, "", false, true);
        e.add(
            "mu",
            Value::Real(self.mu),
            "1",
            "VDP parameter",
            C::Parameter,
            V::Fixed,
            None,
        )?;
        e.add(
            "x",
            Value::Real(self.q[0]),
            "1",
            "state",
            C::Output,
            V::Continuous,
            Some(Initial::Exact),
        )?;
        e.add(
            "der(x)",
            Value::Real(self.q[1]),
            "1",
            "1st state derivative",
            C::Local,
            V::Continuous,
            Some(Initial::Calculated),
        )?;
        e.add(
            "v",
            Value::Real(self.q[1]),
            "1",
            "derivative",
            C::Output,
            V::Continuous,
            Some(Initial::Exact),
        )?;
        e.add(
            "der(v)",
            Value::Real(self.a),
            "1",
            "2nd state derivative",
            C::Local,
            V::Continuous,
            Some(Initial::Calculated),
        )?;
        e.add(
            "u",
            Value::Real(self.u),
            "1",
            "forcing term",
            C::Input,
            V::Continuous,
            None,
        )?;
        e.declare_derivative("der(x)", "x", &["v"])?;
        e.declare_derivative("der(v)", "v", &["x", "v", "mu"])?;
        e.declare_dependencies("der(x)", &["v"])?;
        e.declare_dependencies("der(v)", &["x", "v", "mu"])?;
        Ok(e)
    }

    fn get(&self, name: &str) -> Option<Value> {
        let x = match name {
            "time" => 0.,
            "mu" => self.mu,
            "x" => self.q[0],
            "der(x)" | "v" => self.q[1],
            "der(v)" => self.a,
            "u" => self.u,
            _ => return None,
        };
        Some(Value::Real(x))
    }

    fn set(&mut self, name: &str, value: Value) -> Option<()> {
        let Value::Real(x) = value else { return None };
        if !x.is_finite() {
            return None;
        }
        match name {
            "mu" => self.mu = x,
            "x" => self.q[0] = x,
            "der(x)" | "v" => self.q[1] = x,
            "der(v)" => self.a = x,
            "u" => self.u = x,
            _ => return None,
        }
        Some(())
    }

    fn initialize(&mut self) -> Option<()> {
        Some(())
    }

    fn synchronize(&mut self, _time: f64) {}

    /// `calcAcceleration`.
    fn outputs(&mut self) {
        self.a = self.mu * (1. - self.q[0] * self.q[0]) * self.q[1] - self.q[0];
    }

    fn advance(&mut self, _time: &mut f64, _current: f64, _interval: f64) -> Option<()> {
        None
    }

    fn states(&self) -> Vec<f64> {
        self.q.to_vec()
    }

    fn set_states(&mut self, x: &[f64]) -> Option<()> {
        self.q.copy_from_slice(x.get(..2)?);
        Some(())
    }

    /// `getDerivativesIMPL`.
    fn derivatives(&mut self) -> Vec<f64> {
        vec![
            self.q[1],
            self.mu * (1. - self.q[0] * self.q[0]) * self.q[1] - self.q[0] + self.u,
        ]
    }
}
