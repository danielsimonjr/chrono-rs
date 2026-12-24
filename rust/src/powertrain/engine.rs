//! JSON engine models following ChEngineSimple and ChEngineSimpleMap.
use super::{EngineTemplate, SimpleEngine};
use crate::{shaft::lookup, vehicle_json::Object};
use std::f64::consts::TAU;

pub(super) const RPM_TO_RAD_S: f64 = TAU / 60.;

#[derive(Clone, Debug, PartialEq)]
pub enum EngineModel {
    Simple(SimpleEngine),
    Map(EngineMap),
}

/// Validated zero- and full-throttle curves with speeds stored in rad/s.
#[derive(Clone, Debug, PartialEq)]
pub struct EngineMap {
    max_speed: f64,
    zero: Vec<[f64; 2]>,
    full: Vec<[f64; 2]>,
}

pub(super) fn curve(pairs: &[[f64; 2]]) -> Option<Vec<[f64; 2]>> {
    if pairs.is_empty() {
        return None;
    }
    let mut map = Vec::new();
    map.try_reserve_exact(pairs.len()).ok()?;
    let mut previous = f64::NEG_INFINITY;
    for &[rpm, torque] in pairs {
        let speed = rpm * RPM_TO_RAD_S;
        if speed <= previous {
            return None;
        }
        map.push([speed, torque]);
        previous = speed;
    }
    Some(map)
}

impl EngineMap {
    /// `ChEngineSimpleMap::GetMaxEngineSpeed` in rad/s.
    pub fn max_engine_speed(&self) -> f64 {
        self.max_speed
    }

    /// `ChEngineSimpleMap::SetEngineTorqueMaps`: the knots (speed in rad/s,
    /// torque in N·m) at zero and at full throttle.
    pub fn torque_maps(&self) -> [&[[f64; 2]]; 2] {
        [&self.zero, &self.full]
    }
}

impl EngineModel {
    /// `GetTemplateName` of the engine class.
    pub fn template(&self) -> EngineTemplate {
        match self {
            Self::Simple(_) => EngineTemplate::Simple,
            Self::Map(_) => EngineTemplate::SimpleMap,
        }
    }

    /// Parse an EngineSimple description (rad/s) or EngineSimpleMap
    /// description (RPM). Map knots must have strictly increasing speeds.
    pub fn from_json(text: &str) -> Option<Self> {
        let fields = Object::parse_tabulated(text)?;
        match fields.part()? {
            ("Engine", "EngineSimple") => Some(Self::Simple(SimpleEngine::new(
                fields.number("Maximum Engine Torque")?,
                fields.number("Maximum Engine Power")?,
                fields.number("Maximum Engine Speed")?,
            )?)),
            ("Engine", "EngineSimpleMap") => {
                let max_speed = fields.number("Maximal Engine Speed RPM")? * RPM_TO_RAD_S;
                if max_speed <= 0. {
                    return None;
                }
                Some(Self::Map(EngineMap {
                    max_speed,
                    zero: curve(fields.pairs("Map Zero Throttle")?)?,
                    full: curve(fields.pairs("Map Full Throttle")?)?,
                }))
            }
            _ => None,
        }
    }

    /// `GetMotorSpeed` after a Synchronize with `speed` in rad/s: the speed
    /// as given for ChEngineSimple, clamped to zero and the maximum engine
    /// speed for ChEngineSimpleMap.
    pub fn reported_speed(&self, speed: f64) -> f64 {
        match self {
            Self::Simple(_) => speed,
            Self::Map(map) => speed.clamp(0., map.max_speed),
        }
    }

    /// Output torque in N·m at a shaft speed in rad/s and a throttle
    /// fraction between zero and one. Map engines clamp speed to the
    /// operating range before sampling each curve independently.
    pub fn torque(&self, speed: f64, throttle: f64) -> Option<f64> {
        if !speed.is_finite() || !(0.0..=1.0).contains(&throttle) {
            return None;
        }
        let torque = match self {
            Self::Simple(engine) => engine.torque(speed, throttle),
            Self::Map(map) => {
                let speed = speed.clamp(0., map.max_speed);
                let zero = lookup(&map.zero, speed);
                let full = lookup(&map.full, speed);
                (1. - throttle) * zero + throttle * full
            }
        };
        torque.is_finite().then_some(torque)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    const SIMPLE: &str =
        include_str!("../../../data/vehicle/hmmwv/powertrain/HMMWV_EngineSimple.json");
    const MAP: &str =
        include_str!("../../../data/vehicle/hmmwv/powertrain/HMMWV_EngineSimpleMap.json");

    #[test]
    fn simple_engine_limits_are_already_in_radians_per_second() {
        let engine = EngineModel::from_json(SIMPLE).unwrap();
        assert_eq!(engine.torque(-10., 0.5), Some(165.));
        assert_eq!(engine.torque(2000., 0.5), Some(27.5));
        assert_eq!(engine.torque(10000., 1.), Some(0.));
    }

    #[test]
    fn map_clamps_before_sampling_independent_curves_and_blending() {
        let engine = EngineModel::from_json(MAP).unwrap();
        let check = |rpm, throttle, expected: f64| {
            let result = engine.torque(rpm * RPM_TO_RAD_S, throttle).unwrap();
            assert!((result - expected).abs() < 1e-10);
        };
        // At zero RPM the full-throttle curve lies between -100 and 800 RPM.
        check(-200., 1., 300. + 82. / 9.);
        check(1500., 0., -60.);
        check(1500., 1., 789.);
        check(1500., 0.25, 152.25);
        // The 2600 RPM limit lies midway between the final two full-load knots.
        check(3000., 1., 79.);
        check(3000., 0., -82.);
    }

    #[test]
    fn rejects_invalid_maps_and_commands() {
        for description in [
            SIMPLE.replace("330", "-330"),
            MAP.replace("2600", "0"),
            MAP.replace("Map Full Throttle", "Unknown"),
            MAP.replace("[ 900,", "[ 800,"),
            MAP.replace("[ 900,", "[ 700,"),
            MAP.replace(r#""Engine""#, r#""Transmission""#),
        ] {
            assert!(EngineModel::from_json(&description).is_none());
        }
        assert!(curve(&[]).is_none());
        for text in [SIMPLE, MAP] {
            let engine = EngineModel::from_json(text).unwrap();
            for bad in [-0.1, 1.01, f64::NAN] {
                assert!(engine.torque(1., bad).is_none());
            }
            assert!(engine.torque(f64::INFINITY, 0.).is_none());
        }
    }
}
