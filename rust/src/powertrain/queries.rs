//! The queries that `ChEngine` and `ChTransmission` and their concrete
//! classes answer after a step, gathered in one record for every Rust
//! powertrain: [crate::powertrain::ConfiguredPowertrain] (ChEngineSimple,
//! ChEngineSimpleMap, ChAutomaticTransmissionSimpleMap,
//! ChAutomaticTransmissionSimpleCVT) and
//! [crate::powertrain::ShaftPowertrainAssembly] (ChEngineShafts,
//! ChAutomaticTransmissionShafts, ChManualTransmissionShafts).
//! Speeds are in rad/s and torques in N·m.

/// `ChEngine::GetTemplateName` of the engine classes.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum EngineTemplate {
    /// `ChEngineShafts`.
    Shafts,
    /// `ChEngineSimple`.
    Simple,
    /// `ChEngineSimpleMap`.
    SimpleMap,
}

impl EngineTemplate {
    /// The string that `GetTemplateName` returns.
    pub fn template_name(self) -> &'static str {
        match self {
            Self::Shafts => "EngineShafts",
            Self::Simple => "EngineSimple",
            Self::SimpleMap => "EngineSimpleMap",
        }
    }
}

/// `ChTransmission::GetTemplateName` of the transmission classes.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum TransmissionTemplate {
    /// `ChAutomaticTransmissionShafts`.
    AutomaticShafts,
    /// `ChManualTransmissionShafts`.
    ManualShafts,
    /// `ChAutomaticTransmissionSimpleMap`.
    AutomaticSimpleMap,
    /// `ChAutomaticTransmissionSimpleCVT`.
    AutomaticSimpleCvt,
}

impl TransmissionTemplate {
    /// The string that `GetTemplateName` returns.
    pub fn template_name(self) -> &'static str {
        match self {
            Self::AutomaticShafts => "AutomaticTransmissionShafts",
            Self::ManualShafts => "ManualTransmissionShafts",
            Self::AutomaticSimpleMap => "AutomaticTransmissionSimpleMap",
            Self::AutomaticSimpleCvt => "AutomaticTransmissionSimpleCVT",
        }
    }

    /// `ChAutomaticTransmission::HasTorqueConverter`; None for a manual
    /// transmission, which has no such query.
    pub fn has_torque_converter(self) -> Option<bool> {
        match self {
            Self::AutomaticShafts => Some(true),
            Self::ManualShafts => None,
            Self::AutomaticSimpleMap | Self::AutomaticSimpleCvt => Some(false),
        }
    }

    /// `ChManualTransmission::HasClutch`; None for an automatic transmission.
    pub fn has_clutch(self) -> Option<bool> {
        (self == Self::ManualShafts).then_some(true)
    }
}

/// The torque converter queries of `ChAutomaticTransmission`; all zero for
/// the simple classes, which have no converter.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct ConverterQueries {
    /// `GetTorqueConverterSlippage`: one minus the turbine to pump speed ratio.
    pub slippage: f64,
    /// `GetTorqueConverterInputTorque`: the torque on the pump.
    pub input_torque: f64,
    /// `GetTorqueConverterOutputTorque`: the torque on the turbine.
    pub output_torque: f64,
    /// `GetTorqueConverterOutputSpeed`: the speed of the ingear shaft.
    pub output_speed: f64,
}

/// The state queries of an engine and transmission pair after the last
/// Synchronize (and step, for the shaft classes).
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct PowertrainQueries {
    /// `ChEngine::GetMotorSpeed`.
    pub motor_speed: f64,
    /// `ChEngine::GetOutputMotorshaftTorque`.
    pub motorshaft_torque: f64,
    /// `ChEngine::GetChassisReactionTorque`: zero for the simple engines.
    pub engine_reaction_torque: f64,
    /// The torque converter queries.
    pub converter: ConverterQueries,
    /// `ChTransmission::GetOutputDriveshaftTorque`.
    pub driveshaft_torque: f64,
    /// `ChTransmission::GetOutputMotorshaftSpeed`.
    pub motorshaft_speed: f64,
    /// `ChTransmission::GetChassisReactionTorque`: zero for the simple classes.
    pub transmission_reaction_torque: f64,
    /// `ChTransmission::GetCurrentGear`: −1 reverse, 0 neutral, 1 and up forward.
    pub gear: i32,
    /// `m_current_gear_ratio`: the ratio of the gear or of the CVT, the
    /// neutral ratio [crate::vehicle_core::NEUTRAL_GEAR_RATIO] in neutral.
    pub gear_ratio: f64,
}

/// Append a map as its knot count and then its (x, y) pairs.
pub(super) fn push_map(out: &mut Vec<f64>, map: &[[f64; 2]]) {
    out.push(map.len() as f64);
    out.extend(map.iter().flatten());
}

/// Append the reverse ratio, the forward gear count and the forward ratios.
pub(super) fn push_ratios(out: &mut Vec<f64>, forward: &[f64], reverse: f64) {
    out.push(reverse);
    out.push(forward.len() as f64);
    out.extend_from_slice(forward);
}
