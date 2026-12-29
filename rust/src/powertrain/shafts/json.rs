//! Chrono EngineShafts with AutomaticTransmissionShafts or ManualTransmissionShafts.
use super::{Connection, ShaftPowertrainSpec};
use crate::{
    powertrain::engine::{curve, RPM_TO_RAD_S},
    vehicle_json::Object,
};

fn inertia(fields: &Object, key: &str) -> Option<f64> {
    fields.number(key).filter(|v| *v > 0.)
}

impl ShaftPowertrainSpec {
    /// Keep the engine and transmission inertias of the motor shaft and block
    /// apart: [Self::install] adds them, [Self::install_assembly] gives each
    /// component its own shafts. Convert engine speeds and shift thresholds from RPM to rad/s.
    /// The torque converter maps use speed ratios and require no rescaling.
    pub fn from_json(engine: &str, transmission: &str) -> Option<Self> {
        let e = ShaftEngine::parse(engine)?;
        let t = ShaftTransmission::parse(transmission)?;
        let spec = Self {
            motor_inertias: [e.motor, t.motor],
            block_inertias: [e.block, t.block],
            input_inertia: t.input,
            drive_inertia: t.drive,
            torque: e.torque,
            losses: e.losses,
            forward: t.forward,
            reverse: t.reverse,
            connection: t.connection,
            block_axis: crate::math::Vec3::X,
        };
        spec.valid().then_some(spec)
    }
}

pub(super) struct ShaftEngine {
    pub motor: f64,
    pub block: f64,
    pub torque: Vec<[f64; 2]>,
    pub losses: Vec<[f64; 2]>,
}
impl ShaftEngine {
    pub fn parse(engine: &str) -> Option<Self> {
        let engine = Object::parse_tabulated(engine)?;
        if engine.part()? != ("Engine", "EngineShafts") {
            return None;
        }
        Some(Self {
            motor: inertia(&engine, "Motorshaft Inertia")?,
            block: inertia(&engine, "Motor Block Inertia")?,
            torque: curve(engine.pairs("Torque Map")?)?,
            losses: curve(engine.pairs("Losses Map")?)?,
        })
    }
}

pub(super) struct ShaftTransmission {
    pub motor: f64,
    pub block: f64,
    pub input: f64,
    pub drive: f64,
    pub forward: Vec<f64>,
    pub reverse: f64,
    pub connection: Connection,
}
impl ShaftTransmission {
    pub fn parse(transmission: &str) -> Option<Self> {
        let transmission = Object::parse_tabulated(transmission)?;
        let gearbox = transmission.object("Gear Box")?;
        let connection = match transmission.part()? {
            ("Transmission", "AutomaticTransmissionShafts") => {
                let converter = transmission.object("Torque Converter")?;
                Connection::Automatic {
                    capacity: converter.pairs("Capacity Factor Map")?.to_vec(),
                    torque_ratio: converter.pairs("Torque Ratio Map")?.to_vec(),
                    downshift: gearbox.number("Downshift RPM")? * RPM_TO_RAD_S,
                    upshift: gearbox.number("Upshift RPM")? * RPM_TO_RAD_S,
                    latency: gearbox.number_or("Shift Latency", 0.5)?,
                }
            }
            ("Transmission", "ManualTransmissionShafts") => Connection::Manual {
                limit: transmission.number_or("Clutch Torque Limit", 500.)?,
            },
            _ => return None,
        };
        let t = Self {
            motor: inertia(&transmission, "Motorshaft Inertia")?,
            block: inertia(&transmission, "Transmission Block Inertia")?,
            input: inertia(&transmission, "Input Shaft Inertia")?,
            drive: inertia(&transmission, "Driveshaft Inertia")?,
            forward: gearbox.numbers("Forward Gear Ratios")?.to_vec(),
            reverse: gearbox.number("Reverse Gear Ratio")?,
            connection,
        };
        t.connection.valid(&t.forward, t.reverse).then_some(t)
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    const ENGINE: &str =
        include_str!("../../../../data/vehicle/hmmwv/powertrain/HMMWV_EngineShafts.json");
    const AUTO: &str = include_str!(
        "../../../../data/vehicle/hmmwv/powertrain/HMMWV_AutomaticTransmissionShafts.json"
    );
    const MANUAL: &str =
        include_str!("../../../../data/vehicle/audi/json/audi_ManualTransmissionShafts.json");

    #[test]
    fn combines_inertias_and_converts_only_engine_and_shift_speeds() {
        let spec = ShaftPowertrainSpec::from_json(ENGINE, AUTO).unwrap();
        assert_eq!(
            [
                spec.motor_inertias[0] + spec.motor_inertias[1],
                spec.block_inertias[0] + spec.block_inertias[1],
                spec.input_inertia,
                spec.drive_inertia
            ],
            [1.6, 21., 0.3, 0.5]
        );
        assert_eq!(spec.torque[0], [-100. * RPM_TO_RAD_S, 300.]);
        assert_eq!(spec.losses[2], [50. * RPM_TO_RAD_S, -30.]);
        assert_eq!(spec.forward, [0.2, 0.4, 0.8]);
        assert_eq!(spec.reverse, -0.1);
        let Connection::Automatic {
            capacity,
            torque_ratio,
            downshift,
            upshift,
            latency,
        } = spec.connection
        else {
            panic!()
        };
        assert_eq!(capacity[1], [0.25, 15.]);
        assert_eq!(torque_ratio[1], [0.25, 1.8]);
        assert_eq!(downshift, 1200. * RPM_TO_RAD_S);
        assert_eq!(upshift, 2500. * RPM_TO_RAD_S);
        assert_eq!(latency, 1.);
    }

    #[test]
    fn transmission_defaults_apply_only_when_absent() {
        let auto = AUTO.replace("Shift Latency", "Other");
        let spec = ShaftPowertrainSpec::from_json(ENGINE, &auto).unwrap();
        assert!(matches!(
            spec.connection,
            Connection::Automatic { latency: 0.5, .. }
        ));
        for (text, expected) in [
            (MANUAL.to_owned(), 400.),
            (MANUAL.replace("Clutch Torque Limit", "Other"), 500.),
        ] {
            let spec = ShaftPowertrainSpec::from_json(ENGINE, &text).unwrap();
            let Connection::Manual { limit } = spec.connection else {
                panic!()
            };
            assert_eq!(limit, expected);
        }
        let invalid = MANUAL.replace("400,", r#""400","#);
        assert!(ShaftPowertrainSpec::from_json(ENGINE, &invalid).is_none());
    }

    #[test]
    fn rejects_invalid_components_even_when_their_sums_are_positive() {
        for engine in [
            ENGINE.replace("EngineShafts", "EngineSimpleMap"),
            ENGINE.replace("1.1,", "-0.1,"),
            ENGINE.replace("10.5,", "0,"),
            ENGINE.replace("Losses Map", "Losses"),
            ENGINE.replace("[ 800, 382 ]", "[ -100, 382 ]"),
        ] {
            assert!(
                ShaftPowertrainSpec::from_json(&engine, AUTO).is_none(),
                "{engine}"
            );
        }
        for transmission in [
            AUTO.replace(
                "AutomaticTransmissionShafts",
                "AutomaticTransmissionSimpleMap",
            ),
            AUTO.replace("10.5,", "-1,"),
            AUTO.replace("0.5, // connection to engine", "0, // connection to engine"),
            AUTO.replace("0.3,", "0,"),
            AUTO.replace(
                "0.5, // connection to driveline",
                "0, // connection to driveline",
            ),
            AUTO.replace("Capacity Factor Map", "Capacity"),
            AUTO.replace("2500,", "1000,"),
            AUTO.replace("0.2, 0.4", "0.2, -0.4"),
            AUTO.replace(r#""Shift Latency": 1.0"#, r#""Shift Latency": "1.0""#),
        ] {
            assert!(
                ShaftPowertrainSpec::from_json(ENGINE, &transmission).is_none(),
                "{transmission}"
            );
        }
    }
}
