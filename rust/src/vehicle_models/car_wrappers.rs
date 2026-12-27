//! The wrapper classes `sedan::Sedan`, `bmw::BMW_E90`, `artcar::ARTcar`, `gclass::G500`, `gator::Gator` and
//! `citybus::CityBus` for [super::wrapper::VehicleModel]. A wrapper without a setter for the driveline, steering,
//! engine or transmission builds its one class; only the default of such an option has a class here. A tire type that
//! the wrapper does not provide takes the tire class of its `default` case.
//!
//! The constructors that take a `ChSystem` start with other defaults for two classes: `G500(ChSystem*)` with simple
//! brakes and `CityBus(ChSystem*)` with rigid tires. The port has the defaults of the constructors without arguments.
use super::wrapper::{
    DriveKind, EngineKind, ModelClasses, ModelOptions, SteeringKind, TireKind, TransmissionKind,
    HMMWV_DEFAULTS,
};
use super::BrakeType::{Shafts, Simple};

type Tires = [(TireKind, &'static str); 10];

/// The class of each tire type; `other` is the class of the types that the wrapper does not provide.
const fn tires(
    rigid: &'static str,
    tmeasy: &'static str,
    tmsimple: &'static str,
    pac02: &'static str,
    other: &'static str,
) -> Tires {
    [
        (TireKind::Rigid, rigid),
        (TireKind::RigidMesh, rigid),
        (TireKind::Fiala, other),
        (TireKind::TMeasy, tmeasy),
        (TireKind::TMsimple, tmsimple),
        (TireKind::Pac89, other),
        (TireKind::Pac02, pac02),
        (TireKind::Ancf, other),
        (TireKind::Ancf4Lumped, other),
        (TireKind::Reissner, other),
    ]
}

const SEDAN_TIRES: Tires = tires(
    "Sedan_RigidTire",
    "Sedan_TMeasyTire",
    "Sedan_TMsimpleTire",
    "Sedan_Pac02Tire",
    "Sedan_TMsimpleTire",
);
const BMW_TIRES: Tires = tires(
    "BMW_E90_TMsimpleTireFront",
    "BMW_E90_TMeasyTireFront",
    "BMW_E90_TMsimpleTireFront",
    "BMW_E90_TMsimpleTireFront",
    "BMW_E90_TMsimpleTireFront",
);
const ARTCAR_TIRES: Tires = tires(
    "ARTcar_RigidTire",
    "ARTcar_TMeasyTire",
    "ARTcar_RigidTire",
    "ARTcar_RigidTire",
    "ARTcar_RigidTire",
);
const G500_TIRES: Tires = tires(
    "G500_RigidTire",
    "G500_TMeasyTireFront",
    "G500_TMeasyTireFront",
    "G500_TMeasyTireFront",
    "G500_TMeasyTireFront",
);
const CITYBUS_TIRES: Tires = tires(
    "CityBus_RigidTire",
    "CityBus_TMeasyTire",
    "CityBus_TMeasyTire",
    "CityBus_Pac02Tire",
    "CityBus_TMeasyTire",
);

/// The options that the six constructors share.
const DEFAULTS: ModelOptions = ModelOptions {
    drive: DriveKind::Rwd,
    steering: SteeringKind::RackPinion,
    engine: EngineKind::SimpleMap,
    transmission: TransmissionKind::AutomaticSimpleMap,
    ..HMMWV_DEFAULTS
};

pub const WRAPPERS: [ModelClasses; 6] = [
    ModelClasses {
        name: "Sedan",
        vehicles: &[
            (
                (DriveKind::Rwd, Simple, SteeringKind::RackPinion),
                "Sedan_Vehicle",
            ),
            (
                (DriveKind::Rwd, Shafts, SteeringKind::RackPinion),
                "Sedan_Vehicle_Shafts",
            ),
        ],
        engines: &[(EngineKind::SimpleMap, "Sedan_EngineSimpleMap")],
        transmissions: &[(
            TransmissionKind::AutomaticSimpleMap,
            "Sedan_AutomaticTransmissionSimpleMap",
        )],
        tires: &SEDAN_TIRES,
        defaults: DEFAULTS,
    },
    // BMW_E90_Vehicle builds shaft brakes for both brake types.
    ModelClasses {
        name: "BMW_E90",
        vehicles: &[
            (
                (DriveKind::Rwd, Simple, SteeringKind::RackPinion),
                "BMW_E90_Vehicle",
            ),
            (
                (DriveKind::Rwd, Shafts, SteeringKind::RackPinion),
                "BMW_E90_Vehicle",
            ),
        ],
        engines: &[(EngineKind::SimpleMap, "BMW_E90_EngineSimpleMap")],
        transmissions: &[(
            TransmissionKind::AutomaticSimpleMap,
            "BMW_E90_AutomaticTransmissionSimpleMap",
        )],
        tires: &BMW_TIRES,
        defaults: ModelOptions {
            tire: TireKind::TMeasy,
            ..DEFAULTS
        },
    },
    ModelClasses {
        name: "ARTcar",
        vehicles: &[(
            (DriveKind::Awd, Shafts, SteeringKind::PitmanArm),
            "ARTcar_Vehicle",
        )],
        engines: &[(EngineKind::SimpleMap, "ARTcar_EngineSimpleMap")],
        transmissions: &[(
            TransmissionKind::AutomaticSimpleMap,
            "ARTcar_AutomaticTransmissionSimpleMap",
        )],
        tires: &ARTCAR_TIRES,
        defaults: ModelOptions {
            drive: DriveKind::Awd,
            brake: Shafts,
            steering: SteeringKind::PitmanArm,
            tire: TireKind::TMeasy,
            ..DEFAULTS
        },
    },
    // The other engine and transmission types leave the G500 without a powertrain.
    ModelClasses {
        name: "G500",
        vehicles: &[
            (
                (DriveKind::Awd, Simple, SteeringKind::RotaryArm),
                "G500_Vehicle",
            ),
            (
                (DriveKind::Awd, Shafts, SteeringKind::RotaryArm),
                "G500_Vehicle_Shafts",
            ),
        ],
        engines: &[(EngineKind::SimpleMap, "G500_EngineSimpleMap")],
        transmissions: &[(
            TransmissionKind::AutomaticSimpleMap,
            "G500_AutomaticTransmissionSimpleMap",
        )],
        tires: &G500_TIRES,
        defaults: ModelOptions {
            drive: DriveKind::Awd,
            brake: Shafts,
            steering: SteeringKind::RotaryArm,
            ..DEFAULTS
        },
    },
    // The other tire types leave the wheels of the Gator without tires, and its Initialize then reads null tires. Every
    // driveline type except RWD gives the simple driveline.
    ModelClasses {
        name: "Gator",
        vehicles: &[
            (
                (DriveKind::Simple, Simple, SteeringKind::RackPinion),
                "Gator_Vehicle",
            ),
            (
                (DriveKind::Simple, Shafts, SteeringKind::RackPinion),
                "Gator_Vehicle_Shafts",
            ),
            (
                (DriveKind::Rwd, Simple, SteeringKind::RackPinion),
                "Gator_Vehicle_RWD",
            ),
            (
                (DriveKind::Rwd, Shafts, SteeringKind::RackPinion),
                "Gator_Vehicle_RWD_Shafts",
            ),
            (
                (DriveKind::Fwd, Simple, SteeringKind::RackPinion),
                "Gator_Vehicle",
            ),
            (
                (DriveKind::Fwd, Shafts, SteeringKind::RackPinion),
                "Gator_Vehicle_Shafts",
            ),
            (
                (DriveKind::Awd, Simple, SteeringKind::RackPinion),
                "Gator_Vehicle",
            ),
            (
                (DriveKind::Awd, Shafts, SteeringKind::RackPinion),
                "Gator_Vehicle_Shafts",
            ),
            (
                (DriveKind::Awd6, Simple, SteeringKind::RackPinion),
                "Gator_Vehicle",
            ),
            (
                (DriveKind::Awd6, Shafts, SteeringKind::RackPinion),
                "Gator_Vehicle_Shafts",
            ),
            (
                (DriveKind::Awd8, Simple, SteeringKind::RackPinion),
                "Gator_Vehicle",
            ),
            (
                (DriveKind::Awd8, Shafts, SteeringKind::RackPinion),
                "Gator_Vehicle_Shafts",
            ),
            (
                (DriveKind::SimpleXwd, Simple, SteeringKind::RackPinion),
                "Gator_Vehicle",
            ),
            (
                (DriveKind::SimpleXwd, Shafts, SteeringKind::RackPinion),
                "Gator_Vehicle_Shafts",
            ),
        ],
        engines: &[(EngineKind::Simple, "Gator_EngineSimple")],
        transmissions: &[(
            TransmissionKind::AutomaticSimpleMap,
            "Gator_AutomaticTransmissionSimple",
        )],
        tires: &[
            (TireKind::Rigid, "Gator_RigidTire_Front"),
            (TireKind::RigidMesh, "Gator_RigidTire_Front"),
            (TireKind::TMeasy, "Gator_TMeasyTire_Front"),
        ],
        defaults: ModelOptions {
            drive: DriveKind::Simple,
            engine: EngineKind::Simple,
            ..DEFAULTS
        },
    },
    ModelClasses {
        name: "CityBus",
        vehicles: &[
            (
                (DriveKind::Rwd, Simple, SteeringKind::RotaryArm),
                "CityBus_Vehicle",
            ),
            (
                (DriveKind::Rwd, Shafts, SteeringKind::RotaryArm),
                "CityBus_Vehicle_Shafts",
            ),
        ],
        engines: &[(EngineKind::SimpleMap, "CityBus_EngineSimpleMap")],
        transmissions: &[(
            TransmissionKind::AutomaticSimpleMap,
            "CityBus_AutomaticTransmissionSimpleMap",
        )],
        tires: &CITYBUS_TIRES,
        defaults: ModelOptions {
            steering: SteeringKind::RotaryArm,
            tire: TireKind::TMeasy,
            ..DEFAULTS
        },
    },
];

/// The tire class of the rear axle of a wrapper that puts `front` on the front axle: another class for the BMW E90 and
/// the Gator, the same for the others (`G500` puts G500_TMeasyTireFront on every wheel).
pub fn rear_tire(front: &'static str) -> &'static str {
    match front {
        "BMW_E90_TMeasyTireFront" => "BMW_E90_TMeasyTireRear",
        "BMW_E90_TMsimpleTireFront" => "BMW_E90_TMsimpleTireRear",
        "Gator_RigidTire_Front" => "Gator_RigidTire_Rear",
        "Gator_TMeasyTire_Front" => "Gator_TMeasyTire_Rear",
        other => other,
    }
}

/// The motor and tire options of `artcar::ARTcar`, with the values of its constructor as the default. They differ from
/// the values of the classes: `ARTcar_EngineSimpleMap` alone has a stall torque of 0.7 N·m, `ARTcar_TMeasyTire` alone a
/// rolling resistance coefficient of 0.015. The constructor `ARTcar(ChSystem*)` leaves the coefficient without a value
/// (ARTcar.cpp:52-67); the port has this default for it.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct ArtcarOptions {
    /// `SetMaxMotorVoltageRatio`: motor voltage over the supply voltage of 7.4 V; it scales the no-load speed.
    pub voltage_ratio: f64,
    /// `SetStallTorque` in N·m.
    pub stall_torque: f64,
    /// `SetTireRollingResistance`: rolling resistance coefficient of the TMeasy tires.
    pub rolling_resistance: f64,
}

impl Default for ArtcarOptions {
    fn default() -> Self {
        Self {
            voltage_ratio: 1.,
            stall_torque: 1.,
            rolling_resistance: 0.05,
        }
    }
}

impl ArtcarOptions {
    /// The description of a class with these options in place of its own values: other text for
    /// `ARTcar_EngineSimpleMap` and `ARTcar_TMeasyTire`, that of [super::json] for every other class. None for an
    /// unknown class, a ratio or torque that is not positive and finite, or a coefficient that is negative or not
    /// finite.
    pub fn json(&self, class: &str) -> Option<String> {
        let positive = |x: f64| x.is_finite() && x > 0.;
        let rolling = self.rolling_resistance;
        let valid = positive(self.voltage_ratio) && positive(self.stall_torque);
        if !valid || !rolling.is_finite() || rolling < 0. {
            return None;
        }
        // 1300 RPM/V at 7.4 V.
        let speed = 1300. * 7.4 * self.voltage_ratio;
        if !speed.is_finite() {
            return None;
        }
        super::render(class, false, |row| match (class, row.path) {
            ("ARTcar_EngineSimpleMap", "Maximal Engine Speed RPM") => Some(format!("{speed:?}")),
            ("ARTcar_EngineSimpleMap", "Map Full Throttle") => {
                Some(format!("[[0.0,{:?}],[{speed:?},0.0]]", self.stall_torque))
            }
            ("ARTcar_EngineSimpleMap", "Map Zero Throttle") => {
                Some(format!("[[0.0,0.0],[{speed:?},0.0]]"))
            }
            ("ARTcar_TMeasyTire", "Rolling Resistance Coefficient") => Some(format!("{rolling:?}")),
            _ => None,
        })
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn artcar_options_replace_the_values_of_the_classes() {
        let class = ArtcarOptions {
            stall_torque: 0.7,
            rolling_resistance: 0.015,
            ..Default::default()
        };
        for name in [
            "ARTcar_EngineSimpleMap",
            "ARTcar_TMeasyTire",
            "ARTcar_Wheel",
        ] {
            assert_eq!(class.json(name), super::super::json(name), "{name}");
        }
        let text = ArtcarOptions {
            voltage_ratio: 0.5,
            ..Default::default()
        };
        let text = text.json("ARTcar_EngineSimpleMap").unwrap();
        let engine = crate::powertrain::EngineModel::from_json(&text).unwrap();
        // Half the no-load speed of 9620 RPM; the torque falls from 1 N·m along a line.
        let rpm = std::f64::consts::PI / 30.;
        assert!((engine.torque(2405. * rpm, 1.).unwrap() - 0.5).abs() < 1e-14);
        for bad in [0., -1., f64::NAN, f64::INFINITY] {
            let refused = |o: ArtcarOptions| o.json("ARTcar_TMeasyTire").is_none();
            assert!(refused(ArtcarOptions {
                voltage_ratio: bad,
                ..class
            }));
            assert!(refused(ArtcarOptions {
                stall_torque: bad,
                ..class
            }));
            assert!(
                bad == 0.
                    || refused(ArtcarOptions {
                        rolling_resistance: bad,
                        ..class
                    })
            );
        }
        assert!(class.json("Unknown").is_none());
    }
}
