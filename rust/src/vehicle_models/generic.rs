//! `Generic_Vehicle`: the two-axle vehicle of chrono_models/vehicle/generic whose constructor chooses the template of
//! each part.
use super::{
    cars::{brake_class, CarSpec},
    json, render_adding,
    wrapper::{DriveKind, EngineKind, SteeringKind, TireKind, TransmissionKind},
    BrakeType,
};
use std::collections::BTreeMap;

const CLASS: &str = "Generic_Vehicle";

/// The values of `SuspensionTypeWV` that `Generic_Vehicle::ConstructSuspension` builds. Any other value leaves a null
/// pointer that the constructor dereferences (Generic_Vehicle.cpp:220-223).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum SuspensionKind {
    DoubleWishbone,
    DoubleWishboneReduced,
    SolidAxle,
    MultiLink,
    HendricksonPrimaxx,
    MacPhersonStrut,
    RigidSuspension,
    RigidPinned,
}

impl SuspensionKind {
    /// The class of the front or rear suspension. The reduced double wishbone of the rear axle is the front class too
    /// (Generic_Vehicle.cpp:195); `Generic_DoubleWishboneReducedRear` exists and no vehicle uses it.
    pub fn class(self, front: bool) -> &'static str {
        match self {
            Self::DoubleWishbone if front => "Generic_DoubleWishboneFront",
            Self::DoubleWishbone => "Generic_DoubleWishboneRear",
            Self::DoubleWishboneReduced => "Generic_DoubleWishboneReducedFront",
            Self::SolidAxle => "Generic_SolidAxle",
            Self::MultiLink => "Generic_MultiLink",
            Self::HendricksonPrimaxx => "Generic_HendricksonPRIMAXX",
            Self::MacPhersonStrut => "Generic_MacPhersonStrut",
            Self::RigidSuspension => "Generic_RigidSuspension",
            Self::RigidPinned => "Generic_RigidPinnedAxle",
        }
    }

    /// The location in m of the steering in the chassis frame for this front suspension. None for the rigid
    /// suspensions, which do not steer.
    pub fn steering_location(self) -> Option<[f64; 3]> {
        Some(match self {
            Self::DoubleWishbone | Self::DoubleWishboneReduced => [1.24498, 0., 0.101322],
            Self::SolidAxle => [2.1, 0., -0.02],
            Self::MultiLink => [1.25, 0., 0.01],
            Self::HendricksonPrimaxx => [1.25, 0., -0.21],
            Self::MacPhersonStrut => [1.25, 0., 0.03],
            Self::RigidSuspension | Self::RigidPinned => return None,
        })
    }

    /// `ChSuspension::IsIndependent`: the front anti-roll bar needs it.
    pub fn is_independent(self) -> bool {
        !matches!(
            self,
            Self::SolidAxle | Self::HendricksonPrimaxx | Self::RigidSuspension | Self::RigidPinned
        )
    }
}

/// Mass (kg), radius (m) and inertia (kg.m2) of the tierod bodies of `Generic_DoubleWishboneFront` and
/// `Generic_DoubleWishboneRear`.
pub const TIEROD: (f64, f64, [f64; 3]) = (6., 0.02, [0.05, 0.05, 0.5]);

/// Location in m of the anti-roll bar in the chassis frame.
pub const ANTIROLL_LOCATION: [f64; 3] = [1.3, 0., 0.];

/// `Generic_Vehicle` by the arguments of its constructor.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct GenericVehicle {
    pub front: SuspensionKind,
    pub rear: SuspensionKind,
    /// [SteeringKind::PitmanArm] or [SteeringKind::RackPinion].
    pub steering: SteeringKind,
    /// [DriveKind::Fwd], [DriveKind::Rwd], [DriveKind::Awd] or [DriveKind::Simple].
    pub drive: DriveKind,
    pub brake: BrakeType,
    /// `use_tirerod_bodies`: tierods with mass on the double wishbones. The other suspensions ignore it.
    pub tierod_bodies: bool,
    /// `use_antiroll_bar`: a bar on the front axle. Suspensions that are not independent ignore it.
    pub antiroll_bar: bool,
    /// `fixed`: the chassis is fixed to the ground.
    pub fixed: bool,
    /// Start as the compiled `Initialize`: [CarSpec::install]. `Generic_MultiLink` also has the compiled universal joints:
    /// [crate::axle::MultiLinkSpec::compiled_quirks].
    pub compiled_quirks: bool,
}

impl GenericVehicle {
    /// The constructor with its default arguments: no tierod bodies, no anti-roll bar and a free chassis.
    pub fn new(
        front: SuspensionKind,
        rear: SuspensionKind,
        steering: SteeringKind,
        drive: DriveKind,
        brake: BrakeType,
    ) -> Self {
        Self {
            front,
            rear,
            steering,
            drive,
            brake,
            tierod_bodies: false,
            antiroll_bar: false,
            fixed: false,
            compiled_quirks: false,
        }
    }

    /// The vehicle with its parts. None for a front suspension that does not steer, for which the constructor throws,
    /// and for a steering or driveline type that it leaves as a null pointer (Generic_Vehicle.cpp:147-175).
    pub fn spec(&self) -> Option<CarSpec> {
        let location = self.front.steering_location()?;
        let steering = match self.steering {
            SteeringKind::PitmanArm => "Generic_PitmanArm",
            SteeringKind::RackPinion => "Generic_RackPinion",
            _ => return None,
        };
        let (line, driven) = match self.drive {
            DriveKind::Awd => ("Generic_Driveline4WD", "[0,1]"),
            DriveKind::Fwd => ("Generic_Driveline2WD", "[0]"),
            DriveKind::Rwd => ("Generic_Driveline2WD", "[1]"),
            DriveKind::Simple => ("Generic_SimpleDriveline", "[0,1]"),
            _ => return None,
        };
        let brake = brake_class("Generic", self.brake);
        let suspensions = [self.front.class(true), self.rear.class(false)];
        let bar = "Generic_AntirollBarRSD";
        let has_bar = self.antiroll_bar && self.front.is_independent();
        let added = if has_bar {
            vec![
                ("Axles[0]|Antirollbar Input File", format!("\"{bar}\"")),
                (
                    "Axles[0]|Antirollbar Location",
                    format!("{ANTIROLL_LOCATION:?}"),
                ),
            ]
        } else {
            Vec::new()
        };
        let manifest = render_adding(
            CLASS,
            false,
            |r| {
                let class = match r.path {
                    "Axles[0]|Suspension Input File" => suspensions[0],
                    "Axles[1]|Suspension Input File" => suspensions[1],
                    "Steering Subsystems[0]|Input File" => steering,
                    "Steering Subsystems[0]|Location" => return Some(format!("{location:?}")),
                    "Driveline|Input File" => line,
                    "Driveline|Suspension Indexes" => return Some(driven.to_owned()),
                    path if path.ends_with("Brake Input File") => &brake,
                    _ => return None,
                };
                Some(format!("\"{class}\""))
            },
            "Axles[0]|Right Brake Input File",
            &added,
        )?;
        let mut files = BTreeMap::new();
        for class in ["Generic_Chassis", "Generic_Wheel", steering, line, &brake] {
            files.insert(class.to_owned(), json(class)?);
        }
        if has_bar {
            files.insert(bar.to_owned(), json(bar)?);
        }
        for class in suspensions {
            let bodies = self.tierod_bodies
                && class.starts_with("Generic_DoubleWishbone")
                && !class.contains("Reduced");
            let text = if bodies {
                tierod_bodies_json(class)?
            } else {
                json(class)?
            };
            files.insert(class.to_owned(), text);
        }
        CarSpec::new(manifest, files, self.fixed, self.compiled_quirks)
    }
}

// Generic_DoubleWishboneFront or Rear with use_tierod_bodies.
fn tierod_bodies_json(class: &str) -> Option<String> {
    let (mass, radius, inertia) = TIEROD;
    let added = [
        ("Tierod|Mass", format!("{mass:?}")),
        ("Tierod|Radius", format!("{radius:?}")),
        ("Tierod|Inertia", format!("{inertia:?}")),
    ];
    render_adding(class, false, |_| None, "Tierod|Location Upright", &added)
}

/// The tire class of `CreateAndInitializeTires`: Pac02 tires for the types without a class of their own.
pub fn tire_class(tire: TireKind) -> &'static str {
    match tire {
        TireKind::Rigid | TireKind::RigidMesh => "Generic_RigidTire",
        TireKind::Fiala => "Generic_FialaTire",
        TireKind::TMeasy => "Generic_TMeasyTire",
        TireKind::TMsimple => "Generic_TMsimpleTire",
        TireKind::Pac89 => "Generic_Pac89Tire",
        TireKind::Pac02 | TireKind::Ancf | TireKind::Ancf4Lumped | TireKind::Reissner => {
            "Generic_Pac02Tire"
        }
    }
}

/// The description of the tire of `CreateAndInitializeTires`, for [super::cars::fit_tires]. [TireKind::RigidMesh] is
/// `Generic_RigidTire(use_mesh = true)`: the rigid tire with the contact mesh `generic/tire/generic_tire_coarse.obj`
/// and spheres of 5 mm on it (Generic_RigidTire.cpp:42-47).
pub fn tire_json(tire: TireKind) -> Option<String> {
    let class = tire_class(tire);
    if tire != TireKind::RigidMesh {
        return json(class);
    }
    let added = [
        (
            "Contact Mesh|Mesh Filename",
            "\"generic/tire/generic_tire_coarse.obj\"".to_owned(),
        ),
        ("Contact Mesh|Sweep Sphere Radius", "0.005".to_owned()),
    ];
    let last = "Contact Material|Coefficients|Tangential Damping";
    render_adding(class, false, |_| None, last, &added)
}

/// The engine and transmission classes of `CreateAndInitializePowertrain`. The transmission on a continuously variable
/// ratio has no class: the vehicle takes the automatic shaft transmission.
pub fn powertrain_classes(engine: EngineKind, transmission: TransmissionKind) -> [&'static str; 2] {
    [
        match engine {
            EngineKind::Shafts => "Generic_EngineShafts",
            EngineKind::SimpleMap => "Generic_EngineSimpleMap",
            EngineKind::Simple => "Generic_EngineSimple",
        },
        match transmission {
            TransmissionKind::AutomaticShafts | TransmissionKind::AutomaticSimpleCvt => {
                "Generic_AutomaticTransmissionShafts"
            }
            TransmissionKind::AutomaticSimpleMap => "Generic_AutomaticTransmissionSimpleMap",
            TransmissionKind::ManualShafts => "Generic_ManualTransmissionShafts",
        },
    ]
}
