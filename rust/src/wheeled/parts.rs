//! The two-axle vehicle of the model classes: a shaft or an analytical driveline, and on each axle hub brakes, shaft
//! brakes or none. [crate::wheeled::WheeledVehicle] steps it.
use super::{
    json::{brake_part, LineKind},
    Axle, BrakePart, SimpleDrive, Vehicle, VehicleAssembly, VehicleDefinition, WheelBrake,
};
use crate::{
    brake::ShaftBrake,
    chassis::Chassis,
    coupled::Couplings,
    driveline::{ShaftDriveline, ShaftSpec, SimpleDriveline, SimpleLine},
    math::Frame,
    physics::System,
    shaft::checkpoint::Train,
};
use std::collections::BTreeMap;

/// The ID of a part that the vehicle does not have, in the ID lists of a [Vehicle]: the hub brake of a wheel with a
/// shaft brake or without a brake, and the input shaft of an analytical driveline. No system holds an item of this ID.
pub const NO_PART: usize = usize::MAX;

/// A shaft driveline or a driveline without shafts.
#[derive(Clone, Debug)]
pub enum LinePart {
    /// ChShaftsDriveline2WD or ChShaftsDriveline4WD.
    Shafts(ShaftSpec),
    /// ChSimpleDriveline, ChSimpleDrivelineXWD or `gator::Gator_SimpleDriveline`.
    Analytical(SimpleDriveline),
}

/// A two-axle vehicle with any driveline of [LinePart] and hub, shaft or no brakes on each axle.
pub type ModelVehicleSpec = VehicleDefinition<LinePart, Option<BrakePart>>;

/// The brake of one wheel of an installed vehicle.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(super) enum FittedBrake {
    /// The hub brake of the same index in [VehicleAssembly::brakes].
    Hub,
    Shaft(ShaftBrake),
    Absent,
}

/// What a [Vehicle] does not name: the kind of each brake and the analytical driveline in place of the shafts.
#[derive(Clone, Debug, PartialEq)]
pub(super) struct Fitted {
    pub brakes: [FittedBrake; 4],
    pub line: Option<SimpleLine>,
}

impl Fitted {
    /// A shaft driveline and four hub brakes.
    pub const HUBS: Self = Self {
        brakes: [FittedBrake::Hub; 4],
        line: None,
    };
}

impl ModelVehicleSpec {
    /// Read a WheeledVehicle manifest with two axles and one steering mechanism. Each file is resolved by its exact
    /// key in `parts`. An axle without brake files has no brakes, as `ChAxle::Initialize` skips the brakes when a
    /// side is missing. The driven axles are in increasing order except for the 4WD
    /// shaft layout with both differentials on the rear axle.
    pub fn from_json(text: &str, parts: &BTreeMap<&str, &str>) -> Option<Self> {
        Self::manifest(
            text,
            parts,
            false,
            |text| brake_part(text).map(Some),
            |file| {
                if let Some(line) = ShaftSpec::from_json(file) {
                    return Some((LinePart::Shafts(line), line.wheel_count(), true));
                }
                let line = SimpleDriveline::from_json(file)?;
                let wheels = match line {
                    SimpleDriveline::Simple(_) => 4,
                    SimpleDriveline::Xwd { .. } => 0,
                };
                Some((LinePart::Analytical(line), wheels, false))
            },
            LineKind::Model(|| None),
        )
    }

    /// Install the vehicle as [super::VehicleSpec::install] does and pass it to `finish` before the three systems
    /// change. If any part or `finish` fails, they are unchanged.
    pub(super) fn install_with<T>(
        &self,
        systems: (&mut System, &mut Train, &mut Couplings),
        frame: Frame,
        speed: f64,
        spin: [f64; 4],
        finish: impl FnOnce((Vehicle, Fitted), &System, &mut Train, &mut Couplings) -> Option<T>,
    ) -> Option<T> {
        self.assemble(
            systems,
            frame,
            speed,
            spin,
            |scene, shafts, links, supports, axles| {
                let line = self.install_line(scene, shafts, links, supports[0], axles)?;
                let mut brakes = [None; 4];
                for (i, axle) in axles.into_iter().enumerate() {
                    if let [Some(left), Some(right)] = self.axles[i].brakes {
                        for (j, part) in [left, right].into_iter().enumerate() {
                            let brake = part.install(scene, shafts, links, supports[i], axle, j)?;
                            brakes[2 * i + j] = Some(brake);
                        }
                    }
                }
                Some((line, brakes))
            },
            |car, world, train, links| finish(split(car), world, train, links),
        )
    }

    fn install_line(
        &self,
        scene: &System,
        shafts: &mut Train,
        links: &mut Couplings,
        chassis: Chassis,
        axles: [&Axle; 2],
    ) -> Option<(ShaftDriveline, Option<SimpleLine>)> {
        if self.wheelbase <= 0. {
            return None;
        }
        let driven: Vec<usize> = self
            .driven
            .iter()
            .flat_map(|&i| axles[i].shafts())
            .collect();
        match self.line {
            LinePart::Shafts(spec) => Some((
                spec.in_chassis_frame(chassis.reference.rotation).install(
                    scene,
                    shafts,
                    links,
                    chassis.body,
                    &driven,
                )?,
                None,
            )),
            LinePart::Analytical(model) => {
                let line = SimpleLine::new(model, shafts, &driven)?;
                Some((SimpleDrive::NO_SHAFTS, Some(line)))
            }
        }
    }
}

/// The assembly with hub brake IDs, and the parts that it cannot name.
fn split(
    car: VehicleAssembly<(ShaftDriveline, Option<SimpleLine>), Option<WheelBrake>>,
) -> (Vehicle, Fitted) {
    let kinds = car.brakes.map(|brake| match brake {
        Some(WheelBrake::Hub(_)) => FittedBrake::Hub,
        Some(WheelBrake::Shaft(brake)) => FittedBrake::Shaft(brake),
        None => FittedBrake::Absent,
    });
    let hubs = car.brakes.map(|brake| match brake {
        Some(WheelBrake::Hub(id)) => id,
        _ => NO_PART,
    });
    let (line, analytical) = car.line;
    (
        Vehicle {
            chassis: car.chassis,
            rear_chassis: car.rear_chassis,
            steering: car.steering,
            front: car.front,
            rear: car.rear,
            bars: car.bars,
            wheels: car.wheels,
            outer_wheels: car.outer_wheels,
            brakes: hubs,
            line,
            driven: car.driven,
            wheelbase: car.wheelbase,
        },
        Fitted {
            brakes: kinds,
            line: analytical,
        },
    )
}
