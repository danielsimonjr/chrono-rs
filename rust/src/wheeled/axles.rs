//! Vehicles with two to four axles in [WheeledVehicle]: the parts that a two-axle [Vehicle] cannot name, and the lists
//! over every axle that the methods of the vehicle use.
use super::{
    parts::{Fitted, FittedBrake},
    Axle, MultiAxleAssembly, MultiAxleSpec, SimpleDrive, Steering, TorsionTruckSpec, Vehicle,
    WheelBrake, WheeledVehicle, XwdVehicleSpec, NO_PART,
};
use crate::{
    chassis::Chassis,
    coupled::Couplings,
    driveline::{ShaftDriveline, SimpleDriveline, SimpleLine},
    joints::Joint,
    math::Frame,
    physics::System,
    powertrain::ShaftPowertrainSpec,
    shaft::{checkpoint::Train, SetpointState},
};

/// The steering mechanisms after the first and the parts of the axles after the second. Empty for a two-axle vehicle.
#[derive(Clone, Debug, Default, PartialEq)]
pub(super) struct Further {
    steering: Vec<Steering>,
    axles: Vec<Axle>,
    /// Single or inside wheels, left then right per axle.
    wheels: Vec<usize>,
    outer_wheels: Vec<[usize; 2]>,
    /// The hub brake ID, [NO_PART] for a shaft brake, and the kind of each brake.
    brakes: Vec<(usize, FittedBrake)>,
}

/// The assembly in the parts of a [WheeledVehicle], with the rear chassis of a jointed frame.
fn split((car, rear_chassis): InstalledAxles) -> Option<(Vehicle, Fitted, Further)> {
    let brakes = car.brakes.into_iter().map(|brake| match brake {
        WheelBrake::Hub(id) => (id, FittedBrake::Hub),
        WheelBrake::Shaft(brake) => (NO_PART, FittedBrake::Shaft(brake)),
    });
    let mut brakes: Vec<_> = brakes.collect();
    let (mut axles, mut wheels, mut outer) = (car.axles, car.wheels, car.outer_wheels);
    if axles.len() < 2 || wheels.len() != 2 * axles.len() || brakes.len() != wheels.len() {
        return None;
    }
    let mut steering = car.steering.into_iter();
    let first: [(usize, FittedBrake); 4] = brakes[..4].try_into().ok()?;
    let bars = [*car.bars.first()?, *car.bars.get(1)?];
    let further = Further {
        brakes: brakes.split_off(4),
        axles: axles.split_off(2),
        wheels: wheels.split_off(4),
        outer_wheels: outer.split_off(2).into_iter().flatten().collect(),
        steering: Vec::new(),
    };
    let [front, rear]: [Axle; 2] = axles.try_into().ok()?;
    let (line, analytical) = car.line;
    let vehicle = Vehicle {
        chassis: car.chassis,
        rear_chassis,
        steering: steering.next()?,
        front,
        rear,
        bars,
        wheels: wheels.try_into().ok()?,
        outer_wheels: outer.try_into().ok()?,
        brakes: first.map(|b| b.0),
        line,
        driven: car.driven,
        wheelbase: car.wheelbase,
    };
    let fitted = Fitted {
        brakes: first.map(|b| b.1),
        line: analytical,
    };
    let steering = steering.collect();
    Some((
        vehicle,
        fitted,
        Further {
            steering,
            ..further
        },
    ))
}

/// An assembly of [Self::install_axles] and its rear chassis.
type InstalledAxles = (
    MultiAxleAssembly<(ShaftDriveline, Option<SimpleLine>)>,
    Option<Chassis>,
);

impl WheeledVehicle {
    /// [Self::install_spinning] for a vehicle with two to four axles and a shaft driveline: `omega` holds the wheel
    /// angular velocities in rad/s, left and right of every axle from the front. Invalid input, such as another number
    /// of values, leaves the three systems unchanged.
    pub fn install_multi_axle(
        spec: &MultiAxleSpec,
        power: Option<&ShaftPowertrainSpec>,
        systems: (&mut System, &mut Train, &mut Couplings),
        frame: Frame,
        speed: f64,
        omega: &[f64],
        compiled_quirks: bool,
    ) -> Option<Self> {
        Self::install_axles(spec, power, systems, compiled_quirks, |w, t, l| {
            let car = spec.install(w, t, l, frame, speed, omega)?;
            Some((car.with_line(|line| (line, None)), None))
        })
    }

    /// [Self::install_multi_axle] for a truck whose rear axle hangs on a second chassis behind a torsion connector.
    pub fn install_torsion(
        spec: &TorsionTruckSpec,
        power: Option<&ShaftPowertrainSpec>,
        systems: (&mut System, &mut Train, &mut Couplings),
        frame: Frame,
        speed: f64,
        omega: &[f64],
        compiled_quirks: bool,
    ) -> Option<Self> {
        Self::install_axles(&spec.vehicle, power, systems, compiled_quirks, |w, t, l| {
            let car = spec.install(w, t, l, frame, speed, omega)?;
            let line = car.vehicle.with_line(|line| (line, None));
            Some((line, Some(car.rear.chassis)))
        })
    }

    /// [Self::install_multi_axle] for a vehicle with ChSimpleDrivelineXWD, which drives any of its axles.
    pub fn install_xwd(
        spec: &XwdVehicleSpec,
        power: Option<&ShaftPowertrainSpec>,
        systems: (&mut System, &mut Train, &mut Couplings),
        frame: Frame,
        speed: f64,
        omega: &[f64],
        compiled_quirks: bool,
    ) -> Option<Self> {
        Self::install_axles(spec, power, systems, compiled_quirks, |w, t, l| {
            let car = spec.install(w, t, l, frame, speed, omega)?;
            let model = SimpleDriveline::Xwd {
                bias: car.line.bias,
            };
            let line = SimpleLine::new(model, t, &car.line.axles)?;
            let car = car.with_line(|_| (SimpleDrive::NO_SHAFTS, Some(line)));
            Some((car, None))
        })
    }

    fn install_axles<D>(
        spec: &super::MultiAxleDefinition<D>,
        power: Option<&ShaftPowertrainSpec>,
        (world, train, couplings): (&mut System, &mut Train, &mut Couplings),
        compiled_quirks: bool,
        install: impl FnOnce(&mut System, &mut Train, &mut Couplings) -> Option<InstalledAxles>,
    ) -> Option<Self> {
        let first = (world.bodies().len(), train.shafts.len());
        let (mut w, mut t, mut l) = (world.clone(), train.clone(), couplings.clone());
        let parts = split(install(&mut w, &mut t, &mut l)?)?;
        let steerable: Vec<bool> = spec
            .axles
            .iter()
            .map(|a| a.suspension.steerable())
            .collect();
        let car = Self::assembled(
            parts,
            (spec.turning_radius, spec.steering_angle, &steerable),
            power,
            first.0,
            (&w, &mut t, &mut l),
        )?;
        if compiled_quirks {
            car.start_as_compiled((&mut w, &mut t, &l), first)?;
        }
        (*world, *train, *couplings) = (w, t, l);
        Some(car)
    }

    /// `GetAxles`: the suspension of every axle from the front.
    pub fn axles(&self) -> impl Iterator<Item = &Axle> {
        [&self.car.front, &self.car.rear]
            .into_iter()
            .chain(&self.further.axles)
    }

    /// The steering mechanisms in the order of the vehicle file.
    pub fn steerings(&self) -> impl Iterator<Item = &Steering> {
        std::iter::once(&self.car.steering).chain(&self.further.steering)
    }

    /// The IDs of the single or inside wheels, left then right of every axle from the front.
    pub fn wheels(&self) -> impl Iterator<Item = usize> + '_ {
        self.car.wheels.iter().chain(&self.further.wheels).copied()
    }

    /// The IDs of the outside wheels of the axles with twin wheels, left then right.
    pub fn outer_wheels(&self) -> impl Iterator<Item = usize> + '_ {
        let pairs = self.car.outer_wheels.iter().flatten();
        pairs.chain(&self.further.outer_wheels).flatten().copied()
    }

    /// The hub brake ID or [NO_PART] and the kind of the brake of each wheel of [Self::wheels].
    pub(super) fn brakes(&self) -> impl Iterator<Item = (usize, FittedBrake)> + '_ {
        let first = self.car.brakes.iter().copied().zip(self.fitted.brakes);
        first.chain(self.further.brakes.iter().copied())
    }

    /// The IDs of the hub brakes, left then right of every axle from the front; None for a wheel with a shaft brake or
    /// without a brake.
    pub fn hub_brake_ids(&self) -> impl Iterator<Item = Option<usize>> + '_ {
        self.brakes().map(|(id, _)| (id != NO_PART).then_some(id))
    }

    /// `GetSpindleOmega` of the inside wheels of every axle, left then right, in rad/s: the speeds of the suspension
    /// axle shafts, negative when the vehicle rolls forward. None for IDs that do not match the train.
    pub fn wheel_omegas(&self, train: &Train) -> Option<Vec<f64>> {
        self.axles()
            .flat_map(Axle::shafts)
            .map(|id| Some(train.shafts.get(id)?.speed))
            .collect()
    }

    /// Set the ChFunctionSetpoint of the motor of steering `index`, as a restart from a recorded state needs for the
    /// steerings after the first, whose state [super::VehicleState::steering] holds. None, with the world unchanged,
    /// for another index, a steering without such a motor or a state that it refuses.
    pub fn set_steering_setpoint(
        &self,
        world: &mut System,
        index: usize,
        state: SetpointState,
    ) -> Option<()> {
        let id = self.steerings().nth(index)?.actuator();
        match world.joints.get_mut(id) {
            Some(Joint::Drive(drive)) => drive.set_setpoint(state).then_some(()),
            _ => None,
        }
    }
}
