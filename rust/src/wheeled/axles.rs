//! Vehicles with two to four axles in [WheeledVehicle]: the parts that a two-axle [Vehicle] cannot name, and the lists
//! over every axle that the methods of the vehicle use.
use super::{
    parts::{Fitted, FittedBrake},
    Axle, Balancer, MultiAxleAssembly, MultiAxleSpec, SimpleAxlesSpec, SimpleDrive, Steering,
    TorsionTruckSpec, TrailerSpec, Vehicle, WalkingBeamSpec, WheelBrake, WheeledVehicle, NO_PART,
};
use crate::{
    chassis::Chassis,
    coupled::Couplings,
    driveline::{ShaftDriveline, SimpleLine},
    joints::Joint,
    math::{Frame, Vec3},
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
    /// The walking beams under the springs of a tandem.
    balancer: Option<Balancer>,
    trailer: Option<Trailer>,
}

/// A trailer behind a [WheeledVehicle]: its chassis and the first of its axles and bodies among those of the vehicle.
#[derive(Clone, Debug, PartialEq)]
pub struct Trailer {
    pub chassis: Chassis,
    /// The joint of its connector with the chassis of the vehicle.
    pub joint: usize,
    /// The number of axles of the pulling vehicle (`GetNumberAxles`), which come first.
    pub first_axle: usize,
    /// The ID of the first body of the trailer, behind those of the pulling vehicle.
    pub first_body: usize,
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
        balancer: None,
        trailer: None,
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

    /// [Self::install_torsion] for a truck with a tandem of rear axles whose springs stand on two walking beams.
    pub fn install_walking_beam(
        spec: &WalkingBeamSpec,
        power: Option<&ShaftPowertrainSpec>,
        systems: (&mut System, &mut Train, &mut Couplings),
        frame: Frame,
        speed: f64,
        omega: &[f64],
        compiled_quirks: bool,
    ) -> Option<Self> {
        let mut balancer = None;
        let install = |w: &mut System, t: &mut Train, l: &mut Couplings| {
            let car = spec.install_with((w, t, l), frame, speed, omega, compiled_quirks)?;
            balancer = Some(car.balancer);
            let line = car.vehicle.with_line(|line| (line, None));
            Some((line, Some(car.rear.chassis)))
        };
        let mut car = Self::install_axles(&spec.vehicle, power, systems, compiled_quirks, install)?;
        car.further.balancer = balancer;
        Some(car)
    }

    /// [Self::install_multi_axle] for a vehicle with ChSimpleDriveline, which drives two of its axles, or
    /// ChSimpleDrivelineXWD, which drives any of them.
    pub fn install_simple_axles(
        spec: &SimpleAxlesSpec,
        power: Option<&ShaftPowertrainSpec>,
        systems: (&mut System, &mut Train, &mut Couplings),
        frame: Frame,
        speed: f64,
        omega: &[f64],
        compiled_quirks: bool,
    ) -> Option<Self> {
        Self::install_axles(spec, power, systems, compiled_quirks, |w, t, l| {
            let car = spec.install_line((w, t, l), frame, speed, omega)?;
            Some((
                car.with_line(|line| (SimpleDrive::NO_SHAFTS, Some(line))),
                None,
            ))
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

    /// The walking beams of a vehicle of [Self::install_walking_beam] (`ChWheeledVehicle::GetSubchassis`).
    pub fn balancer(&self) -> Option<&Balancer> {
        self.further.balancer.as_ref()
    }

    /// The trailer of [Self::attach_trailer].
    pub fn trailer(&self) -> Option<&Trailer> {
        self.further.trailer.as_ref()
    }

    /// `ChWheeledTrailer::Initialize` of the class `spec` behind this vehicle, whose bodies are the last of the world.
    /// The axles, wheels and brakes of the trailer follow those of the vehicle: [Self::synchronize] gives its brakes
    /// the braking input and [Self::advance] steps it, as `ChWheeledTrailer::Synchronize` and `Advance` do, and
    /// [Self::axles], [Self::wheels] and [Self::brake_torques] hold it. The trailer moves with the speed of the
    /// chassis and its wheels turn at `spin` (rad/s, left and right of every axle); under `compiled_quirks` its bodies
    /// start at rest behind a moving vehicle (ChChassis.cpp:294-330 sets no velocity). None, with everything unchanged,
    /// for a second trailer, a trailer with twin wheels, a chassis without the connector point or a vehicle whose
    /// bodies are not the last.
    pub fn attach_trailer(
        &mut self,
        spec: &TrailerSpec,
        (world, train, links): (&mut System, &mut Train, &mut Couplings),
        spin: [f64; 2],
        compiled_quirks: bool,
    ) -> Option<()> {
        let first_body = world.bodies().len();
        if self.trailer().is_some() || first_body != self.body_range().end {
            return None;
        }
        let (mut w, mut t, mut l) = (world.clone(), train.clone(), links.clone());
        let car = spec.install(&mut w, &mut t, &mut l, &self.car.chassis, spin)?;
        if compiled_quirks {
            for id in first_body..w.bodies().len() {
                w.body_mut(id)?.velocity = Vec3::ZERO;
            }
        }
        self.take_bodies(first_body, w.bodies().len())?;
        let first_axle = self.axle_count();
        let further = &mut self.further;
        further.axles.extend(car.axles);
        further.wheels.extend(car.wheels.into_iter().flatten());
        let brake = |id: Option<usize>| match id {
            Some(id) => (id, FittedBrake::Hub),
            None => (NO_PART, FittedBrake::Absent),
        };
        further
            .brakes
            .extend(car.brakes.into_iter().flatten().map(brake));
        further.trailer = Some(Trailer {
            chassis: car.chassis,
            joint: car.joint,
            first_axle,
            first_body,
        });
        (*world, *train, *links) = (w, t, l);
        Some(())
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
