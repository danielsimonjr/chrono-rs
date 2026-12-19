//! Assemble two-axle vehicles from Chrono WheeledVehicle manifests.
//!
//! Callers provide the parts by their exact names. The library never opens
//! paths from a manifest. The tire and powertrain are chosen separately.
use crate::{
    antiroll::{AntirollBar, AntirollBarSpec},
    axle::{
        DoubleAxle, DoubleSpec, GuidedAxle, GuidedSpec, LeafAxle, LeafSpec, MultiLinkAxle,
        MultiLinkSpec, ReducedAxle, ReducedSpec, RigidAxle, RigidAxleSpec, SemiAxle, SemiSpec,
        SingleAxle, SingleSpec, StrutAxle, StrutSpec, ThreeLinkAxle, ThreeLinkSpec,
    },
    brake::{BrakeSpec, ShaftBrake, SimpleBrakeSpec},
    chassis::{Chassis, ChassisSpec, ConnectorSpec},
    coupled::Couplings,
    driveline::{ShaftDriveline, ShaftSpec},
    math::{Frame, Quat, Vec3},
    physics::System,
    powertrain::Driveline,
    shaft::checkpoint::Train,
    steering::{PitmanArm, PitmanSpec, Rack, RackSpec, RotaryArm, RotarySpec},
    wheel::{FialaTire, WheelSpec},
};

mod json;
mod simple;
pub use simple::SimpleDrive;

/// Wheel brake configuration for a shaft or analytical driveline.
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum BrakePart {
    Hub(SimpleBrakeSpec),
    Shaft(BrakeSpec),
}

/// A hub brake drive ID or the components of a shaft brake.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum WheelBrake {
    Hub(usize),
    Shaft(ShaftBrake),
}

/// A 2WD or 4WD shaft driveline with simple hub brakes.
pub type VehicleSpec = VehicleDefinition<ShaftSpec, SimpleBrakeSpec>;
/// A 2WD or 4WD shaft driveline with hub or shaft brakes at each corner.
pub type ShaftVehicleSpec = VehicleDefinition<ShaftSpec, BrakePart>;
/// A four-wheel torque split with either kind of wheel brake.
pub type SimpleVehicleSpec = VehicleDefinition<Driveline, BrakePart>;
/// Installed shaft-driven vehicle.
pub type Vehicle = VehicleAssembly<ShaftDriveline, usize>;
/// Installed shaft driveline with typed brake handles.
pub type ShaftVehicle = VehicleAssembly<ShaftDriveline, WheelBrake>;
/// Installed vehicle using [SimpleDrive::apply] for propulsion.
pub type SimpleVehicle = VehicleAssembly<SimpleDrive, WheelBrake>;

#[derive(Clone, Debug)]
pub enum SteeringSpec {
    Rack(RackSpec),
    Rotary(RotarySpec),
    Pitman(Box<PitmanSpec>),
    /// A steerable connector between two rigid chassis sections.
    Articulated {
        rear: Box<ChassisSpec>,
        connector: ConnectorSpec,
    },
}

#[derive(Clone, Debug)]
pub enum SuspensionSpec {
    Rigid(RigidAxleSpec),
    Leaf(Box<LeafSpec>),
    Guided(Box<GuidedSpec>),
    Reduced(Box<ReducedSpec>),
    Double(Box<DoubleSpec>),
    Strut(Box<StrutSpec>),
    Single(Box<SingleSpec>),
    Multi(Box<MultiLinkSpec>),
    Three(Box<ThreeLinkSpec>),
    Semi(Box<SemiSpec>),
}

/// Additional rims on an axle with two wheels per spindle.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct DualWheels {
    /// Center-to-center distance in metres between inner and outer rims.
    pub separation: f64,
    /// Outer rims, left then right.
    pub outer: [WheelSpec; 2],
}

/// The suspension origin is relative to its supporting chassis. Wheel and
/// brake pairs are left first.
#[derive(Clone, Debug)]
pub struct AxleSpec<B = SimpleBrakeSpec> {
    pub suspension: SuspensionSpec,
    pub location: Vec3,
    /// Optional anti-roll bar and its mount in vehicle reference coordinates.
    pub bar: Option<(AntirollBarSpec, Vec3)>,
    /// Single rims or the inner pair on a dual-wheel axle.
    pub wheels: [WheelSpec; 2],
    pub dual: Option<DualWheels>,
    pub brakes: [B; 2],
}

/// A free vehicle with front or articulated steering and two axles.
#[derive(Clone, Debug)]
pub struct VehicleDefinition<D, B> {
    pub chassis: ChassisSpec,
    pub steering: SteeringSpec,
    /// Steering mount in the vehicle frame. Articulated steering uses identity.
    pub mount: Frame,
    pub axles: [AxleSpec<B>; 2],
    pub line: D,
    /// Axle indices in driveline order. Front is 0, rear is 1.
    pub driven: Vec<usize>,
    /// Optional tire model shared by all wheels. Defaults to bare rims.
    pub tire: Option<FialaTire>,
    /// Declared wheelbase in metres or the difference in local suspension X positions.
    pub wheelbase: f64,
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub enum Steering {
    Rack(Rack),
    Rotary(RotaryArm),
    Pitman(PitmanArm),
    /// The steered link is the rear chassis body.
    Articulated {
        link: usize,
        joint: usize,
        actuator: usize,
    },
}

impl Steering {
    pub fn link(self) -> usize {
        match self {
            Self::Rack(r) => r.link,
            Self::Rotary(r) => r.link,
            Self::Pitman(p) => p.link,
            Self::Articulated { link, .. } => link,
        }
    }

    /// ID for [crate::steering::set_steering].
    pub fn actuator(self) -> usize {
        match self {
            Self::Rack(r) => r.actuator,
            Self::Rotary(r) => r.actuator,
            Self::Pitman(p) => p.actuator,
            Self::Articulated { actuator, .. } => actuator,
        }
    }
}

#[derive(Clone, Debug, PartialEq)]
pub enum Axle {
    Rigid(RigidAxle),
    Leaf(Box<LeafAxle>),
    Guided(Box<GuidedAxle>),
    Reduced(Box<ReducedAxle>),
    Double(Box<DoubleAxle>),
    Strut(Box<StrutAxle>),
    Single(Box<SingleAxle>),
    Multi(Box<MultiLinkAxle>),
    Three(Box<ThreeLinkAxle>),
    Semi(Box<SemiAxle>),
}

impl Axle {
    /// Left and right bodies used by ChSuspension::GetAntirollBody.
    pub fn antiroll_supports(&self) -> Option<[usize; 2]> {
        match self {
            Self::Rigid(_) | Self::Leaf(_) | Self::Guided(_) => None,
            Self::Reduced(a) => Some(a.uprights),
            Self::Double(a) => Some(a.lower),
            Self::Strut(a) => Some(a.lower),
            Self::Single(a) => Some(a.arms),
            Self::Multi(a) => Some(a.trailing),
            Self::Three(a) => Some(a.arms),
            Self::Semi(a) => Some(a.arms),
        }
    }

    pub fn spindles(&self) -> [usize; 2] {
        match self {
            Self::Rigid(a) => a.spindles,
            Self::Leaf(a) => a.spindles,
            Self::Guided(a) => a.base.spindles,
            Self::Reduced(a) => a.spindles,
            Self::Double(a) => a.spindles,
            Self::Strut(a) => a.spindles,
            Self::Single(a) => a.spindles,
            Self::Multi(a) => a.spindles,
            Self::Three(a) => a.spindles,
            Self::Semi(a) => a.spindles,
        }
    }

    pub fn hubs(&self) -> [usize; 2] {
        match self {
            Self::Rigid(a) => a.hubs,
            Self::Leaf(a) => a.hubs,
            Self::Guided(a) => a.base.hubs,
            Self::Reduced(a) => a.hubs,
            Self::Double(a) => a.hubs,
            Self::Strut(a) => a.hubs,
            Self::Single(a) => a.hubs,
            Self::Multi(a) => a.hubs,
            Self::Three(a) => a.hubs,
            Self::Semi(a) => a.hubs,
        }
    }

    pub fn shafts(&self) -> [usize; 2] {
        match self {
            Self::Rigid(a) => a.shafts,
            Self::Leaf(a) => a.shafts,
            Self::Guided(a) => a.base.shafts,
            Self::Reduced(a) => a.shafts,
            Self::Double(a) => a.shafts,
            Self::Strut(a) => a.shafts,
            Self::Single(a) => a.shafts,
            Self::Multi(a) => a.shafts,
            Self::Three(a) => a.shafts,
            Self::Semi(a) => a.shafts,
        }
    }
}

/// Keep these component IDs with the coupled checkpoint. Four-element
/// arrays are ordered front left, front right, rear left, rear right.
#[derive(Clone, Debug, PartialEq)]
pub struct VehicleAssembly<L, H> {
    pub chassis: Chassis,
    /// Rear section of a vehicle steered by its chassis connector.
    pub rear_chassis: Option<Chassis>,
    pub steering: Steering,
    pub front: Axle,
    pub rear: Axle,
    /// Anti-roll bar IDs, front then rear.
    pub bars: [Option<AntirollBar>; 2],
    /// Single or inside wheels, in front-left to rear-right order.
    pub wheels: [usize; 4],
    /// Additional outside wheel IDs on each axle, left then right.
    pub outer_wheels: [Option<[usize; 2]>; 2],
    pub brakes: [H; 4],
    pub line: L,
    pub driven: Vec<usize>,
    pub wheelbase: f64,
}

impl VehicleSpec {
    /// Place the vehicle reference frame in the world. Set the forward
    /// speed in m/s and the four spindle speeds in rad/s. To add an engine
    /// and transmission, use the resulting chassis body and line.drive.
    /// If any part fails, all three systems are unchanged.
    pub fn install(
        &self,
        world: &mut System,
        train: &mut Train,
        couplings: &mut Couplings,
        frame: Frame,
        speed: f64,
        spin: [f64; 4],
    ) -> Option<Vehicle> {
        self.install_with(
            (world, train, couplings),
            frame,
            speed,
            spin,
            |car, _, _, _| Some(car),
        )
    }

    // Vehicle-specific constructors can add the powertrain and extract typed
    // component IDs before committing the assembly, without another world copy.
    pub(crate) fn install_with<T>(
        &self,
        (world, train, couplings): (&mut System, &mut Train, &mut Couplings),
        frame: Frame,
        speed: f64,
        spin: [f64; 4],
        finish: impl FnOnce(Vehicle, &System, &mut Train, &mut Couplings) -> Option<T>,
    ) -> Option<T> {
        self.assemble(
            (world, train, couplings),
            frame,
            speed,
            spin,
            |scene, shafts, links, supports, axles| {
                let line = self.install_line(scene, shafts, links, supports[0], axles)?;
                let mut brakes = [0; 4];
                for (i, axle) in axles.into_iter().enumerate() {
                    for (j, part) in self.axles[i].brakes.iter().enumerate() {
                        if part.tracked {
                            return None;
                        }
                        brakes[2 * i + j] = part.install(scene, axle.hubs()[j], false)?;
                    }
                }
                Some((line, brakes))
            },
            finish,
        )
    }
}

impl<B> VehicleDefinition<ShaftSpec, B> {
    fn install_line(
        &self,
        scene: &System,
        shafts: &mut Train,
        links: &mut Couplings,
        body: usize,
        axles: [&Axle; 2],
    ) -> Option<ShaftDriveline> {
        if self.wheelbase <= 0. || !matches!(self.driven.as_slice(), [0] | [1] | [0, 1]) {
            return None;
        }
        let driven: Vec<_> = self
            .driven
            .iter()
            .flat_map(|&i| axles[i].shafts())
            .collect();
        self.line.install(scene, shafts, links, body, &driven)
    }
}

impl<D> VehicleDefinition<D, BrakePart> {
    fn install_brakes(
        &self,
        scene: &mut System,
        shafts: &mut Train,
        links: &mut Couplings,
        supports: [usize; 2],
        axles: [&Axle; 2],
    ) -> Option<[WheelBrake; 4]> {
        let mut brakes = [WheelBrake::Hub(0); 4];
        for (i, axle) in axles.into_iter().enumerate() {
            for (j, part) in self.axles[i].brakes.iter().enumerate() {
                brakes[2 * i + j] = match part {
                    BrakePart::Hub(b) if !b.tracked => {
                        WheelBrake::Hub(b.install(scene, axle.hubs()[j], false)?)
                    }
                    // These suspensions use ChBrakeShafts' chassis fallback.
                    BrakePart::Shaft(b) if !b.tracked => WheelBrake::Shaft(b.install(
                        scene,
                        shafts,
                        links,
                        supports[i],
                        axle.shafts()[j],
                    )?),
                    _ => return None,
                };
            }
        }
        Some(brakes)
    }
}

impl ShaftVehicleSpec {
    /// Install a shaft driveline and the brake model declared for each wheel.
    /// Brake shafts react against the chassis that supports their axle.
    pub fn install(
        &self,
        world: &mut System,
        train: &mut Train,
        couplings: &mut Couplings,
        frame: Frame,
        speed: f64,
        spin: [f64; 4],
    ) -> Option<ShaftVehicle> {
        self.assemble(
            (world, train, couplings),
            frame,
            speed,
            spin,
            |scene, shafts, links, supports, axles| {
                let line = self.install_line(scene, shafts, links, supports[0], axles)?;
                let brakes = self.install_brakes(scene, shafts, links, supports, axles)?;
                Some((line, brakes))
            },
            |car, _, _, _| Some(car),
        )
    }
}

impl SimpleVehicleSpec {
    /// Install four driven wheels. Call [SimpleDrive::apply] each time the
    /// torque command or speed split changes. No additional drive shaft is added.
    pub fn install(
        &self,
        world: &mut System,
        train: &mut Train,
        couplings: &mut Couplings,
        frame: Frame,
        speed: f64,
        spin: [f64; 4],
    ) -> Option<SimpleVehicle> {
        if self.driven != [0, 1]
            || self.wheelbase < 0.
            || matches!(self.steering, SteeringSpec::Articulated { .. })
        {
            return None;
        }
        self.assemble(
            (world, train, couplings),
            frame,
            speed,
            spin,
            |scene, shafts, links, supports, axles| {
                let [fl, fr] = axles[0].shafts();
                let [rl, rr] = axles[1].shafts();
                let line = SimpleDrive {
                    model: self.line,
                    axles: [fl, fr, rl, rr],
                };
                let brakes = self.install_brakes(scene, shafts, links, supports, axles)?;
                Some((line, brakes))
            },
            |car, _, _, _| Some(car),
        )
    }
}

impl<D, B> VehicleDefinition<D, B> {
    // Build both axles first. The two driveline models then add their own
    // shafts and brakes, keeping the original insertion order for checkpoints.
    fn assemble<L, H, T>(
        &self,
        (world, train, couplings): (&mut System, &mut Train, &mut Couplings),
        frame: Frame,
        speed: f64,
        spin: [f64; 4],
        drive: impl FnOnce(
            &mut System,
            &mut Train,
            &mut Couplings,
            [usize; 2],
            [&Axle; 2],
        ) -> Option<(L, [H; 4])>,
        finish: impl FnOnce(VehicleAssembly<L, H>, &System, &mut Train, &mut Couplings) -> Option<T>,
    ) -> Option<T> {
        if !self.wheelbase.is_finite()
            || self.chassis.driver.is_none()
            || !self.mount.rotation.is_finite()
            || self.mount.rotation.norm() < f64::MIN_POSITIVE
            || !spin.iter().all(|v| v.is_finite())
        {
            return None;
        }
        let mut scene = world.clone();
        let mut shafts = train.clone();
        let mut links = couplings.clone();
        let chassis = self.chassis.install(&mut scene, frame, speed, false)?;
        // The suspension constructors use chassis-local directions. Reject a
        // principal frame rotated away from the declared vehicle axes.
        if chassis.reference.rotation != Quat::IDENTITY {
            return None;
        }
        let body = chassis.body;
        let mount = chassis.reference * Frame::new(self.mount.position, self.mount.rotation);
        let mut rear_chassis = None;
        let steering = match &self.steering {
            SteeringSpec::Rack(s) => Steering::Rack(s.install(&mut scene, body, mount)?),
            SteeringSpec::Rotary(s) => Steering::Rotary(s.install(&mut scene, body, mount)?),
            SteeringSpec::Pitman(s) => Steering::Pitman(s.install(&mut scene, body, mount)?),
            SteeringSpec::Articulated { rear, connector } => {
                if self.mount != Frame::IDENTITY
                    || self.axles.iter().any(|a| {
                        a.bar.is_some() || !matches!(a.suspension, SuspensionSpec::Rigid(_))
                    })
                {
                    return None;
                }
                let attached = rear.attach(&mut scene, &chassis, *connector)?;
                if attached.chassis.reference.rotation != Quat::IDENTITY {
                    return None;
                }
                rear_chassis = Some(attached.chassis);
                Steering::Articulated {
                    link: attached.chassis.body,
                    joint: attached.joint,
                    actuator: attached.actuator?,
                }
            }
        };
        let mut install_axle = |index: usize, rates, link: Option<usize>| {
            let spec = &self.axles[index];
            let support = if index == 0 {
                chassis
            } else {
                rear_chassis.unwrap_or(chassis)
            };
            let body = support.body;
            let origin = support.reference.transform_point(spec.location);
            Some(match &spec.suspension {
                SuspensionSpec::Three(s) if index == 1 => Axle::Three(Box::new(s.install(
                    &mut scene,
                    &mut shafts,
                    &mut links,
                    body,
                    origin,
                    rates,
                )?)),
                SuspensionSpec::Semi(s) if index == 1 => Axle::Semi(Box::new(s.install(
                    &mut scene,
                    &mut shafts,
                    &mut links,
                    body,
                    origin,
                    rates,
                )?)),
                SuspensionSpec::Rigid(s) if link.is_none() => Axle::Rigid(s.install(
                    &mut scene,
                    &mut shafts,
                    &mut links,
                    body,
                    origin,
                    rates,
                )?),
                SuspensionSpec::Rigid(_) | SuspensionSpec::Three(_) | SuspensionSpec::Semi(_) => {
                    return None
                }
                SuspensionSpec::Reduced(s) => Axle::Reduced(Box::new(s.install(
                    &mut scene,
                    &mut shafts,
                    &mut links,
                    body,
                    origin,
                    rates,
                    link,
                )?)),
                SuspensionSpec::Double(s) => Axle::Double(Box::new(s.install(
                    &mut scene,
                    &mut shafts,
                    &mut links,
                    body,
                    origin,
                    rates,
                    link,
                )?)),
                SuspensionSpec::Strut(s) => Axle::Strut(Box::new(s.install(
                    &mut scene,
                    &mut shafts,
                    &mut links,
                    body,
                    origin,
                    rates,
                    link,
                )?)),
                SuspensionSpec::Single(s) => Axle::Single(Box::new(s.install(
                    &mut scene,
                    &mut shafts,
                    &mut links,
                    body,
                    origin,
                    rates,
                    link,
                )?)),
                SuspensionSpec::Leaf(s) => Axle::Leaf(Box::new(s.install(
                    &mut scene,
                    &mut shafts,
                    &mut links,
                    body,
                    origin,
                    rates,
                    link,
                )?)),
                SuspensionSpec::Guided(s) => Axle::Guided(Box::new(s.install(
                    &mut scene,
                    &mut shafts,
                    &mut links,
                    body,
                    origin,
                    rates,
                    link,
                )?)),
                SuspensionSpec::Multi(s) => Axle::Multi(Box::new(s.install(
                    &mut scene,
                    &mut shafts,
                    &mut links,
                    body,
                    origin,
                    rates,
                    link,
                )?)),
            })
        };
        let tie_rod = rear_chassis.is_none().then_some(steering.link());
        let front = install_axle(0, [spin[0], spin[1]], tie_rod)?;
        let rear = install_axle(1, [spin[2], spin[3]], None)?;
        let axles = [&front, &rear];
        let supports = [body, rear_chassis.unwrap_or(chassis).body];
        let (line, brakes) = drive(&mut scene, &mut shafts, &mut links, supports, axles)?;
        let mut wheels = [0; 4];
        let mut outer_wheels = [None; 2];
        let mut bars = [None; 2];
        for (i, axle) in axles.into_iter().enumerate() {
            let parts = &self.axles[i];
            if let Some((bar, location)) = parts.bar {
                bars[i] = Some(bar.install(
                    &mut scene,
                    body,
                    axle.antiroll_supports()?,
                    chassis.reference.transform_point(location),
                )?);
            }
            // ChAxle installs the inside pair first. Right-side offsets
            // have the opposite sign in the spindle's local Y direction.
            let [left, right] = axle.spindles();
            let mut pair = |[l, r]: [WheelSpec; 2], [lo, ro]: [f64; 2]| {
                Some([
                    scene.add_wheel(left, l, lo, self.tire.clone())?,
                    scene.add_wheel(right, r, ro, self.tire.clone())?,
                ])
            };
            let inner = if let Some(dual) = parts.dual {
                let half = 0.5 * dual.separation;
                if !half.is_finite() || half <= 0. {
                    return None;
                }
                let inside = pair(parts.wheels, [-half, half])?;
                outer_wheels[i] = Some(pair(dual.outer, [half, -half])?);
                inside
            } else {
                pair(parts.wheels, [0.; 2])?
            };
            wheels[2 * i..2 * i + 2].copy_from_slice(&inner);
        }
        let vehicle = VehicleAssembly {
            chassis,
            rear_chassis,
            steering,
            front,
            rear,
            bars,
            wheels,
            outer_wheels,
            brakes,
            line,
            driven: self.driven.clone(),
            wheelbase: self.wheelbase,
        };
        let result = finish(vehicle, &scene, &mut shafts, &mut links)?;
        *world = scene;
        *train = shafts;
        *couplings = links;
        Some(result)
    }
}
