//! Assemble vehicles from Chrono WheeledVehicle manifests.
//!
//! Callers provide the parts by their exact names. The library never opens
//! paths from a manifest. The tire and powertrain are chosen separately.
use crate::{
    antiroll::{AntirollBar, AntirollBarSpec},
    axle::{
        DoubleAxle, DoubleSpec, GenericAxle, GenericSpec, GuidedAxle, GuidedSpec, LeafAxle,
        LeafSpec, MultiLinkAxle, MultiLinkSpec, ReducedAxle, ReducedSpec, RigidAxle, RigidAxleSpec,
        SaeAxle, SaeSpec, SemiAxle, SemiSpec, SingleAxle, SingleSpec, SolidAxle, SolidSpec,
        StrutAxle, StrutSpec, ThreeLinkAxle, ThreeLinkSpec, TruckAxle, TruckSpec,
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

mod axles;
mod balancer;
mod json;
mod parts;
mod report;
mod restart;
mod simple;
mod sync;
mod tandem;
mod test_rig;
mod torsion;
mod trailer;
mod walking;
mod xwd;
pub use axles::Trailer;
pub use balancer::{Balancer, BalancerSpec};
pub use json::ManifestFiles;
pub use parts::{LinePart, ModelVehicleSpec, NO_PART};
pub use report::{LoggedPart, ViolationBlock};
pub use restart::{BodyMotion, TireHistory, VehicleState, MAX_RESTART_ITEMS};
pub(crate) use sync::{add_chassis_load, update_chassis_loads, world_load, ExternalLoad};
pub use sync::{ChassisLoad, WheeledVehicle, MAX_CHASSIS_LOADS, RELOCATION_SPACING};
pub(crate) use test_rig::PlotClock;
pub use test_rig::{
    RigActuator, RigCylinder, RigPlot, RigPlotSample, RigVisualization, SuspensionRigAxle,
    SuspensionRigDataDriver, SuspensionRigInputs, SuspensionRigInteractiveDriver,
    SuspensionRigKind, SuspensionRigModel, SuspensionRigSpec, SuspensionRigStep, SuspensionTestRig,
};

/// `ChWheeledVehicle::GetMaxSteeringAngle`, `asin(wheelbase / (radius -
/// track / 2))`, at installation. The track is `GetWheeltrack(0)`, twice the
/// spindle Y of the first suspension, here the lateral distance between its
/// two spindles in the chassis reference frame. Some(None) when the ratio has
/// no arcsine (NaN in the compiled class); None when an ID does not match
/// the system. Lengths in metres, the angle in radians.
pub(crate) fn estimate_steering_angle(
    world: &System,
    chassis: &Chassis,
    [left, right]: [usize; 2],
    wheelbase: f64,
    radius: f64,
) -> Option<Option<f64>> {
    let reference = chassis.reference_frame(world)?;
    let y = |id| {
        Some(
            reference
                .inverse_transform_point(world.body(id)?.frame().position)
                .y,
        )
    };
    let track = y(left)? - y(right)?;
    let ratio = wheelbase / (radius - 0.5 * track);
    Some((-1. ..=1.).contains(&ratio).then(|| ratio.asin()))
}

/// Composite mass properties of a subsystem's bodies in its own frame, as
/// the UpdateInertiaProperties of ChBalancer and ChAntirollBarRSD compute
/// them: mass in kg, center of mass in m and inertia about it in kg·m², the
/// last two in `frame` (the subsystem frame in world coordinates). Returns
/// None for a missing body, a degenerate tensor or a nonfinite frame.
pub fn part_inertia(
    world: &System,
    bodies: &[usize],
    frame: Frame,
) -> Option<crate::composite::MassProperties> {
    if !frame.position.is_finite() || !frame.rotation.is_finite() {
        return None;
    }
    let parts = bodies
        .iter()
        .map(|&id| world.body(id).cloned())
        .collect::<Option<Vec<_>>>()?;
    let total = crate::composite::aggregate(&parts)?;
    // Subsystem axes in world coordinates: the columns of R, so that the
    // local tensor is R^T I R.
    let axes = [Vec3::X, Vec3::Y, Vec3::Z].map(|e| frame.rotation.rotate(e));
    let mut inertia = [[0.; 3]; 3];
    for (i, a) in axes.iter().enumerate() {
        for (j, b) in axes.iter().enumerate() {
            let [a, b] = [a, b].map(|v| [v.x, v.y, v.z]);
            inertia[i][j] = (0..3)
                .map(|k| {
                    (0..3)
                        .map(|l| a[k] * total.inertia[k][l] * b[l])
                        .sum::<f64>()
                })
                .sum();
        }
    }
    let d = total.com - frame.position;
    let com = Vec3::new(d.dot(axes[0]), d.dot(axes[1]), d.dot(axes[2]));
    (com.is_finite() && inertia.iter().flatten().all(|v| v.is_finite())).then_some(
        crate::composite::MassProperties {
            mass: total.mass,
            com,
            inertia,
        },
    )
}
pub use simple::SimpleDrive;
pub use tandem::{
    MultiAxleAssembly, MultiAxleDefinition, MultiAxleSpec, MultiAxleVehicle, SimpleAxlesSpec,
    XwdVehicle, XwdVehicleSpec,
};
pub use torsion::{TorsionTruckSpec, TorsionTruckVehicle};
pub use trailer::{TrailerAssembly, TrailerSpec};
pub use walking::{WalkingBeamSpec, WalkingBeamVehicle};
pub use xwd::XwdDrive;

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
    Column(Box<PitmanSpec>, crate::steering::ColumnSpec),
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
    Generic(Box<GenericSpec>),
    Guided(Box<GuidedSpec>),
    Sae(Box<SaeSpec>),
    Reduced(Box<ReducedSpec>),
    Double(Box<DoubleSpec>),
    Solid(Box<SolidSpec>),
    Truck(Box<TruckSpec>),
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
    /// `Minimum Turning Radius` in metres; 20 when the file has none, as
    /// `ChWheeledVehicle::GetMinTurningRadius`.
    pub turning_radius: f64,
    /// `Maximum Steering Angle (deg)` in radians, or None when the file has
    /// none: [crate::wheeled::sync::WheeledVehicle::max_steering_angle] then
    /// derives it from the turning radius.
    pub steering_angle: Option<f64>,
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub enum Steering {
    Rack(Rack),
    Rotary(RotaryArm),
    Pitman(PitmanArm),
    Column(crate::steering::PitmanColumn),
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
            Self::Column(p) => p.link,
            Self::Articulated { link, .. } => link,
        }
    }

    /// ID for [crate::steering::set_steering] or [NO_PART] for a shaft motor.
    pub fn actuator(self) -> usize {
        match self {
            Self::Rack(r) => r.actuator,
            Self::Rotary(r) => r.actuator,
            Self::Pitman(p) => p.actuator,
            Self::Column(_) => NO_PART,
            Self::Articulated { actuator, .. } => actuator,
        }
    }
}

#[derive(Clone, Debug, PartialEq)]
pub enum Axle {
    Rigid(RigidAxle),
    Leaf(Box<LeafAxle>),
    Generic(Box<GenericAxle>),
    Guided(Box<GuidedAxle>),
    Sae(Box<SaeAxle>),
    Reduced(Box<ReducedAxle>),
    Double(Box<DoubleAxle>),
    Solid(Box<SolidAxle>),
    Truck(Box<TruckAxle>),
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
            Self::Rigid(_)
            | Self::Leaf(_)
            | Self::Guided(_)
            | Self::Sae(_)
            | Self::Solid(_)
            | Self::Truck(_) => None,
            Self::Generic(a) => a.antiroll,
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
            Self::Generic(a) => a.spindles,
            Self::Guided(a) => a.base.spindles,
            Self::Sae(a) => a.base.spindles,
            Self::Reduced(a) => a.spindles,
            Self::Double(a) => a.spindles,
            Self::Strut(a) => a.spindles,
            Self::Solid(a) => a.spindles,
            Self::Truck(a) => a.spindles,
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
            Self::Generic(a) => a.hubs,
            Self::Guided(a) => a.base.hubs,
            Self::Sae(a) => a.base.hubs,
            Self::Reduced(a) => a.hubs,
            Self::Double(a) => a.hubs,
            Self::Strut(a) => a.hubs,
            Self::Solid(a) => a.hubs,
            Self::Truck(a) => a.hubs,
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
            Self::Generic(a) => a.shafts,
            Self::Guided(a) => a.base.shafts,
            Self::Sae(a) => a.base.shafts,
            Self::Reduced(a) => a.shafts,
            Self::Double(a) => a.shafts,
            Self::Strut(a) => a.shafts,
            Self::Solid(a) => a.shafts,
            Self::Truck(a) => a.shafts,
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
        chassis: Chassis,
        axles: [&Axle; 2],
    ) -> Option<ShaftDriveline> {
        if self.wheelbase <= 0. || !matches!(self.driven.as_slice(), [0] | [1] | [0, 1] | [1, 1]) {
            return None;
        }
        let driven: Vec<_> = self
            .driven
            .iter()
            .flat_map(|&i| axles[i].shafts())
            .collect();
        self.line
            .in_chassis_frame(chassis.reference.rotation)
            .install(scene, shafts, links, chassis.body, &driven)
    }
}

impl<D> VehicleDefinition<D, BrakePart> {
    fn install_brakes(
        &self,
        scene: &mut System,
        shafts: &mut Train,
        links: &mut Couplings,
        supports: &[Chassis; 2],
        axles: [&Axle; 2],
    ) -> Option<[WheelBrake; 4]> {
        let mut brakes = [WheelBrake::Hub(0); 4];
        for (i, axle) in axles.into_iter().enumerate() {
            let pair = self.axles[i].install_brake_pair(scene, shafts, links, supports[i], axle)?;
            brakes[2 * i..2 * i + 2].copy_from_slice(&pair);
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
            &[Chassis; 2],
            [&Axle; 2],
        ) -> Option<(L, [H; 4])>,
        finish: impl FnOnce(VehicleAssembly<L, H>, &System, &mut Train, &mut Couplings) -> Option<T>,
    ) -> Option<T> {
        if !self.wheelbase.is_finite()
            || self.chassis.driver.is_none()
            || !spin.iter().all(|v| v.is_finite())
        {
            return None;
        }
        let mut scene = world.clone();
        let mut shafts = train.clone();
        let mut links = couplings.clone();
        let chassis = self.chassis.install(&mut scene, frame, speed, false)?;
        let mut rear_chassis = None;
        let steering = match &self.steering {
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
            SteeringSpec::Column(arm, column) => Steering::Column(column.install(
                arm,
                (&mut scene, &mut shafts, &mut links),
                chassis.body,
                chassis.reference * self.mount,
            )?),
            other => other.install_link(&mut scene, chassis, self.mount)?,
        };
        let tie_rod = rear_chassis.is_none().then_some(steering.link());
        let front = self.axles[0].install_suspension(
            &mut scene,
            &mut shafts,
            &mut links,
            chassis,
            [spin[0], spin[1]],
            tie_rod,
        )?;
        let rear = self.axles[1].install_suspension(
            &mut scene,
            &mut shafts,
            &mut links,
            rear_chassis.unwrap_or(chassis),
            [spin[2], spin[3]],
            None,
        )?;
        let axles = [&front, &rear];
        let supports = &[chassis, rear_chassis.unwrap_or(chassis)];
        let (line, brakes) = drive(&mut scene, &mut shafts, &mut links, supports, axles)?;
        let mut wheels = [0; 4];
        let mut outer_wheels = [None; 2];
        let mut bars = [None; 2];
        for (i, axle) in axles.into_iter().enumerate() {
            let parts = &self.axles[i];
            let MountedWheels { bar, inner, outer } =
                parts.install_wheels(&mut scene, chassis, axle, self.tire.as_ref())?;
            bars[i] = bar;
            outer_wheels[i] = outer;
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

impl SteeringSpec {
    fn install_link(&self, scene: &mut System, chassis: Chassis, mount: Frame) -> Option<Steering> {
        if !mount.rotation.is_finite() || mount.rotation.norm() < f64::MIN_POSITIVE {
            return None;
        }
        let mount = chassis.reference * Frame::new(mount.position, mount.rotation);
        let body = chassis.body;
        Some(match self {
            Self::Rack(s) => Steering::Rack(s.install(scene, body, mount)?),
            Self::Rotary(s) => Steering::Rotary(s.install(scene, body, mount)?),
            Self::Pitman(s) => Steering::Pitman(s.install(scene, body, mount)?),
            Self::Articulated { .. } | Self::Column(..) => return None,
        })
    }
}

impl AxleSpec<BrakePart> {
    fn install_brake_pair(
        &self,
        scene: &mut System,
        shafts: &mut Train,
        links: &mut Couplings,
        support: Chassis,
        axle: &Axle,
    ) -> Option<[WheelBrake; 2]> {
        let mut brakes = [WheelBrake::Hub(0); 2];
        for (j, part) in self.brakes.iter().enumerate() {
            brakes[j] = part.install(scene, shafts, links, support, axle, j)?;
        }
        Some(brakes)
    }
}

impl BrakePart {
    /// Install the brake on the left (0) or right (1) wheel of `axle`.
    fn install(
        &self,
        scene: &mut System,
        shafts: &mut Train,
        links: &mut Couplings,
        support: Chassis,
        axle: &Axle,
        side: usize,
    ) -> Option<WheelBrake> {
        Some(match self {
            Self::Hub(b) if !b.tracked => {
                WheelBrake::Hub(b.install(scene, axle.hubs()[side], false)?)
            }
            // These suspensions use ChBrakeShafts' chassis fallback.
            Self::Shaft(b) if !b.tracked => WheelBrake::Shaft(b.install_mounted(
                scene,
                shafts,
                links,
                support.body,
                axle.shafts()[side],
                support.reference.rotation,
            )?),
            _ => return None,
        })
    }
}

struct MountedWheels {
    bar: Option<AntirollBar>,
    inner: [usize; 2],
    outer: Option<[usize; 2]>,
}

impl SuspensionSpec {
    /// `ChSuspension::IsSteerable` of the template: true for the families
    /// that can take tie rods (double and single wishbone, MacPherson strut,
    /// multi-link, solid axle and the toe-bar variants), the
    /// `Steerable` key of a generic suspension, false for the rigid,
    /// three-link IRS, semi-trailing arm and plain leaf, push-pipe, Panhard,
    /// De Dion and solid three-link axles. `ChWheeledVehicle::ApplyParkingBrake`
    /// locks the spindles of the axles whose suspension is not steerable,
    /// whether or not a steering mechanism drives them.
    pub fn steerable(&self) -> bool {
        match self {
            Self::Rigid(_) | Self::Three(_) | Self::Semi(_) => false,
            Self::Leaf(s) => s.steering.is_some(),
            Self::Sae(s) => s.base.steering.is_some(),
            Self::Guided(s) => s.base.steering.is_some(),
            Self::Truck(s) => s.steering.is_some(),
            Self::Generic(s) => s.steerable,
            Self::Reduced(_)
            | Self::Double(_)
            | Self::Solid(_)
            | Self::Strut(_)
            | Self::Single(_)
            | Self::Multi(_) => true,
        }
    }

    /// Install the suspension on the chassis body `body` at `origin`, an
    /// offset in the body frame in metres. `rates` are the initial left and
    /// right wheel spins in rad/s. A steering link body takes the tie rods of
    /// steerable suspensions. Rigid, three-link and semi-trailing suspensions
    /// have no steering connection and return None when given one.
    #[allow(clippy::too_many_arguments)]
    pub fn install(
        &self,
        scene: &mut System,
        shafts: &mut Train,
        links: &mut Couplings,
        body: usize,
        origin: Vec3,
        rates: [f64; 2],
        link: Option<usize>,
    ) -> Option<Axle> {
        Some(match self {
            SuspensionSpec::Rigid(s) if link.is_none() => {
                Axle::Rigid(s.install(scene, shafts, links, body, origin, rates)?)
            }
            SuspensionSpec::Three(s) if link.is_none() => Axle::Three(Box::new(
                s.install(scene, shafts, links, body, origin, rates)?,
            )),
            SuspensionSpec::Semi(s) if link.is_none() => Axle::Semi(Box::new(
                s.install(scene, shafts, links, body, origin, rates)?,
            )),
            SuspensionSpec::Reduced(s) => Axle::Reduced(Box::new(
                s.install(scene, shafts, links, body, origin, rates, link)?,
            )),
            SuspensionSpec::Double(s) => Axle::Double(Box::new(
                s.install(scene, shafts, links, body, origin, rates, link)?,
            )),
            SuspensionSpec::Strut(s) => Axle::Strut(Box::new(
                s.install(scene, shafts, links, body, origin, rates, link)?,
            )),
            SuspensionSpec::Single(s) => Axle::Single(Box::new(
                s.install(scene, shafts, links, body, origin, rates, link)?,
            )),
            SuspensionSpec::Leaf(s) => Axle::Leaf(Box::new(
                s.install(scene, shafts, links, body, origin, rates, link)?,
            )),
            SuspensionSpec::Guided(s) => Axle::Guided(Box::new(
                s.install(scene, shafts, links, body, origin, rates, link)?,
            )),
            SuspensionSpec::Multi(s) => Axle::Multi(Box::new(
                s.install(scene, shafts, links, body, origin, rates, link)?,
            )),
            SuspensionSpec::Solid(s) => Axle::Solid(Box::new(
                s.install(scene, shafts, links, body, origin, rates, link)?,
            )),
            SuspensionSpec::Truck(s) => Axle::Truck(Box::new(
                s.install(scene, shafts, links, body, origin, rates, link)?,
            )),
            SuspensionSpec::Generic(s) => Axle::Generic(Box::new(
                s.install(scene, shafts, links, body, origin, rates, link)?,
            )),
            SuspensionSpec::Sae(s) => Axle::Sae(Box::new(
                s.install(scene, shafts, links, body, origin, rates, link)?,
            )),
            SuspensionSpec::Rigid(_) | SuspensionSpec::Three(_) | SuspensionSpec::Semi(_) => {
                return None
            }
        })
    }
}

impl<B> AxleSpec<B> {
    fn install_suspension(
        &self,
        scene: &mut System,
        shafts: &mut Train,
        links: &mut Couplings,
        support: Chassis,
        rates: [f64; 2],
        link: Option<usize>,
    ) -> Option<Axle> {
        let (body, at) = (support.body, self.location);
        if support.reference.rotation == Quat::IDENTITY {
            let origin = support.reference.transform_point(at);
            return self
                .suspension
                .install(scene, shafts, links, body, origin, rates, link);
        }
        // Products of inertia turn the principal axes of the chassis body away
        // from the vehicle axes, in which these templates place their parts.
        Some(match &self.suspension {
            SuspensionSpec::Double(s) => Axle::Double(Box::new(
                s.install_mounted(scene, shafts, links, support, at, rates, link)?,
            )),
            SuspensionSpec::Strut(s) => Axle::Strut(Box::new(
                s.install_mounted(scene, shafts, links, support, at, rates, link)?,
            )),
            SuspensionSpec::Solid(s) => Axle::Solid(Box::new(
                s.install_mounted(scene, shafts, links, support, at, rates, link)?,
            )),
            SuspensionSpec::Leaf(s) => Axle::Leaf(Box::new(
                s.install_mounted(scene, shafts, links, support, at, rates, link, None)?,
            )),
            _ => return None,
        })
    }

    fn install_wheels(
        &self,
        scene: &mut System,
        chassis: Chassis,
        axle: &Axle,
        tire: Option<&FialaTire>,
    ) -> Option<MountedWheels> {
        let mut bar_id = None;
        let mut outer = None;
        if let Some((bar, location)) = self.bar {
            bar_id = Some(bar.install_mounted(
                scene,
                chassis.body,
                axle.antiroll_supports()?,
                chassis.reference.transform_point(location),
                chassis.reference.rotation,
            )?);
        }
        // ChAxle installs the inside pair first. Right-side offsets
        // have the opposite sign in the spindle's local Y direction.
        let [left, right] = axle.spindles();
        let mut pair = |[l, r]: [WheelSpec; 2], [lo, ro]: [f64; 2]| {
            Some([
                scene.add_wheel(left, l, lo, tire.cloned())?,
                scene.add_wheel(right, r, ro, tire.cloned())?,
            ])
        };
        let inner = if let Some(dual) = self.dual {
            let half = 0.5 * dual.separation;
            if !half.is_finite() || half <= 0. {
                return None;
            }
            let inside = pair(self.wheels, [-half, half])?;
            outer = Some(pair(dual.outer, [half, -half])?);
            inside
        } else {
            pair(self.wheels, [0.; 2])?
        };

        Some(MountedWheels {
            bar: bar_id,
            inner,
            outer,
        })
    }
}
