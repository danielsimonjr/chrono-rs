//! `ChSuspensionTestRigPlatform` and `ChSuspensionTestRigPushrod` solved on a
//! [WheeledVehicle]: the posts, the linear actuators and `Advance`.
use super::{SuspensionRigInputs, SuspensionRigKind, SuspensionRigStep, SuspensionTestRig};
use crate::{
    coupled::Couplings,
    drive::Drive,
    joints::Joint,
    math::Vec3,
    physics::{Body, Error as PhysicsError, System},
    shaft::{checkpoint::Train, Error, MotorFunction, SetpointState},
    terrain::Terrain,
    vehicle_core::DriverCommands,
    wheel::Side,
    wheeled::{SuspensionRigAxle, WheeledVehicle},
};

/// Largest speed in m/s at which an actuator corrects its position, as the
/// default recovery speed of a ChSystem.
const RECOVERY_SPEED: f64 = 0.6;

/// One linear actuator (`ChLinkMotorLinearPosition`) from the chassis to a post
/// or a spindle.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct RigActuator {
    /// The motor in [System::joints].
    pub motor: usize,
    /// The body that the motor moves: the post of a platform rig, the spindle of
    /// a pushrod rig.
    pub body: usize,
}

/// A suspension test rig on a two-axle vehicle whose chassis is fixed and whose
/// driveline is disconnected. `GetVehicle` is the vehicle that every call takes.
///
/// The tires of a tested axle see a horizontal road at the height that their post
/// had at the start of the step before, as `Advance` updates the terrain after
/// `Synchronize`; in the first step, and with a pushrod rig in all steps, there
/// is no road (height -1000 m). With [SuspensionTestRig::compiled_quirks] the
/// contact point of that road lies at Z = 0 whatever its height
/// ([SuspensionTestRig::terrain_sample]), so the tires press on the plane Z = 0.
/// The tire loads act on the spindles only, as those of every ChTire, so the
/// actuators of a platform rig carry the weight and the inertia of the posts.
#[derive(Clone, Debug, PartialEq)]
pub struct SuspensionRigModel {
    /// The input stage. Set its `compiled_quirks` with [Self::install].
    stage: SuspensionTestRig,
    axles: Vec<usize>,
    actuators: Vec<[RigActuator; 2]>,
    /// The wheels of each tested axle.
    wheels: Vec<Vec<usize>>,
}

fn axle_wheels(vehicle: &WheeledVehicle, axle: usize) -> Option<Vec<usize>> {
    let inner = vehicle.car.wheels.get(2 * axle..2 * axle + 2)?;
    let outer = vehicle.car.outer_wheels.get(axle)?;
    Some(
        inner
            .iter()
            .chain(outer.iter().flatten())
            .copied()
            .collect(),
    )
}

impl SuspensionRigModel {
    /// The constructor and `Initialize`: fix the chassis bodies, disconnect the
    /// driveline and build the rig of `kind` on the vehicle axles `axles` with the
    /// displacement limit and the ride height in m of [SuspensionTestRig::new].
    /// A platform rig adds a post of 100 kg with unit inertia under each spindle,
    /// at the tire radius of the left wheel below it. The vehicle must stand
    /// at the origin without a step taken. None, with everything unchanged, for an
    /// axle that does not exist or repeats, a tested wheel without a tire with a
    /// force law (the C++ constructor of a rig throws without a tire), or input
    /// that [SuspensionTestRig::new] refuses.
    pub fn install(
        kind: SuspensionRigKind,
        vehicle: &mut WheeledVehicle,
        (world, train): (&mut System, &mut Train),
        axles: &[usize],
        limit: f64,
        ride_height: f64,
        compiled_quirks: bool,
    ) -> Option<Self> {
        let repeated = |i: usize| axles[..i].contains(&axles[i]);
        if (0..axles.len()).any(repeated) {
            return None;
        }
        let (mut car, mut scene, mut shafts) = (vehicle.clone(), world.clone(), train.clone());
        let mut layout = Vec::with_capacity(axles.len());
        let mut wheels = Vec::with_capacity(axles.len());
        for &axle in axles {
            let list = axle_wheels(&car, axle)?;
            for &wheel in &list {
                scene.tire_report(wheel)?;
            }
            layout.push(SuspensionRigAxle {
                spindle: [
                    car.spindle(&scene, axle, Side::Left)?.frame.position,
                    car.spindle(&scene, axle, Side::Right)?.frame.position,
                ],
                tire_radius: scene.tire_radius(list[0])?,
            });
            wheels.push(list);
        }
        let mut stage = SuspensionTestRig::new(kind, &layout, limit, ride_height)?;
        stage.compiled_quirks = compiled_quirks;
        let chassis = car.car.chassis.body;
        for part in std::iter::once(&car.car.chassis).chain(&car.car.rear_chassis) {
            scene.body_mut(part.body)?.fixed = true;
        }
        car.disconnect_driveline(&mut shafts)?;
        let mut actuators = Vec::with_capacity(axles.len());
        for (i, &axle) in axles.iter().enumerate() {
            let mut pair = [RigActuator { motor: 0, body: 0 }; 2];
            for (side, slot) in [Side::Left, Side::Right].into_iter().zip(&mut pair) {
                let start = stage.posts(i)?[side as usize];
                let body = match kind {
                    SuspensionRigKind::Platform => {
                        let mut post =
                            Body::new(SuspensionTestRig::POST_MASS, Vec3::new(1., 1., 1.)).ok()?;
                        post.position = start;
                        let id = scene.add_body(post);
                        let guide = Joint::prismatic(chassis, id, start, Vec3::Z, scene.bodies())?;
                        scene.joints.push(guide);
                        id
                    }
                    SuspensionRigKind::Pushrod => *[&car.car.front, &car.car.rear]
                        .get(axle)?
                        .spindles()
                        .get(side as usize)?,
                };
                let state = SetpointState {
                    clock: scene.time(),
                    ..SetpointState::default()
                };
                let drive = Drive::linear_position(
                    chassis,
                    body,
                    start,
                    Vec3::Z,
                    MotorFunction::Setpoint(state),
                    RECOVERY_SPEED,
                    scene.bodies(),
                )?;
                scene.joints.push(Joint::Drive(drive));
                *slot = RigActuator {
                    motor: scene.joints.len() - 1,
                    body,
                };
            }
            actuators.push(pair);
        }
        let model = Self {
            stage,
            axles: axles.to_vec(),
            actuators,
            wheels,
        };
        let away = vec![[-1000.; 2]; axles.len()];
        model.lay_road(&mut scene, &away)?;
        (*vehicle, *world, *train) = (car, scene, shafts);
        Some(model)
    }

    /// The input stage: delay, offsets, references and ride height law.
    pub fn stage(&self) -> &SuspensionTestRig {
        &self.stage
    }

    /// The tested vehicle axles.
    pub fn axles(&self) -> &[usize] {
        &self.axles
    }

    /// The left and right actuator of tested axle `axle`.
    pub fn actuators(&self, axle: usize) -> Option<[RigActuator; 2]> {
        self.actuators.get(axle).copied()
    }

    /// `Advance`: one step of `step` seconds. `inputs` are those of the driver
    /// before its synchronization at the present time ([SuspensionTestRig::advance]).
    /// The steering goes to the vehicle, the setpoints to the actuators, which
    /// correct toward the setpoint of the step before with the rate of this one, as
    /// the linearized implicit Euler stepper does ([Drive::set_stale_residual]).
    /// An error leaves the rig, the vehicle and the systems unchanged.
    pub fn advance(
        &mut self,
        vehicle: &mut WheeledVehicle,
        (world, train, couplings): (&mut System, &mut Train, &mut Couplings),
        inputs: &SuspensionRigInputs,
        step: f64,
    ) -> Result<SuspensionRigStep, Error> {
        let (mut car, mut scene) = (vehicle.clone(), world.clone());
        let (mut shafts, mut links) = (train.clone(), couplings.clone());
        let mut stage = self.stage.clone();
        let mut prepare = || {
            let time = scene.time();
            let done = stage.advance(time, inputs, &self.spindle_heights(&car, &scene)?)?;
            let mut commands = DriverCommands::default();
            commands.set_steering(done.steering).then_some(())?;
            car.synchronize(&mut scene, &mut shafts, &commands)?;
            for (i, pair) in self.actuators.iter().enumerate() {
                for (side, actuator) in pair.iter().enumerate() {
                    let Some(Joint::Drive(drive)) = scene.joints.get_mut(actuator.motor) else {
                        return None;
                    };
                    let state = drive.setpoint()?;
                    let command = SetpointState {
                        value: stage.actuator_motion(done.setpoint[i][side]),
                        rate: stage.actuator_motion(done.setpoint_speed[i][side]),
                        last_x: state.clock,
                        ..state
                    };
                    drive.set_setpoint(command).then_some(())?;
                }
            }
            Some((done, self.actuator_heights(&scene)?))
        };
        let (done, heights) = prepare().ok_or(Error::World(PhysicsError::InvalidExternal))?;
        car.advance(&mut scene, &mut shafts, &mut links, step)?;
        self.lay_road_with(&stage, &mut scene, &heights)
            .ok_or(Error::World(PhysicsError::InvalidExternal))?;
        self.stage = stage;
        (*vehicle, *world, *train, *couplings) = (car, scene, shafts, links);
        Ok(done)
    }

    /// `GetActuatorForce` of tested axle `axle` in N: the force of the motor on the
    /// post or spindle along +Z in the last step. None before the first step.
    pub fn actuator_force(&self, world: &System, axle: usize, side: Side) -> Option<f64> {
        world.drive_reaction(self.actuators.get(axle)?[side as usize].motor)
    }

    /// `GetWheelTravel` of tested axle `axle` in m.
    pub fn wheel_travel(
        &self,
        vehicle: &WheeledVehicle,
        world: &System,
        axle: usize,
        side: Side,
    ) -> Option<f64> {
        let at = *self.axles.get(axle)?;
        let z = vehicle.spindle(world, at, side)?.frame.position.z;
        self.stage
            .wheel_travel(axle, side as usize, world.time(), z)
    }

    /// `GetRideHeight` of tested axle `axle` in m.
    pub fn ride_height(&self, world: &System, axle: usize) -> Option<f64> {
        let heights = *self.actuator_heights(world)?.get(axle)?;
        let radius = world.tire_radius(*self.wheels.get(axle)?.first()?)?;
        self.stage.ride_height(axle, heights, radius)
    }

    fn spindle_heights(&self, vehicle: &WheeledVehicle, world: &System) -> Option<Vec<[f64; 2]>> {
        let z = |axle, side| Some(vehicle.spindle(world, axle, side)?.frame.position.z);
        self.axles
            .iter()
            .map(|&a| Some([z(a, Side::Left)?, z(a, Side::Right)?]))
            .collect()
    }

    fn actuator_heights(&self, world: &System) -> Option<Vec<[f64; 2]>> {
        let z = |a: &RigActuator| Some(world.body(a.body)?.position.z);
        self.actuators
            .iter()
            .map(|[l, r]| Some([z(l)?, z(r)?]))
            .collect()
    }

    fn lay_road(&self, world: &mut System, heights: &[[f64; 2]]) -> Option<()> {
        self.lay_road_with(&self.stage, world, heights)
    }

    /// Give each tested wheel the road of `TestRigTerrain` for the post heights.
    fn lay_road_with(
        &self,
        stage: &SuspensionTestRig,
        world: &mut System,
        heights: &[[f64; 2]],
    ) -> Option<()> {
        for &wheel in self.wheels.iter().flatten() {
            let center = world.wheel_state(wheel)?.position;
            let road = stage.terrain_sample(center, heights)?;
            let mut terrain = Terrain::flat(road.height, road.friction)?;
            terrain.set_point_height(road.point.z).then_some(())?;
            world.set_wheel_terrain(wheel, terrain).then_some(())?;
        }
        Some(())
    }
}
