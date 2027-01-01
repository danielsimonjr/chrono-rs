//! `ChVehicleCosimTrackedVehicleNode`: the tracked MBS node of the vehicle
//! co-simulation for a `ChTrackedVehicle` with its powertrain. The node places
//! the vehicle at the initial location raised by the terrain height with the
//! initial yaw, reports the shoes of both tracks (left then right), the ground
//! contact geometry and mass of the first left shoe and the sprocket addendum
//! radius, caches the forces received for each shoe and passes them to the
//! vehicle at the next synchronization, with the inputs of its driver (taken
//! before the driver synchronizes, as in the C++, so they lag one step) or,
//! without a driver, throttle 0.5. An attached DBP rig disconnects the
//! driveline and drives both sprocket axles at the speed of the rig's motor
//! function, with zero steering, throttle and braking
//! (`TrackedVehicleDBPDriver`). The sprocket axle shafts turn the gears about
//! -Y, so the axles turn at minus the motor speed and the tracks move forward;
//! `compiled_quirks` turns them at plus the motor speed, backward, as the
//! compiled C++ does.
//!
//! [TrackedVehicleModel] is what the node needs from `ChTrackedVehicle`.
//! [InitialTrackedVehicle] provides it from the port's tracked vehicle parts
//! (`TrackedVehicle` files) at its initialized configuration: the shoe states,
//! geometry and mass, the sprocket radius and the chassis position. This model
//! stops after initialization and the exchange of step 0. For dynamics and
//! shoe contacts use [super::stepped_tracked::SteppedTrackedVehicle]. Units are SI.

use super::dbp::RampToConstant;
use super::geometry::CosimGeometry;
use super::nodes::{TerrainNode, TrackedMbs, TrackedMbsNode, VehicleDriver};
use super::replay::{traffic_error, Recorder, Trace, TraceTerrain, Traffic};
use super::{serial, BodyState, CosimError, TerrainForce};
use crate::driveline::track::material_data;
use crate::driveline::track::{
    BodyKind, PlacedBody, ShapeKind, ShoeContact, TrackShoe, TrackedVehicleDescription,
    TrackedVehicleParts,
};
use crate::driver::DriverInputs;
use crate::math::{Frame, Quat, Vec3};
use crate::mbs_yaml::utils::{BoxShape, SphereShape};
use crate::physics::contact_material::ContactMaterialData;
use crate::vehicle_json::Object;

/// The `ChTrackedVehicle` calls of `ChVehicleCosimTrackedVehicleNode`; side 0
/// is the left track, side 1 the right one.
pub trait TrackedVehicleModel {
    /// `Initialize` at the chassis reference frame `pose` and
    /// `InitializePowertrain`.
    fn initialize(&mut self, pose: Frame) -> Result<(), CosimError>;
    /// `GetNumTrackShoes(side)`.
    fn num_shoes(&self, side: usize) -> usize;
    /// `GetTrackShoeState(side, shoe)`, absolute frame.
    fn shoe_state(&self, side: usize, shoe: usize) -> BodyState;
    /// `GetTrackShoe(LEFT, 0)->GetGroundContactGeometry()`.
    fn shoe_geometry(&self) -> CosimGeometry;
    /// `GetTrackShoe(LEFT, 0)->GetMass()`, kg.
    fn shoe_mass(&self) -> f64;
    /// `GetTrackAssembly(LEFT)->GetSprocket()->GetAddendumRadius()`, m.
    fn sprocket_addendum_radius(&self) -> f64;
    /// `GetChassisBody()->GetPos()`, m.
    fn chassis_position(&self) -> Vec3;
    /// `GetPos()`: the origin of the chassis reference frame, m; None before
    /// [TrackedVehicleModel::initialize].
    fn position(&self) -> Option<Vec3>;
    /// `GetChassis()->SetFixed`.
    fn set_chassis_fixed(&mut self, fixed: bool);
    /// `GetChTime`, s.
    fn time(&self) -> f64;
    /// `Synchronize(time, inputs, left shoe forces, right shoe forces)`.
    fn synchronize(
        &mut self,
        time: f64,
        inputs: &DriverInputs,
        forces: &[Vec<TerrainForce>; 2],
    ) -> Result<(), CosimError>;
    /// `DoStepDynamics(h)` of the node's system and `Advance(h)`.
    fn step(&mut self, h: f64) -> Result<(), CosimError>;
    /// `DisconnectDriveline`.
    fn disconnect_driveline(&mut self);
    /// `GetSprocket()->GetAxle()->SetPosDt(speed)` on both tracks, rad/s.
    fn set_sprocket_speed(&mut self, speed: f64);
}

/// `ChVehicleCosimTrackedVehicleNode` over a [TrackedVehicleModel].
pub struct TrackedVehicleNode<V: TrackedVehicleModel> {
    pub vehicle: V,
    /// `SetInitialLocation` (m) and `SetInitialYaw` (rad).
    pub init_loc: Vec3,
    pub init_yaw: f64,
    /// `SetChassisFixed`.
    pub chassis_fixed: bool,
    /// Turn the sprocket axles of the drawbar-pull driver at `+speed`, as
    /// `ChVehicleCosimTrackedVehicleNode.cpp` lines 51-52 do, which drives the
    /// tracks backward; the default `-speed` drives them forward, as the rig
    /// documents.
    pub compiled_quirks: bool,
    driver: Option<Box<dyn VehicleDriver>>,
    dbp_motor: Option<RampToConstant>,
    shoe_forces: [Vec<TerrainForce>; 2],
}

/// The line that `ChVehicleCosimTrackedVehicleNode::OnOutputData` appends to
/// `results.dat`: the time (s), the vehicle position `GetPos` (m) and the four
/// solver timers (step, setup, solve and update, s; wall-clock times in
/// Chrono), each in `std::scientific` with precision 7 and followed by two
/// spaces. None for a non-finite value.
pub fn tracked_results_line(time: f64, position: Vec3, timers: [f64; 4]) -> Option<String> {
    let [a, b, c, d] = timers;
    let values = [time, position.x, position.y, position.z, a, b, c, d];
    values
        .iter()
        .all(|v| v.is_finite())
        .then(|| super::dbp::scientific_line(&values))
}

/// The frame file of `OnOutputData` (`ChWriterCSV(" ")`): the time only, as
/// `WriteBodyInformation` writes nothing. None for a non-finite time.
pub fn tracked_frame_file(time: f64) -> Option<String> {
    let mut csv = crate::chrono_io::csv::CsvWriter::new(" ")?;
    csv.real(time)?.endl()?;
    Some(csv.file_text(""))
}

impl<V: TrackedVehicleModel> TrackedVehicleNode<V> {
    /// `OnOutputData` at the current state: the line of `results.dat` with
    /// the solver timers `timers` (s) and the frame file. None before
    /// `InitializeMBS` places the vehicle or for a non-finite value.
    pub fn output(&self, timers: [f64; 4]) -> Option<(String, String)> {
        let time = self.vehicle.time();
        Some((
            tracked_results_line(time, self.vehicle.position()?, timers)?,
            tracked_frame_file(time)?,
        ))
    }

    /// A node at the origin with yaw 0 and a free chassis, without a driver.
    pub fn new(vehicle: V) -> Self {
        Self {
            vehicle,
            init_loc: Vec3::ZERO,
            init_yaw: 0.,
            chassis_fixed: false,
            compiled_quirks: false,
            driver: None,
            dbp_motor: None,
            shoe_forces: [Vec::new(), Vec::new()],
        }
    }

    /// `SetDriver`; the DBP driver takes its place if a rig is attached.
    pub fn set_driver(&mut self, driver: Box<dyn VehicleDriver>) {
        self.driver = Some(driver);
    }

    /// The force cached for a shoe (`ApplyTrackShoeForce`), passed to the
    /// vehicle at the next step.
    pub fn shoe_force(&self, side: usize, shoe: usize) -> Option<&TerrainForce> {
        self.shoe_forces.get(side)?.get(shoe)
    }

    /// `PreAdvance`: the driver inputs (taken before the driver synchronizes;
    /// throttle 0.5 without a driver), then the vehicle synchronization with
    /// the cached shoe forces.
    fn pre_advance(&mut self) -> Result<(), CosimError> {
        let time = self.vehicle.time();
        let inputs = if let Some(motor) = &self.dbp_motor {
            // TrackedVehicleDBPDriver: zero steering and braking, the initial
            // zero throttle of ChDriver, both sprockets at the motor speed.
            let speed = motor.value(time);
            let speed = if self.compiled_quirks { speed } else { -speed };
            self.vehicle.set_sprocket_speed(speed);
            DriverInputs::default()
        } else if let Some(driver) = &mut self.driver {
            let inputs = driver.inputs();
            driver.synchronize(time);
            inputs
        } else {
            DriverInputs {
                throttle: 0.5,
                ..DriverInputs::default()
            }
        };
        self.vehicle.synchronize(time, &inputs, &self.shoe_forces)
    }
}

impl<V: TrackedVehicleModel> TrackedMbs for TrackedVehicleNode<V> {
    /// `InitializeMBS`: the vehicle at the initial location raised by the
    /// terrain height, rotated by the initial yaw about Z, the chassis fixed
    /// or free, and one cached force per shoe.
    fn initialize_mbs(
        &mut self,
        _terrain_size: [f64; 2],
        terrain_height: f64,
        _path: &[Vec3],
    ) -> Result<Vec<usize>, CosimError> {
        let half = self.init_yaw / 2.;
        let pose = Frame {
            position: self.init_loc + Vec3::new(0., 0., terrain_height),
            rotation: Quat::new(half.cos(), 0., 0., half.sin()),
        };
        self.vehicle.initialize(pose)?;
        self.vehicle.set_chassis_fixed(self.chassis_fixed);
        let counts = [self.vehicle.num_shoes(0), self.vehicle.num_shoes(1)];
        super::nodes::track_shoe_count(&counts)?;
        self.shoe_forces = counts.map(|n| vec![TerrainForce::default(); n]);
        Ok(counts.to_vec())
    }

    fn shoe_state(&self, track: usize, shoe: usize) -> BodyState {
        self.vehicle.shoe_state(track, shoe)
    }

    fn shoe_position(&self, track: usize, shoe: usize) -> Vec3 {
        self.vehicle.shoe_state(track, shoe).pos
    }

    /// `ApplyTrackShoeForce`: cache the force until the next step.
    fn apply_shoe_force(&mut self, track: usize, shoe: usize, force: &TerrainForce) {
        if let Some(slot) = self
            .shoe_forces
            .get_mut(track)
            .and_then(|v| v.get_mut(shoe))
        {
            *slot = *force;
        }
    }

    fn shoe_geometry(&self) -> CosimGeometry {
        self.vehicle.shoe_geometry()
    }

    fn shoe_mass(&self) -> f64 {
        self.vehicle.shoe_mass()
    }

    fn sprocket_addendum_radius(&self) -> f64 {
        self.vehicle.sprocket_addendum_radius()
    }

    fn chassis_position(&self) -> Vec3 {
        self.vehicle.chassis_position()
    }

    /// `PreAdvance`, the step of the system and `PostAdvance`.
    fn advance(&mut self, h: f64) -> Result<(), CosimError> {
        self.pre_advance()?;
        self.vehicle.step(h)
    }

    /// `OnInitializeDBPRig`: disconnect the driveline and drive the sprockets
    /// with the rig's motor function in place of any driver.
    fn on_initialize_dbp_rig(&mut self, motor: RampToConstant) -> Result<(), CosimError> {
        self.vehicle.disconnect_driveline();
        // The motor takes precedence over a driver in `pre_advance`.
        self.dbp_motor = Some(motor);
        Ok(())
    }
}

/// `ChTrackShoe::GetGroundContactGeometry`: the shapes of `contact` flagged "Ground Contact" with all the `materials` of the
/// shoe. An error for a shape other than a box or sphere.
pub(super) fn ground_geometry(
    contact: &ShoeContact,
    materials: Vec<ContactMaterialData>,
) -> Result<CosimGeometry, CosimError> {
    let bad = || CosimError::Invalid("unsupported tracked vehicle file");
    let mut geometry = CosimGeometry {
        materials,
        ..CosimGeometry::default()
    };
    for s in contact.ground_shapes() {
        let material = i32::try_from(s.material).map_err(|_| bad())?;
        match s.kind {
            ShapeKind::Box {
                center,
                rotation,
                size,
            } => geometry.boxes.push(BoxShape {
                pos: center,
                rot: rotation,
                dims: size,
                material,
                color: None,
            }),
            ShapeKind::Sphere { center, radius } => geometry.spheres.push(SphereShape {
                pos: center,
                radius,
                material,
                color: None,
            }),
            _ => return Err(bad()),
        }
    }
    Ok(geometry)
}

/// A tracked vehicle of the port's `TrackedVehicle` parts at its initialized
/// configuration (see the module documentation): it places every body and
/// reports the shoes, but refuses to step.
#[derive(Clone, Debug)]
pub struct InitialTrackedVehicle {
    parts: TrackedVehicleParts,
    geometry: CosimGeometry,
    shoes: [Vec<PlacedBody>; 2],
    chassis: Vec3,
    reference: Option<Vec3>,
    time: f64,
    chassis_fixed: bool,
    driveline_connected: bool,
    sprocket_speed: Option<f64>,
    inputs: DriverInputs,
}

impl InitialTrackedVehicle {
    /// `TrackedVehicle(system, vehicle_json)`: the text of a TrackedVehicle
    /// file and `read`, which maps a file name of the description (relative
    /// to the vehicle data directory) to its text. The shoe ground contact
    /// geometry takes the materials and the shapes flagged "Ground Contact"
    /// of the left shoe file. Band-bushing tracks send only the pad box and
    /// pad material. The tread and web contribute to the shared mass. This
    /// initial exchange does not enable band dynamics in the stepped node.
    pub fn from_files(
        vehicle_json: &str,
        mut read: impl FnMut(&str) -> Option<String>,
    ) -> Result<Self, CosimError> {
        let bad = || CosimError::Invalid("unsupported tracked vehicle file");
        let description = TrackedVehicleDescription::from_json(vehicle_json).ok_or_else(bad)?;
        let parts = description.load(&mut read).ok_or_else(bad)?;
        let shoe_text = read(&parts.tracks[0].description.shoes.file).ok_or_else(bad)?;
        let shoe = Object::parse_vehicle(&shoe_text).ok_or_else(bad)?;
        let left = &parts.tracks[0].shoe;
        let geometry = match (left, &parts.tracks[1].shoe) {
            (TrackShoe::Band(a), TrackShoe::Band(b))
                if a.ancf().is_none() && b.ancf().is_none() =>
            {
                let pad = a.contact_boxes()[2];
                let material = shoe
                    .object("Contact Materials")
                    .and_then(|m| m.object("Pad Material"))
                    .and_then(material_data)
                    .ok_or_else(bad)?;
                CosimGeometry {
                    materials: vec![material],
                    boxes: vec![BoxShape {
                        pos: pad.center,
                        rot: Quat::IDENTITY,
                        dims: pad.size,
                        material: 0,
                        color: None,
                    }],
                    ..CosimGeometry::default()
                }
            }
            (TrackShoe::Band(_), _) | (_, TrackShoe::Band(_)) => return Err(bad()),
            _ => {
                let materials = shoe
                    .object("Contact")
                    .and_then(|c| c.objects("Shoe Materials"))
                    .ok_or_else(bad)?
                    .iter()
                    .map(material_data)
                    .collect::<Option<Vec<_>>>()
                    .ok_or_else(bad)?;
                ground_geometry(left.contact().ok_or_else(bad)?, materials)?
            }
        };
        Ok(Self {
            parts,
            geometry,
            shoes: [Vec::new(), Vec::new()],
            chassis: Vec3::ZERO,
            reference: None,
            time: 0.,
            chassis_fixed: false,
            driveline_connected: true,
            sprocket_speed: None,
            inputs: DriverInputs::default(),
        })
    }

    /// The parts read from the files.
    pub fn parts(&self) -> &TrackedVehicleParts {
        &self.parts
    }

    /// `GetTrackShoeBody`: the body of shoe `shoe` on `side` (0 left, 1 right),
    /// with its mass in kg, center of mass in m and frame in the world. None
    /// before the vehicle is placed and for no such shoe.
    pub fn shoe_body(&self, side: usize, shoe: usize) -> Option<&PlacedBody> {
        self.shoes.get(side)?.get(shoe)
    }

    /// The last driver inputs passed to [TrackedVehicleModel::synchronize].
    pub fn inputs(&self) -> DriverInputs {
        self.inputs
    }

    /// Whether the driveline is connected and the imposed sprocket speed
    /// (rad/s), if any.
    pub fn sprocket_drive(&self) -> (bool, Option<f64>) {
        (self.driveline_connected, self.sprocket_speed)
    }

    /// Whether the chassis is fixed.
    pub fn chassis_fixed(&self) -> bool {
        self.chassis_fixed
    }
}

impl TrackedVehicleModel for InitialTrackedVehicle {
    /// Every body placed at `pose` ([TrackedVehicleParts::bodies]); the
    /// shoes of each side in order and the chassis center of mass.
    fn initialize(&mut self, pose: Frame) -> Result<(), CosimError> {
        let bodies = self
            .parts
            .bodies(pose)
            .ok_or(CosimError::Invalid("tracked vehicle pose"))?;
        let mut shoes: [Vec<PlacedBody>; 2] = [Vec::new(), Vec::new()];
        let mut chassis = None;
        for b in bodies {
            match (b.kind, b.side) {
                (BodyKind::Shoe, Some(side)) if side < 2 => shoes[side].push(b),
                (BodyKind::Chassis, None) => chassis = Some(b.com),
                _ => {}
            }
        }
        for s in &mut shoes {
            s.sort_by_key(|b| b.index);
        }
        self.chassis = chassis.ok_or(CosimError::Invalid("tracked vehicle without chassis"))?;
        self.reference = Some(pose.position);
        self.shoes = shoes;
        Ok(())
    }

    fn num_shoes(&self, side: usize) -> usize {
        self.shoes.get(side).map_or(0, Vec::len)
    }

    /// The pose of the shoe at rest; a zero state for no such shoe.
    fn shoe_state(&self, side: usize, shoe: usize) -> BodyState {
        self.shoe_body(side, shoe)
            .map_or_else(BodyState::default, |b| BodyState {
                pos: b.frame.position,
                rot: b.frame.rotation,
                lin_vel: Vec3::ZERO,
                ang_vel: Vec3::ZERO,
            })
    }

    fn shoe_geometry(&self) -> CosimGeometry {
        self.geometry.clone()
    }

    fn shoe_mass(&self) -> f64 {
        // ChTrackShoeDoublePin::InitializeInertiaProperties includes both
        // connector masses even when they share one rigid body.
        match &self.parts.tracks[0].shoe {
            TrackShoe::DoublePin(pin) => pin.mass + 2. * pin.connector_mass,
            shoe => shoe.mass(),
        }
    }

    fn sprocket_addendum_radius(&self) -> f64 {
        self.parts.tracks[0].sprocket.addendum_radius()
    }

    fn chassis_position(&self) -> Vec3 {
        self.chassis
    }

    fn position(&self) -> Option<Vec3> {
        self.reference
    }

    fn set_chassis_fixed(&mut self, fixed: bool) {
        self.chassis_fixed = fixed;
    }

    fn time(&self) -> f64 {
        self.time
    }

    fn synchronize(
        &mut self,
        _time: f64,
        inputs: &DriverInputs,
        _forces: &[Vec<TerrainForce>; 2],
    ) -> Result<(), CosimError> {
        self.inputs = *inputs;
        Ok(())
    }

    /// Refused: this vehicle holds its initial state only.
    fn step(&mut self, _h: f64) -> Result<(), CosimError> {
        Err(CosimError::Invalid(
            "an initial tracked vehicle does not step",
        ))
    }

    fn disconnect_driveline(&mut self) {
        self.driveline_connected = false;
    }

    fn set_sprocket_speed(&mut self, speed: f64) {
        self.sprocket_speed = Some(speed);
    }
}

/// A [TrackedVehicleNode] over an [InitialTrackedVehicle] run beside a
/// replay of the terrain rank of a two-rank trace (`ChVehicleCosimTrackedVehicleNode`
/// and a terrain node): the terrain replay has the initial height and patch
/// of the first frame the terrain rank sends (height + 0.05 m, length, width),
/// the path of the second and zero forces. The run stops at the first step
/// the vehicle refuses.
pub struct TrackedReplay {
    /// The traffic of the vehicle and terrain ranks.
    pub traffic: [Vec<Traffic>; 2],
    /// Why the run stopped before `steps`, if it did.
    pub stopped: Option<CosimError>,
    pub vehicle: InitialTrackedVehicle,
}

impl TrackedReplay {
    /// Run `steps` exchanges of `step_size` (s) with the vehicle at
    /// `init_loc` (m) and `init_yaw` (rad). Rejects a trace without two ranks
    /// or without the terrain frames, and an invalid step.
    pub fn run(
        trace: &Trace,
        vehicle: InitialTrackedVehicle,
        init_loc: Vec3,
        init_yaw: f64,
        step_size: f64,
        steps: i32,
    ) -> Result<Self, CosimError> {
        let (mbs, terrain) = Self::nodes(trace, vehicle, init_loc, init_yaw, step_size)?;
        let (mut mbs, mut terrain) = (Recorder::new(mbs), Recorder::new(terrain));
        let stopped = serial(&mut [&mut mbs, &mut terrain], steps, step_size).err();
        Ok(Self {
            traffic: [mbs.traffic, terrain.traffic],
            stopped,
            vehicle: mbs.node.physics.vehicle,
        })
    }

    /// The two ranks of [Self::run], one per process or Web Worker: the
    /// tracked vehicle node with the vehicle at `init_loc` (m) and `init_yaw`
    /// (rad), and the terrain node that replays the recorded terrain rank
    /// (its patch and path from the first two frames it sent). Rejects a
    /// trace without two ranks or without those frames, and an invalid step.
    pub fn nodes(
        trace: &Trace,
        vehicle: InitialTrackedVehicle,
        init_loc: Vec3,
        init_yaw: f64,
        step_size: f64,
    ) -> Result<
        (
            TrackedMbsNode<TrackedVehicleNode<InitialTrackedVehicle>>,
            TerrainNode<TraceTerrain>,
        ),
        CosimError,
    > {
        let bad = CosimError::Invalid("tracked vehicle trace");
        if trace.ranks.len() != 2 || !init_loc.is_finite() || !init_yaw.is_finite() {
            return Err(bad);
        }
        let sent: Vec<Vec<f64>> = trace.ranks[1]
            .iter()
            .filter_map(|t| match t {
                Traffic::Sent(m) => m.as_doubles(),
                _ => None,
            })
            .take(2)
            .collect();
        let [patch, path] = &sent[..] else {
            return Err(bad);
        };
        let (&[height, length, width], true) = (&patch[..], path.len() % 3 == 0) else {
            return Err(bad);
        };
        let terrain = TraceTerrain::new(height - 0.05, Vec::new());
        let mut terrain = TerrainNode::new(terrain, length, width).ok_or(bad.clone())?;
        terrain.path = path
            .chunks(3)
            .map(|p| Vec3::new(p[0], p[1], p[2]))
            .collect();
        let mut node = TrackedVehicleNode::new(vehicle);
        node.init_loc = init_loc;
        node.init_yaw = init_yaw;
        let mbs = TrackedMbsNode::new(node, step_size).ok_or(bad)?;
        Ok((mbs, terrain))
    }

    /// The largest differences ([traffic_error]) of both ranks with the
    /// first calls of the trace, as many as each rank made; `Err(k)` when
    /// call k of a rank differs otherwise or the rank made more calls.
    pub fn error(&self, trace: &Trace) -> Result<[f64; 4], usize> {
        let mut worst = [0f64; 4];
        for (got, want) in self.traffic.iter().zip(&trace.ranks) {
            if got.len() > want.len() {
                return Err(want.len());
            }
            let e = traffic_error(got, &want[..got.len()])?;
            for (w, x) in worst.iter_mut().zip(e) {
                *w = w.max(x);
            }
        }
        Ok(worst)
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::sync::{Arc, Mutex};

    /// Records the calls of the node.
    #[derive(Default)]
    struct Probe {
        pose: Option<Frame>,
        fixed: bool,
        time: f64,
        inputs: Vec<DriverInputs>,
        forces: Vec<f64>,
        connected: Option<bool>,
        speed: Option<f64>,
    }

    impl TrackedVehicleModel for Probe {
        fn initialize(&mut self, pose: Frame) -> Result<(), CosimError> {
            self.pose = Some(pose);
            Ok(())
        }
        fn num_shoes(&self, side: usize) -> usize {
            2 + side
        }
        fn shoe_state(&self, side: usize, shoe: usize) -> BodyState {
            BodyState {
                pos: Vec3::new(shoe as f64, side as f64, 0.),
                ..BodyState::default()
            }
        }
        fn shoe_geometry(&self) -> CosimGeometry {
            CosimGeometry::default()
        }
        fn shoe_mass(&self) -> f64 {
            1.
        }
        fn sprocket_addendum_radius(&self) -> f64 {
            0.25
        }
        fn position(&self) -> Option<Vec3> {
            self.pose.map(|p| p.position)
        }
        fn chassis_position(&self) -> Vec3 {
            Vec3::ZERO
        }
        fn set_chassis_fixed(&mut self, fixed: bool) {
            self.fixed = fixed;
        }
        fn time(&self) -> f64 {
            self.time
        }
        fn synchronize(
            &mut self,
            _time: f64,
            inputs: &DriverInputs,
            forces: &[Vec<TerrainForce>; 2],
        ) -> Result<(), CosimError> {
            self.inputs.push(*inputs);
            self.forces = forces.iter().flatten().map(|f| f.force.z).collect();
            Ok(())
        }
        fn step(&mut self, h: f64) -> Result<(), CosimError> {
            self.time += h;
            Ok(())
        }
        fn disconnect_driveline(&mut self) {
            self.connected = Some(false);
        }
        fn set_sprocket_speed(&mut self, speed: f64) {
            self.speed = Some(speed);
        }
    }

    /// A driver whose throttle is the time of its last synchronization.
    #[derive(Clone, Debug)]
    struct Clock(Arc<Mutex<f64>>);

    impl VehicleDriver for Clock {
        fn inputs(&self) -> DriverInputs {
            DriverInputs {
                throttle: *self.0.lock().unwrap(),
                ..DriverInputs::default()
            }
        }
        fn synchronize(&mut self, time: f64) {
            *self.0.lock().unwrap() = time;
        }
        fn clone_box(&self) -> Box<dyn VehicleDriver> {
            Box::new(self.clone())
        }
    }

    #[test]
    fn pose_shoes_and_cached_forces() {
        let mut node = TrackedVehicleNode::new(Probe::default());
        node.init_loc = Vec3::new(-5., 1., 0.5);
        node.init_yaw = std::f64::consts::FRAC_PI_2;
        node.chassis_fixed = true;
        let counts = node.initialize_mbs([20., 5.], 0.25, &[]).unwrap();
        assert_eq!(counts, vec![2, 3]);
        let pose = node.vehicle.pose.unwrap();
        assert_eq!(pose.position, Vec3::new(-5., 1., 0.75));
        let h = std::f64::consts::FRAC_PI_4;
        assert_eq!(pose.rotation, Quat::new(h.cos(), 0., 0., h.sin()));
        assert!(node.vehicle.fixed);
        assert_eq!(node.shoe_position(1, 2), Vec3::new(2., 1., 0.));
        let force = |z: f64| TerrainForce {
            force: Vec3::new(0., 0., z),
            ..TerrainForce::default()
        };
        node.apply_shoe_force(0, 1, &force(3.));
        node.apply_shoe_force(1, 2, &force(5.));
        // Out of range: ignored.
        node.apply_shoe_force(1, 3, &force(7.));
        node.apply_shoe_force(2, 0, &force(7.));
        assert!(node.shoe_force(1, 3).is_none());
        // Cached until the next step, then passed with throttle 0.5.
        assert!(node.vehicle.forces.is_empty());
        node.advance(1e-3).unwrap();
        assert_eq!(node.vehicle.forces, vec![0., 3., 0., 0., 5.]);
        assert_eq!(node.vehicle.inputs[0].throttle, 0.5);
    }

    #[test]
    fn driver_inputs_lag_one_step() {
        let mut node = TrackedVehicleNode::new(Probe::default());
        node.initialize_mbs([20., 5.], 0., &[]).unwrap();
        node.set_driver(Box::new(Clock(Arc::new(Mutex::new(-1.)))));
        for _ in 0..3 {
            node.advance(0.5).unwrap();
        }
        // The inputs of each step are those of the previous synchronization.
        let throttle: Vec<f64> = node.vehicle.inputs.iter().map(|i| i.throttle).collect();
        assert_eq!(throttle, vec![-1., 0., 0.5]);
    }

    #[test]
    fn dbp_rig_drives_the_sprockets() {
        let mut node = TrackedVehicleNode::new(Probe::default());
        node.initialize_mbs([20., 5.], 0., &[]).unwrap();
        node.set_driver(Box::new(Clock(Arc::new(Mutex::new(9.)))));
        let motor = RampToConstant::new(2., 0.1, 0.2);
        node.on_initialize_dbp_rig(motor).unwrap();
        assert_eq!(node.vehicle.connected, Some(false));
        node.advance(0.2).unwrap();
        node.advance(0.2).unwrap();
        // At t = 0.2 s the motor function is half way up its ramp; the axles
        // turn at minus that speed, so that the tracks move forward.
        assert_eq!(node.vehicle.speed, Some(-motor.value(0.2)));
        assert!(node.vehicle.speed.unwrap() < 0. && node.vehicle.speed.unwrap() > -2.);
        // The compiled sign turns them backward.
        node.compiled_quirks = true;
        node.advance(0.2).unwrap();
        assert_eq!(node.vehicle.speed, Some(motor.value(0.4)));
        // Zero steering, throttle and braking, the driver replaced.
        assert!(node
            .vehicle
            .inputs
            .iter()
            .all(|i| *i == DriverInputs::default()));
    }
}
