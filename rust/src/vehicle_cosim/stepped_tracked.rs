//! The tracked vehicle that `ChVehicleCosimTrackedVehicleNode` steps: a [TrackedDrive] in the smooth-contact system of
//! `ChVehicleCosimTrackedMBSNode`. The terrain forces on the shoes come from the terrain node, the contacts of the shoes
//! with the sprockets from [crate::driveline::track::connect_sprockets], and wheel contacts from the scalar collision system.
//! [SteppedTrackedVehicle::set_wheel_contacts] overrides wheel detection for one step. Units are SI.
mod files;
mod wheels;
use super::geometry::CosimGeometry;
use super::tracked_vehicle::{ground_geometry, TrackedVehicleModel};
use super::{BodyState, CosimError, TerrainForce};
use crate::coupled::Couplings;
use crate::driveline::track::{connect_sprockets_with_quirks, TrackShoe};
use crate::driver::DriverInputs;
use crate::geometry::Contact;
use crate::joints::Solver;
use crate::math::{Frame, Vec3};
use crate::mbd_matrix::Matrix33;
use crate::physics::contact_material::ContactMethod;
use crate::physics::{BbContactSettings, Body, ContactReport, Hit, Smc, System};
use crate::shaft::checkpoint::Train;
use crate::vehicle_core::DriverCommands;
use crate::vehicle_models::tracked_model::TrackedModel;
use crate::vehicle_models::tracked_sync::{InstalledTrackBrake, TrackedDrive};
use files::Source;
use std::sync::Arc;

/// `ChSolverBB::SetMaxIterations` of the `ChVehicleCosimTrackedMBSNode` constructor.
const ITERATIONS: usize = 100;

/// Most contacts of [SteppedTrackedVehicle::set_wheel_contacts].
pub const MAX_WHEEL_CONTACTS: usize = 4096;
/// Shortest step, s. The driveline and the brakes take the torques of the step before, which are impulses over its length: after a
/// step of 1e-12 s their rounding turns the shafts by tens of rad/s, and after one of 1e-160 s no step succeeds any more.
pub const MIN_STEP: f64 = 1e-8;

/// The vehicle in its system.
#[derive(Clone, Debug)]
struct TrackedSystems {
    /// The bodies, their joints and contacts.
    world: System,
    /// The shafts of the driveline and the powertrain.
    train: Train,
    /// Train indices in the external ChSystem::GetShafts order.
    shaft_order: Vec<usize>,
    links: Couplings,
    drive: TrackedDrive,
}

/// Driveline and powertrain readings from the current co-simulation state.
#[derive(Clone, Debug, PartialEq)]
pub struct TrackedDriveState {
    /// Time in seconds.
    pub time: f64,
    /// Left and right sprocket torque in N m, positive forward.
    pub sprocket_torques: [f64; 2],
    /// Output driveshaft speed in rad/s.
    pub driveshaft_speed: f64,
    /// Current engine and transmission outputs.
    pub powertrain: crate::powertrain::PowertrainQueries,
}

/// The motion of a [SteppedTrackedVehicle].
#[derive(Clone, Debug, PartialEq)]
pub struct TrackedState {
    /// The bodies in the order of `ChSystem::GetBodies`: the chassis, then for each track (left, right) the sprocket gear,
    /// the arm and the wheel of each suspension, the idler carrier and wheel, the rollers and the shoes.
    pub bodies: Vec<BodyState>,
    /// The speed of each shaft in rad/s, in the order of `ChSystem::GetShafts`.
    pub shaft_speeds: Vec<f64>,
}

/// `ChTrackedVehicle` with its powertrain in the system of the node ([TrackedVehicleModel]).
///
/// The vehicle and its powertrain come from either [Self::new] or [Self::from_files]. A smooth system runs no Update at the start of a step (ChSystem.cpp:1661), so
/// the shoe forces, the brakes and the engine torque that a synchronization sets act from the next step on
/// ([TrackedDrive::set_lag]).
///
/// The system detects contacts of the shoe shapes with road wheels, idlers and rollers.
/// [Self::set_wheel_contacts] replaces them for a step, including an empty list to suppress them.
#[derive(Clone, Debug)]
pub struct SteppedTrackedVehicle {
    source: Source,
    geometry: CosimGeometry,
    shoe_mass: f64,
    addendum_radius: f64,
    systems: Option<TrackedSystems>,
    /// The systems before the last synchronization, which a refused step restores.
    unsynchronized: Option<TrackedSystems>,
    wheel_contacts: Option<Vec<Hit>>,
    fixed: bool,
    box_cylinder_faces: bool,
    time: f64,
}

impl SteppedTrackedVehicle {
    /// `ChVehicleCosimTrackedVehicleNode(vehicle, powertrain)` for the options of `model`; the node gives the position.
    /// Rejected: a model that [TrackedModel::initialize_in] refuses, without a powertrain, without a track, or with
    /// another track than single-pin.
    pub fn new(mut model: TrackedModel) -> Result<Self, CosimError> {
        let bad = || CosimError::Invalid("unsupported tracked vehicle");
        model.set_contact_method(ContactMethod::Smc);
        let parts = model.vehicle_parts().map_err(|_| bad())?;
        let classes = model.parts().map_err(|_| bad())?;
        let materials = model.contact_materials(0).ok_or_else(bad)?;
        let track = &parts.tracks[0];
        let TrackShoe::SinglePin(shoe) = &track.shoe else {
            return Err(bad());
        };
        if classes.engine.is_none() || !model.options().create_track {
            return Err(bad());
        }
        // The materials of the file, not of its shapes, are those of the geometry.
        let count = shoe.contact.materials.len();
        let of = |m: usize| {
            let shape = shoe.contact.shapes.iter().position(|s| s.material == m)?;
            materials.shoe.get(shape).copied()
        };
        let all = (0..count).map(of).collect::<Option<_>>().ok_or_else(bad)?;
        Ok(Self {
            geometry: ground_geometry(&shoe.contact, all)?,
            shoe_mass: track.shoe.mass(),
            addendum_radius: track.sprocket.addendum_radius(),
            source: Source::Model(model),
            systems: None,
            unsynchronized: None,
            wheel_contacts: None,
            fixed: false,
            box_cylinder_faces: false,
            time: 0.,
        })
    }

    /// Select the optional scalar Bullet interior-face query before the first
    /// synchronization. Supplied contacts still use the caller's geometry.
    pub fn set_box_cylinder_faces(&mut self, enabled: bool) -> bool {
        if self.time != 0. || self.unsynchronized.is_some() {
            return false;
        }
        if let Some(s) = &mut self.systems {
            if !s.world.set_box_cylinder_faces(enabled) {
                return false;
            }
        }
        self.box_cylinder_faces = enabled;
        true
    }

    /// The motion of the bodies and the shafts; None before the node places the vehicle.
    pub fn state(&self) -> Option<TrackedState> {
        let s = self.systems.as_ref()?;
        Some(TrackedState {
            bodies: s.world.bodies().iter().map(body_state).collect(),
            shaft_speeds: s
                .shaft_order
                .iter()
                .map(|&id| s.train.shafts[id].speed)
                .collect(),
        })
    }

    /// Live mass, COM frame and inertia of the vehicle at its current pose.
    /// None before initialization. The source's compiled quirks setting also
    /// selects the legacy mass-weighted shift for both tracks and the vehicle.
    pub fn inertia(&self) -> Option<crate::driveline::track::PartInertia> {
        let s = self.systems.as_ref()?;
        s.drive.inertia(&s.world)
    }

    /// Read both sides of the driveline without synchronizing the powertrain again.
    pub fn drive_state(&self) -> Option<TrackedDriveState> {
        let s = self.systems.as_ref()?;
        Some(TrackedDriveState {
            time: self.time,
            sprocket_torques: s.drive.sprocket_torques(&s.train)?,
            driveshaft_speed: s.drive.driveshaft_speed(&s.train)?,
            powertrain: s.drive.powertrain_queries(&s.train, &s.links)?,
        })
    }

    /// Set the motion of the bodies and the shafts. False, with no change, before the node places the vehicle, for another
    /// number of bodies or shafts and for values that are not finite or rotations that are not unit quaternions.
    pub fn set_state(&mut self, state: &TrackedState) -> bool {
        let Some(s) = &mut self.systems else {
            return false;
        };
        let valid = state.bodies.len() == s.world.bodies().len()
            && state.shaft_speeds.len() == s.train.shafts.len()
            && state.bodies.iter().all(BodyState::valid)
            && state.shaft_speeds.iter().all(|x| x.is_finite());
        if !valid {
            return false;
        }
        for (id, new) in state.bodies.iter().enumerate() {
            if let Some(b) = s.world.body_mut(id) {
                (b.position, b.orientation) = (new.pos, new.rot);
                (b.velocity, b.angular_velocity) = (new.lin_vel, new.ang_vel);
            }
        }
        for (&id, &speed) in s.shaft_order.iter().zip(&state.shaft_speeds) {
            s.train.shafts[id].speed = speed;
        }
        self.unsynchronized = None;
        true
    }

    /// Override shoe contacts with road wheels, idlers and rollers for the next accepted step, with the bodies in the
    /// order of [TrackedState::bodies]. False, with no change, before the node places the vehicle, for more than
    /// [MAX_WHEEL_CONTACTS] contacts, and for one that [System::set_custom_contacts] refuses, that names a sprocket or whose
    /// effective radius is not positive. To replay a solver input, use the original collision normal.
    /// The normal in [Self::contacts] is the first axis of the contact plane, normalized again for reporting.
    pub fn set_wheel_contacts(&mut self, contacts: &[Hit]) -> bool {
        let Some(s) = &self.systems else {
            return false;
        };
        let gears = [0, 1].map(|i| s.drive.installed.tracks[i].sprocket);
        let known = |h: &Hit| {
            let radius = h.contact.effective_radius;
            radius.is_finite() && radius > 0. && !gears.contains(&h.a) && !gears.contains(&h.b)
        };
        let valid = contacts.len() <= MAX_WHEEL_CONTACTS
            && contacts.iter().all(known)
            && s.world.accepts_custom_contacts(contacts);
        if valid {
            self.wheel_contacts = Some(contacts.to_vec());
        }
        valid
    }

    /// Wheel inputs of the last accepted step in solver order, before the contact plane
    /// projection in [Self::contacts]. Both witnesses, the original normal, signed distance
    /// and effective radius can be passed to [Self::set_wheel_contacts] on a matching vehicle.
    /// Excludes sprockets, which are always detected by the receiving vehicle.
    pub fn wheel_contact_inputs(&self) -> Vec<Hit> {
        let Some(s) = &self.systems else {
            return Vec::new();
        };
        let gears = [0, 1].map(|i| s.drive.installed.tracks[i].sprocket);
        s.world
            .contact_reports()
            .iter()
            .map(|r| r.hit)
            .filter(|h| !gears.contains(&h.a) && !gears.contains(&h.b))
            .collect()
    }

    /// Contacts of the last step with their forces. Sprocket contacts have the gear as body A.
    pub fn contacts(&self) -> Vec<ContactReport> {
        let Some(s) = &self.systems else {
            return Vec::new();
        };
        let gears = [0, 1].map(|i| s.drive.installed.tracks[i].sprocket);
        let mut reports = Vec::with_capacity(s.world.contact_reports().len());
        s.world.report_all_contacts(0, |r| {
            // Match OnReportContact: the first axis is the reported normal.
            // Resolve reactions from the contact frame back into world axes.
            let [n, u, v] = r.plane;
            let plane = Matrix33::from_columns(n, u, v);
            let mut hit = r.hit;
            hit.contact.normal = n;
            let report = ContactReport {
                hit,
                force: plane * r.force,
                torque: plane * r.torque,
            };
            // connect_sprockets gives guide pins in the other order.
            reports.push(if gears.contains(&hit.b) {
                reversed(&report)
            } else {
                report
            });
            true
        });
        reports
    }

    fn build(&self, pose: Frame) -> Option<TrackedSystems> {
        let mut world = System::new(Vec3::new(0., 0., -9.81));
        world.set_box_cylinder_faces(self.box_cylinder_faces);
        world.joint_solver = Solver::ChronoBb;
        let ready = world.set_smc(Some(Smc::default()))
            && world.set_bb_contact_settings(BbContactSettings {
                max_iterations: ITERATIONS,
                record_violation: false,
            })
            && world.set_max_penetration_recovery_speed(Some(0.6));
        if !ready {
            return None;
        }
        let (mut train, mut links) = (Train::default(), Couplings::default());
        // Rigid single-pin assemblies use the body and joint contributions of
        // ChSystemSMC. Return rollers, mixed tracks and bushings retain their
        // existing solver and checkpoint conventions.
        if !self.fixed && self.source.rigid_single_pin()? {
            world.use_full_marker_rows();
        }
        let (mut drive, materials) = self
            .source
            .install(pose, &mut world, &mut train, &mut links)?;
        // The tracked node uses SparseLU for bushing loads. Match its linear
        // clutch convention and solve the constraints with the same bodies.
        if world.bushing(0).is_some() {
            drive
                .set_direct_solver(&mut world, &mut train)
                .then_some(())?;
        }
        let installed = &drive.installed;
        let side = |i: usize| {
            (
                &installed.tracks[i],
                &installed.vehicle.tracks[i],
                &materials[i],
            )
        };
        let quirks = matches!(&self.source, Source::Files(f) if f.compiled_quirks);
        connect_sprockets_with_quirks(&mut world, [side(0), side(1)], quirks)?;
        wheels::install(&mut world, installed, &materials)?;
        // ChTrackAssembly::Initialize installs each sprocket and its brake before the next
        // assembly. TrackedDrive installs both sprockets first. A left brake shaft therefore
        // precedes the right sprocket in C++. All subsequent shafts keep their train order.
        let mut shaft_order: Vec<_> = (0..train.shafts.len()).collect();
        if let InstalledTrackBrake::Shafts(left) = drive.brakes[0] {
            shaft_order.swap(drive.axles[1], left.shaft);
        }
        drive.set_lag(&mut world, true).then_some(TrackedSystems {
            world,
            train,
            shaft_order,
            links,
            drive,
        })
    }

    fn try_step(&mut self, h: f64) -> Result<(), CosimError> {
        let s = self
            .systems
            .as_mut()
            .ok_or(CosimError::Invalid("tracked vehicle not initialized"))?;
        if h < MIN_STEP {
            return Err(CosimError::Invalid("tracked vehicle step below 1e-8 s"));
        }
        let failed = CosimError::Invalid("tracked vehicle step");
        // A caller may replace the wheel contacts without replacing the sprockets.
        // Filter the solver copy only, so the next step keeps the wheel manifold history.
        let override_id = if let Some(contacts) = self.wheel_contacts.clone() {
            let given = Arc::new(move |_: &System| contacts.clone());
            let id = s
                .world
                .register_custom_collision_callback(given)
                .ok_or(failed.clone())?;
            s.world
                .register_broadphase_callback(Some(Arc::new(|_, _| false)));
            Some(id)
        } else {
            None
        };
        let stepped = s.drive.advance(&mut s.world, &mut s.train, &mut s.links, h);
        if let Some(id) = override_id {
            s.world.unregister_custom_collision_callback(id);
            s.world.register_broadphase_callback(None);
        }
        stepped.map_err(|_| failed)?;
        self.wheel_contacts = None;
        self.time += h;
        Ok(())
    }

    fn body(&self, id: impl Fn(&TrackedDrive) -> Option<usize>) -> Option<&Body> {
        let s = self.systems.as_ref()?;
        s.world.body(id(&s.drive)?)
    }
}

impl TrackedVehicleModel for SteppedTrackedVehicle {
    fn initialize(&mut self, pose: Frame) -> Result<(), CosimError> {
        let systems = self
            .build(pose)
            .ok_or(CosimError::Invalid("tracked vehicle pose"))?;
        self.systems = Some(systems);
        self.unsynchronized = None;
        self.wheel_contacts = None;
        self.time = 0.;
        self.set_chassis_fixed(self.fixed);
        Ok(())
    }

    /// The shoes in the system; 0 before [Self::initialize].
    fn num_shoes(&self, side: usize) -> usize {
        let tracks = self.systems.as_ref().map(|s| &s.drive.installed.tracks);
        tracks
            .and_then(|t| t.get(side))
            .map_or(0, |t| t.shoes.len())
    }

    /// A zero state for no such shoe.
    fn shoe_state(&self, side: usize, shoe: usize) -> BodyState {
        self.body(|d| d.installed.tracks.get(side)?.shoes.get(shoe).copied())
            .map_or_else(BodyState::default, body_state)
    }

    fn shoe_geometry(&self) -> CosimGeometry {
        self.geometry.clone()
    }

    fn shoe_mass(&self) -> f64 {
        self.shoe_mass
    }

    fn sprocket_addendum_radius(&self) -> f64 {
        self.addendum_radius
    }

    /// The origin before [Self::initialize].
    fn chassis_position(&self) -> Vec3 {
        self.body(|d| Some(d.installed.chassis.body))
            .map_or(Vec3::ZERO, |b| b.position)
    }

    fn position(&self) -> Option<Vec3> {
        let s = self.systems.as_ref()?;
        let frame = s.drive.installed.chassis.reference_frame(&s.world)?;
        Some(frame.position)
    }

    fn set_chassis_fixed(&mut self, fixed: bool) {
        self.fixed = fixed;
        if let Some(s) = &mut self.systems {
            if let Some(b) = s.world.body_mut(s.drive.installed.chassis.body) {
                b.fixed = fixed;
            }
        }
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
        let mut commands = DriverCommands::default();
        let taken = commands.set_steering(inputs.steering)
            && commands.set_throttle(inputs.throttle)
            && commands.set_braking(inputs.brake);
        if !taken {
            return Err(CosimError::Invalid("driver inputs"));
        }
        let s = self
            .systems
            .as_mut()
            .ok_or(CosimError::Invalid("tracked vehicle not initialized"))?;
        let before = s.clone();
        s.drive
            .synchronize_with_forces(&mut s.world, &mut s.train, &commands, forces)
            .ok_or(CosimError::Invalid("track shoe forces"))?;
        self.unsynchronized = Some(before);
        Ok(())
    }

    /// A refused step leaves the vehicle as it was before the synchronization.
    fn step(&mut self, h: f64) -> Result<(), CosimError> {
        let stepped = self.try_step(h);
        let before = self.unsynchronized.take();
        if stepped.is_err() && before.is_some() {
            self.systems = before;
        }
        stepped
    }
    /// Nothing before [Self::initialize].
    fn disconnect_driveline(&mut self) {
        if let Some(s) = &mut self.systems {
            // The IDs are those of the installed driveline.
            let _ = s.drive.disconnect_driveline(&mut s.train);
        }
    }

    fn set_sprocket_speed(&mut self, speed: f64) {
        if let Some(s) = &mut self.systems {
            for axle in s.drive.axles {
                if let Some(shaft) = s.train.shafts.get_mut(axle) {
                    shaft.speed = speed;
                }
            }
        }
    }
}

/// The same contact with the bodies in the other order.
fn reversed(r: &ContactReport) -> ContactReport {
    let c = r.hit.contact;
    ContactReport {
        hit: Hit {
            a: r.hit.b,
            b: r.hit.a,
            contact: Contact {
                point_a: c.point_b,
                point_b: c.point_a,
                normal: -c.normal,
                ..c
            },
        },
        force: -r.force,
        torque: -r.torque,
    }
}

fn body_state(b: &Body) -> BodyState {
    BodyState {
        pos: b.position,
        rot: b.orientation,
        lin_vel: b.velocity,
        ang_vel: b.angular_velocity,
    }
}
