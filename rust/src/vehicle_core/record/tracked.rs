// Copyright (c) 2014 projectchrono.org. BSD license, see LICENSE.
//! The part records of a tracked vehicle: `ChTrackedVehicle`,
//! `ChTrackAssembly` and the parts of a track (`ChSprocket`, `ChIdler`,
//! `ChTrackSuspension`, `ChTrackWheel`, `ChTrackShoe`) without their
//! simulation state.
use super::{
    field::{named, record, Field},
    vehicle::{list, tag_line},
    BodyItem, OutputSettings, OutputTarget, PartRecord, PowertrainRecord, MAX_AXLES, MAX_NAME,
};
use crate::{
    driveline::track::flag, json::Value, mbs_yaml::utils::VisualizationType,
    vehicle_models::tracked::GuidePinType, wheel::Side,
};

named!(GuidePinType {
    CentralPin = "central",
    LateralPin = "lateral",
});

record! {
    /// `ChTrackWheel`: a road wheel, an idler wheel or a roller.
    TrackWheelRecord { part: PartRecord = "part", guide_pin: GuidePinType = "guidePin" }
}

record! {
    /// `ChIdler`: the carrier with its joint and tensioner, and the wheel.
    IdlerRecord { part: PartRecord = "part", wheel: TrackWheelRecord = "wheel" }
}

record! {
    /// `ChTrackSuspension`: the arm with its joint, spring and shock, and the
    /// road wheel.
    TrackSuspensionRecord {
        part: PartRecord = "part",
        wheel: TrackWheelRecord = "wheel",
        has_shock: bool = "hasShock",
    }
}

record! {
    /// `ChTrackShoe`. Its index (`SetIndex`, `GetIndex`) is its position in
    /// [TrackRecord::shoes].
    TrackShoeRecord {
        part: PartRecord = "part",
        guide_pin: GuidePinType = "guidePin",
        /// `GetPitch` in m.
        pitch: f64 = "pitch",
    }
}

record! {
    /// `ChTrackAssembly`: `part` holds its name, output flag and frame.
    TrackRecord {
        part: PartRecord = "part",
        sprocket: PartRecord = "sprocket",
        brake: PartRecord = "brake",
        idler: IdlerRecord = "idler",
        suspensions: Vec<TrackSuspensionRecord> = "suspensions",
        rollers: Vec<TrackWheelRecord> = "rollers",
        shoes: Vec<TrackShoeRecord> = "shoes",
    }
}

record! {
    TrackedVehicleRecord {
        name: String = "name",
        template: String = "template",
        /// `GetVehicleTag`.
        tag: u16 = "tag",
        chassis: PartRecord = "chassis",
        rear_chassis: Vec<PartRecord> = "rearChassis",
        connectors: Vec<PartRecord> = "connectors",
        /// Left and right.
        tracks: Vec<TrackRecord> = "tracks",
        driveline: Option<PartRecord> = "driveline",
        powertrain: Option<PowertrainRecord> = "powertrain",
        output: OutputSettings = "output",
        /// The chassis can touch the track shoes of this vehicle.
        chassis_vehicle_collide: bool = "chassisVehicleCollide",
    }
}

record! {
    /// The names of the parts of a track assembly (`ChPart::GetName`), from
    /// which [TrackAssembly::record](crate::driveline::track::TrackAssembly::record)
    /// forms the names of their bodies and joints. C++ takes them from the
    /// constructors or the subsystem files.
    TrackNames {
        assembly: String = "assembly",
        sprocket: String = "sprocket",
        brake: String = "brake",
        idler: String = "idler",
        idler_wheel: String = "idlerWheel",
        suspensions: Vec<String> = "suspensions",
        road_wheels: Vec<String> = "roadWheels",
        rollers: Vec<String> = "rollers",
        /// The name of a shoe, where `{}` stands for its index.
        shoe: String = "shoe",
        /// The chassis body, body 1 of the joints on the chassis.
        chassis_body: String = "chassisBody",
    }
}

impl TrackNames {
    /// The names from their JSON form; a missing name is empty. None for an
    /// unknown key or a value of another type.
    pub fn from_value(value: &Value) -> Option<Self> {
        Self::read(Some(value))
    }
}

/// The parts of a track that the vehicle setters address as a group.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum TrackPart {
    Sprocket,
    /// The idler carrier.
    Idler,
    IdlerWheel,
    /// The suspension arms.
    Suspension,
    RoadWheel,
    Roller,
    Shoe,
}

/// Constraint violations of one subsystem of a track.
#[derive(Clone, Debug, PartialEq)]
pub struct TrackGroup {
    pub side: Side,
    /// [TrackPart::Sprocket], [TrackPart::Idler], [TrackPart::Suspension] or
    /// [TrackPart::Roller].
    pub part: TrackPart,
    /// Index of the suspension or roller.
    pub index: usize,
    /// Joint name and violations in m or rad.
    pub joints: Vec<(String, Vec<f64>)>,
}

const SIDES: [Side; 2] = [Side::Left, Side::Right];

/// The joints of `parts` with their violations.
fn joints(parts: &[&PartRecord]) -> Vec<(String, Vec<f64>)> {
    let all = parts.iter().flat_map(|p| &p.components.joints);
    all.map(|j| (j.name.clone(), j.violations.clone()))
        .collect()
}

/// Add members to the component list of a part.
fn extend(part: Value, more: Vec<(&str, Value)>) -> Value {
    let Value::Object(mut fields) = part else {
        return part;
    };
    fields.extend(more.into_iter().map(|(k, v)| (k.to_owned(), v)));
    Value::Object(fields)
}

impl IdlerRecord {
    /// `ChIdler::GetType`: the type of the idler wheel. The C++ getter reads
    /// a member that nothing assigns (`ChIdler.h:94`).
    pub fn guide_pin(&self) -> GuidePinType {
        self.wheel.guide_pin
    }

    /// `ChIdler::SetOutput`: the idler and its wheel.
    pub fn set_output(&mut self, state: bool) {
        self.part.set_output(state);
        self.wheel.part.set_output(state);
    }

    /// `ChIdler::LogConstraintViolations`: the carrier joint of the template,
    /// then the revolute of the wheel.
    pub fn constraint_violations(&self) -> Vec<(String, Vec<f64>)> {
        joints(&[&self.part, &self.wheel.part])
    }

    /// `ChIdler::ExportComponentList`: the idler with its `idler wheel`.
    pub fn component_list(&self, compiled_quirks: bool) -> Value {
        let wheel = self.wheel.part.component_list(compiled_quirks);
        extend(
            self.part.component_list(compiled_quirks),
            vec![("idler wheel", wheel)],
        )
    }

    /// The parts of `ChIdler::SaveCheckpoint` and `LoadCheckpoint`.
    pub fn checkpoint_parts(&self) -> [&PartRecord; 2] {
        [&self.part, &self.wheel.part]
    }
}

impl TrackSuspensionRecord {
    /// `ChTrackSuspension::GetType`: the type of the road wheel. The C++
    /// getter reads a member that nothing assigns (`ChTrackSuspension.h:128`).
    pub fn guide_pin(&self) -> GuidePinType {
        self.wheel.guide_pin
    }

    /// `ChTrackSuspension::SetOutput`: the arm and its road wheel.
    pub fn set_output(&mut self, state: bool) {
        self.part.set_output(state);
        self.wheel.part.set_output(state);
    }

    /// `ChTrackSuspension::LogConstraintViolations`: the arm joint, unless it
    /// is a bushing, then the revolute of the road wheel. The C++ log prints
    /// the first five values of the arm joint and none of the names.
    pub fn constraint_violations(&self) -> Vec<(String, Vec<f64>)> {
        joints(&[&self.part, &self.wheel.part])
    }

    /// `ChTrackSuspension::ExportComponentList`: the arm with `has shock` and
    /// its `road wheel`.
    pub fn component_list(&self, compiled_quirks: bool) -> Value {
        let wheel = self.wheel.part.component_list(compiled_quirks);
        extend(
            self.part.component_list(compiled_quirks),
            vec![
                ("has shock", Value::Bool(self.has_shock)),
                ("road wheel", wheel),
            ],
        )
    }

    /// The parts of `ChTrackSuspension::SaveCheckpoint`.
    pub fn checkpoint_parts(&self) -> [&PartRecord; 2] {
        [&self.part, &self.wheel.part]
    }
}

impl TrackRecord {
    pub fn to_value(&self) -> Value {
        self.write()
    }

    /// `ChTrackAssembly::ReportTrackLength` in m: the pitch times the number
    /// of shoes, 0 without shoes.
    pub fn track_length(&self) -> f64 {
        self.shoes
            .first()
            .map_or(0., |s| s.pitch * self.shoes.len() as f64)
    }

    /// `ChTrackAssembly::RemoveTrackShoes`.
    pub fn remove_track_shoes(&mut self) {
        self.shoes.clear();
    }

    /// The parts of one group.
    pub fn group_mut(&mut self, group: TrackPart) -> Vec<&mut PartRecord> {
        match group {
            TrackPart::Sprocket => vec![&mut self.sprocket],
            TrackPart::Idler => vec![&mut self.idler.part],
            TrackPart::IdlerWheel => vec![&mut self.idler.wheel.part],
            TrackPart::Suspension => self.suspensions.iter_mut().map(|s| &mut s.part).collect(),
            TrackPart::RoadWheel => {
                let wheels = self.suspensions.iter_mut();
                wheels.map(|s| &mut s.wheel.part).collect()
            }
            TrackPart::Roller => self.rollers.iter_mut().map(|r| &mut r.part).collect(),
            TrackPart::Shoe => self.shoes.iter_mut().map(|s| &mut s.part).collect(),
        }
    }

    /// `Set*VisualizationType` of `ChTrackAssembly`. The type of the shoes is
    /// also that of the assembly.
    pub fn set_visualization(&mut self, group: TrackPart, vis: VisualizationType) {
        if group == TrackPart::Shoe {
            self.part.set_visualization(vis);
        }
        for part in self.group_mut(group) {
            part.set_visualization(vis);
        }
    }

    /// `EnableCollision` of `ChSprocket`, `ChTrackWheel` or `ChTrackShoe` for
    /// each part of a group. The idler carrier and the arms have no contact
    /// shapes: their groups are refused.
    pub fn enable_collision(&mut self, group: TrackPart, state: bool) -> Option<()> {
        if matches!(group, TrackPart::Idler | TrackPart::Suspension) {
            return None;
        }
        for part in self.group_mut(group) {
            part.collide = state;
        }
        Some(())
    }

    /// `ChTrackAssembly::SetOutput`: every part of the assembly, as its
    /// documentation says. The compiled function sets the first shoe only
    /// (`ChTrackAssembly.cpp:254`).
    pub fn set_output(&mut self, state: bool, compiled_quirks: bool) {
        for part in [&mut self.part, &mut self.sprocket, &mut self.brake] {
            part.set_output(state);
        }
        self.idler.set_output(state);
        for suspension in &mut self.suspensions {
            suspension.set_output(state);
        }
        for roller in &mut self.rollers {
            roller.part.set_output(state);
        }
        let shoes = if compiled_quirks { 1 } else { self.shoes.len() };
        for shoe in self.shoes.iter_mut().take(shoes) {
            shoe.part.set_output(state);
        }
    }

    /// Every part once in the order of `ChTrackAssembly::SaveCheckpoint`: the
    /// assembly, sprocket, brake, idler with its wheel, suspensions with their
    /// road wheels, rollers and shoes.
    pub fn parts(&self) -> impl Iterator<Item = &PartRecord> {
        [&self.part, &self.sprocket, &self.brake]
            .into_iter()
            .chain(self.idler.checkpoint_parts())
            .chain(self.suspensions.iter().flat_map(|s| s.checkpoint_parts()))
            .chain(self.rollers.iter().map(|r| &r.part))
            .chain(self.shoes.iter().map(|s| &s.part))
    }

    /// The parts of `ChTrackAssembly::SaveCheckpoint`: each part once
    /// ([Self::parts]). With `compiled_quirks` the sections of the compiled
    /// file: each road wheel twice (`ChTrackAssembly.cpp:424`, after
    /// `ChTrackSuspension.cpp:70`) and the first shoe in place of every other
    /// one (`ChTrackAssembly.cpp:432`). `ChTrackAssembly::LoadCheckpoint`
    /// expects each road wheel once, so it cannot read that file.
    pub fn checkpoint_parts(&self, compiled_quirks: bool) -> Vec<&PartRecord> {
        if !compiled_quirks {
            return self.parts().collect();
        }
        let mut parts = vec![&self.part, &self.sprocket, &self.brake];
        parts.extend(self.idler.checkpoint_parts());
        for s in &self.suspensions {
            parts.extend(s.checkpoint_parts());
            parts.push(&s.wheel.part);
        }
        parts.extend(self.rollers.iter().map(|r| &r.part));
        parts.extend(self.shoes.iter().map(|_| &self.shoes[0].part));
        parts
    }

    /// `ChTrackAssembly::GetBodyList`: the bodies of the sprocket, idler,
    /// suspensions, rollers and shoes. The C++ lists of the idler and of the
    /// suspensions are those of `ChPart` and miss their wheels
    /// (`ChTrackAssembly.cpp:268`, `:273`), against the documentation of
    /// `ChTrackedVehicle::GetBodyList` ("all bodies"); `compiled_quirks`
    /// leaves the wheels out.
    pub fn body_list(&self, compiled_quirks: bool) -> Vec<&BodyItem> {
        let wheels = std::iter::once(&self.idler.wheel.part)
            .chain(self.suspensions.iter().map(|s| &s.wheel.part))
            .map(std::ptr::from_ref)
            .collect::<Vec<_>>();
        self.parts()
            .filter(|p| !(compiled_quirks && wheels.contains(&std::ptr::from_ref(*p))))
            .flat_map(|p| &p.components.bodies)
            .collect()
    }

    /// `ChTrackAssembly::ExportComponentList`: the assembly with the number of
    /// shoes, its parts and the first shoe (`shoe 0`), which stands for all.
    pub fn component_list(&self, compiled_quirks: bool) -> Value {
        let q = compiled_quirks;
        let suspensions = self.suspensions.iter().map(|s| s.component_list(q));
        let rollers = self.rollers.iter().map(|r| r.part.component_list(q));
        let mut more = vec![
            ("number shoes", Value::Int(self.shoes.len() as i64)),
            ("sprocket", self.sprocket.component_list(q)),
            ("brake", self.brake.component_list(q)),
            ("idler", self.idler.component_list(q)),
            ("suspensions", Value::Array(suspensions.collect())),
            ("rollers", Value::Array(rollers.collect())),
        ];
        if let Some(shoe) = self.shoes.first() {
            more.push(("shoe 0", shoe.part.component_list(q)));
        }
        extend(self.part.component_list(q), more)
    }

    /// `ChTrackAssembly::LogConstraintViolations`: sprocket, idler,
    /// suspensions and rollers.
    pub fn constraint_violations(&self, side: Side) -> Vec<TrackGroup> {
        let group = |part, index, joints| TrackGroup {
            side,
            part,
            index,
            joints,
        };
        let mut out = vec![
            group(TrackPart::Sprocket, 0, joints(&[&self.sprocket])),
            group(TrackPart::Idler, 0, self.idler.constraint_violations()),
        ];
        for (i, s) in self.suspensions.iter().enumerate() {
            out.push(group(TrackPart::Suspension, i, s.constraint_violations()));
        }
        for (i, r) in self.rollers.iter().enumerate() {
            out.push(group(TrackPart::Roller, i, joints(&[&r.part])));
        }
        out
    }

    /// `ChTrackAssembly::InitializeOutput` and `WriteOutput`: the databases
    /// `<name>_<track>_sprocket`, `_brake`, `_idler`, `_suspension_<i>`,
    /// `_roller_<i>` and `_shoe_<i>` of the parts with output enabled, if the
    /// assembly writes output. An idler or suspension database also holds its
    /// wheel. The compiled class writes `_shoe_0` alone, which is what the
    /// `compiled_quirks` of [Self::set_output] leave here.
    pub fn output_targets(&self, output: &OutputSettings, track: &str) -> Vec<OutputTarget<'_>> {
        if !self.part.output_enabled() {
            return Vec::new();
        }
        let idler = self.idler.checkpoint_parts().to_vec();
        let mut all = vec![
            ("sprocket".to_owned(), vec![&self.sprocket]),
            ("brake".to_owned(), vec![&self.brake]),
            ("idler".to_owned(), idler),
        ];
        for (i, s) in self.suspensions.iter().enumerate() {
            all.push((format!("suspension_{i}"), s.checkpoint_parts().to_vec()));
        }
        for (i, r) in self.rollers.iter().enumerate() {
            all.push((format!("roller_{i}"), vec![&r.part]));
        }
        for (i, s) in self.shoes.iter().enumerate() {
            all.push((format!("shoe_{i}"), vec![&s.part]));
        }
        all.into_iter()
            .filter(|(_, parts)| parts[0].output_enabled())
            .filter_map(|(stem, parts)| output.target(&format!("{track}_{stem}"), parts))
            .collect()
    }
}

impl TrackedVehicleRecord {
    /// A record from its JSON form; see [PartRecord::from_value] for the
    /// limits. It has two tracks with at least one suspension each.
    pub fn from_value(value: &Value) -> Option<Self> {
        let car = Self::read(Some(value))?;
        let valid = car.rear_chassis.len() <= MAX_AXLES
            && car.connectors.len() <= MAX_AXLES
            && car.tracks.len() == 2
            && car
                .tracks
                .iter()
                .all(|t| (1..=MAX_AXLES).contains(&t.suspensions.len()))
            && car.tracks.iter().all(|t| t.rollers.len() <= MAX_AXLES)
            && car
                .tracks
                .iter()
                .flat_map(|t| &t.shoes)
                .all(|s| s.pitch >= 0.)
            && car.output.valid()
            && car.parts().all(PartRecord::valid);
        valid.then_some(car)
    }

    pub fn to_value(&self) -> Value {
        self.write()
    }

    /// `ChVehicle::SetName`. A name above [MAX_NAME] bytes is rejected.
    pub fn set_name(&mut self, name: &str) -> bool {
        if name.len() > MAX_NAME {
            return false;
        }
        name.clone_into(&mut self.name);
        true
    }

    /// Every part once: chassis, rear chassis, connectors, tracks, driveline,
    /// engine and transmission.
    pub fn parts(&self) -> impl Iterator<Item = &PartRecord> {
        std::iter::once(&self.chassis)
            .chain(&self.rear_chassis)
            .chain(&self.connectors)
            .chain(self.tracks.iter().flat_map(TrackRecord::parts))
            .chain(&self.driveline)
            .chain(
                self.powertrain
                    .iter()
                    .flat_map(|p| [&p.engine, &p.transmission]),
            )
    }

    /// `ChTrackedVehicle::GetTrackAssembly`.
    pub fn track(&self, side: Side) -> &TrackRecord {
        &self.tracks[usize::from(side == Side::Right)]
    }

    /// `ChVehicle::HasBushings`.
    pub fn has_bushings(&self) -> bool {
        self.parts().any(PartRecord::has_bushings)
    }

    /// `ChTrackedVehicle::GetBodyList`: chassis, rear chassis, left and right
    /// track ([TrackRecord::body_list]).
    pub fn body_list(&self, compiled_quirks: bool) -> Vec<&BodyItem> {
        let chassis = std::iter::once(&self.chassis).chain(&self.rear_chassis);
        let tracks = self.tracks.iter();
        chassis
            .flat_map(|p| &p.components.bodies)
            .chain(tracks.flat_map(|t| t.body_list(compiled_quirks)))
            .collect()
    }

    /// `SetSprocketVisualizationType`, `SetIdlerVisualizationType`,
    /// `SetSuspensionVisualizationType`, `SetIdlerWheelVisualizationType`,
    /// `SetRoadWheelVisualizationType`, `SetRollerVisualizationType` and
    /// `SetTrackShoeVisualizationType`, on both tracks.
    pub fn set_visualization(&mut self, group: TrackPart, vis: VisualizationType) {
        for track in &mut self.tracks {
            track.set_visualization(group, vis);
        }
    }

    /// `SetChassisVisualizationType`, and `SetChassisRearVisualizationType`
    /// when `rear`.
    pub fn set_chassis_visualization(&mut self, vis: VisualizationType, rear: bool) {
        if rear {
            for part in &mut self.rear_chassis {
                part.set_visualization(vis);
            }
        } else {
            self.chassis.set_visualization(vis);
        }
    }

    /// `SetSprocketCollide`, `SetIdlerCollide` ([TrackPart::IdlerWheel]),
    /// `SetRoadWheelCollide`, `SetRollerCollide` and `SetTrackShoeCollide`, on
    /// both tracks. None for a group without contact shapes.
    pub fn set_collide(&mut self, group: TrackPart, state: bool) -> Option<()> {
        self.tracks
            .iter_mut()
            .try_for_each(|t| t.enable_collision(group, state))
    }

    /// `ChVehicle::SetChassisCollide`: main and rear chassis.
    pub fn set_chassis_collide(&mut self, state: bool) {
        for part in std::iter::once(&mut self.chassis).chain(&mut self.rear_chassis) {
            part.collide = state;
        }
    }

    /// `ChTrackedVehicle::EnableCollision`: the `TrackedCollisionFlag` bits
    /// ([flag]) switch on their parts and switch off all other parts.
    pub fn enable_collision(&mut self, flags: u32) {
        self.set_chassis_collide(flags & flag::CHASSIS != 0);
        let bits = [
            (
                TrackPart::Sprocket,
                [flag::SPROCKET_LEFT, flag::SPROCKET_RIGHT],
            ),
            (TrackPart::IdlerWheel, [flag::IDLER_LEFT, flag::IDLER_RIGHT]),
            (
                TrackPart::RoadWheel,
                [flag::WHEELS_LEFT, flag::WHEELS_RIGHT],
            ),
            (TrackPart::Roller, [flag::ROLLERS_LEFT, flag::ROLLERS_RIGHT]),
            (TrackPart::Shoe, [flag::SHOES_LEFT, flag::SHOES_RIGHT]),
        ];
        for (group, sides) in bits {
            for (track, bit) in self.tracks.iter_mut().zip(sides) {
                for part in track.group_mut(group) {
                    part.collide = flags & bit != 0;
                }
            }
        }
    }

    /// `ChVehicle::SetChassisOutput`: main and rear chassis.
    pub fn set_chassis_output(&mut self, state: bool) {
        for part in std::iter::once(&mut self.chassis).chain(&mut self.rear_chassis) {
            part.set_output(state);
        }
    }

    /// `ChTrackedVehicle::SetTrackAssemblyOutput` ([TrackRecord::set_output]).
    pub fn set_track_assembly_output(&mut self, side: Side, state: bool, compiled_quirks: bool) {
        self.tracks[usize::from(side == Side::Right)].set_output(state, compiled_quirks);
    }

    /// `SetOutput` of the driveline; no effect without a driveline.
    pub fn set_driveline_output(&mut self, state: bool) {
        if let Some(line) = &mut self.driveline {
            line.set_output(state);
        }
    }

    /// `ChTrackedVehicle::InitializeOutput` and `WriteOutput`: the databases
    /// of the parts with output enabled, in write order: chassis, driveline,
    /// rear chassis, then those of the left and right track
    /// ([TrackRecord::output_targets]).
    pub fn output_targets(&self) -> Vec<OutputTarget<'_>> {
        let mut out = Vec::new();
        let rear = self.rear_chassis.iter().enumerate();
        let rear = rear.map(|(i, p)| (format!("chassis_rear_{i}"), p));
        let parts = std::iter::once(("chassis".to_owned(), &self.chassis))
            .chain(self.driveline.iter().map(|d| ("driveline".to_owned(), d)))
            .chain(rear);
        for (stem, part) in parts {
            if part.output_enabled() {
                out.extend(self.output.target(&stem, vec![part]));
            }
        }
        for (track, name) in self.tracks.iter().zip(["LEFT", "RIGHT"]) {
            out.extend(track.output_targets(&self.output, name));
        }
        out
    }

    /// The parts of `ChTrackedVehicle::SaveCheckpoint` and `LoadCheckpoint`,
    /// in file order; see [super::VehicleCheckpoint] and
    /// [TrackRecord::checkpoint_parts].
    pub fn checkpoint_parts(&self, compiled_quirks: bool) -> Vec<&PartRecord> {
        let mut parts: Vec<&PartRecord> = vec![&self.chassis];
        parts.extend(&self.rear_chassis);
        for track in &self.tracks {
            parts.extend(track.checkpoint_parts(compiled_quirks));
        }
        parts.extend(&self.driveline);
        if let Some(p) = &self.powertrain {
            parts.extend([&p.engine, &p.transmission]);
        }
        parts
    }

    /// `ChTrackedVehicle::ExportComponentList`: `chassis`, `left track` and
    /// `right track`. The C++ export has no rear chassis
    /// (`ChTrackedVehicle.cpp:490`, a TODO) and no driveline; the default adds
    /// `rear chassis` and `driveline`, `compiled_quirks` leaves them out.
    pub fn component_list(&self, compiled_quirks: bool) -> Value {
        let q = compiled_quirks;
        let mut fields = vec![
            ("name", Value::Str(self.name.clone())),
            ("template", Value::Str(self.template.clone())),
            ("chassis", self.chassis.component_list(q)),
            ("left track", self.tracks[0].component_list(q)),
            ("right track", self.tracks[1].component_list(q)),
        ];
        if !q {
            fields.push(("rear chassis", list(&self.rear_chassis, q)));
            if let Some(line) = &self.driveline {
                fields.push(("driveline", line.component_list(q)));
            }
        }
        Value::object(fields)
    }

    /// `ChTrackedVehicle::LogConstraintViolations`: the left, then the right
    /// track.
    pub fn constraint_violations(&self) -> Vec<TrackGroup> {
        let tracks = self.tracks.iter().zip(SIDES);
        tracks
            .flat_map(|(t, side)| t.constraint_violations(side))
            .collect()
    }

    /// `ChTrackedVehicle::LogSubsystemTypes`: the text of the C++ function.
    pub fn subsystem_types(&self) -> String {
        let mut text = String::from("\nSubsystem types\n");
        let line = |label: &str, p: &PartRecord| {
            format!("{label}{}\n{}", p.template, tag_line(p, self.tag))
        };
        text += &line("Chassis:        ", &self.chassis);
        if let Some(p) = &self.powertrain {
            text += &format!(
                "Powertrain:\n  Engine:       {}\n  Transmission: {}\n",
                p.engine.template, p.transmission.template
            );
        }
        if let Some(d) = &self.driveline {
            text += &format!("Driveline:      {}\n", d.template);
        }
        for (i, track) in self.tracks.iter().enumerate() {
            text += &format!("Track {i}\n");
            text += &line("  Sprocket:   ", &track.sprocket);
            text += &line("  Idler:   ", &track.idler.part);
            if let Some(s) = track.suspensions.first() {
                text += &line("  Suspension:   ", &s.part);
                text += &line("  Road-wheel:   ", &s.wheel.part);
            }
            if let Some(r) = track.rollers.first() {
                text += &line("  Roller:   ", &r.part);
            }
        }
        text
    }
}
