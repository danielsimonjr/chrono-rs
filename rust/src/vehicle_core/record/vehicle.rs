// Copyright (c) 2014 projectchrono.org. BSD license, see LICENSE.
//! The part records of a wheeled vehicle: `ChVehicle`, `ChWheeledVehicle`
//! and `ChAxle` without their simulation state.
use super::{
    field::{named, record, Field},
    BodyItem, PartRecord, MAX_NAME,
};
use crate::{
    chrono_io::output::{file_name, Components, OutputFormat, OutputMode},
    json::Value,
    mbs_yaml::utils::VisualizationType,
    vehicle_core::{extract_part_tag, extract_vehicle_tag},
    wheel::Side,
};
use std::fmt::Write;

/// Largest number of axles, steering mechanisms, subchassis or rear chassis.
pub const MAX_AXLES: usize = 64;

/// `WheelLocation`: the only wheel of a side, or the inner or outer one.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum WheelLocation {
    Single,
    Inner,
    Outer,
}

named!(WheelLocation {
    Single = "single",
    Inner = "inner",
    Outer = "outer",
});

named!(OutputFormat {
    None = "none",
    Ascii = "ascii",
    Hdf5 = "hdf5",
});

named!(OutputMode {
    Frames = "frames",
    Series = "series",
});

record! {
    WheelRecord {
        part: PartRecord = "part",
        /// `ChWheel::GetTire`.
        tire: Option<PartRecord> = "tire",
    }
}

record! {
    /// `ChAxle`: wheels are left then right, the inner pair first.
    AxleRecord {
        suspension: PartRecord = "suspension",
        /// Left and right, or empty.
        brakes: Vec<PartRecord> = "brakes",
        wheels: Vec<WheelRecord> = "wheels",
        antiroll: Option<PartRecord> = "antiroll",
    }
}

record! {
    /// `ChPowertrainAssembly`.
    PowertrainRecord { engine: PartRecord = "engine", transmission: PartRecord = "transmission" }
}

record! {
    /// Arguments of `ChVehicle::SetOutput` and the progress of the output.
    OutputSettings {
        format: OutputFormat = "format",
        mode: OutputMode = "mode",
        dir: String = "dir",
        /// Root name of the output files.
        name: String = "name",
        /// Interval between outputs in s.
        step: f64 = "step",
        /// Time of the next output in s.
        next: f64 = "next",
        /// Frame of the next output.
        frame: i64 = "frame",
    }
}

record! {
    VehicleRecord {
        name: String = "name",
        template: String = "template",
        /// `GetVehicleTag`.
        tag: u16 = "tag",
        chassis: PartRecord = "chassis",
        rear_chassis: Vec<PartRecord> = "rearChassis",
        connectors: Vec<PartRecord> = "connectors",
        subchassis: Vec<PartRecord> = "subchassis",
        steerings: Vec<PartRecord> = "steerings",
        axles: Vec<AxleRecord> = "axles",
        driveline: Option<PartRecord> = "driveline",
        powertrain: Option<PowertrainRecord> = "powertrain",
        output: OutputSettings = "output",
        /// The chassis can touch the wheels and tires of this vehicle.
        chassis_vehicle_collide: bool = "chassisVehicleCollide",
    }
}

/// `OutputData`: one output database and the parts written to it.
#[derive(Clone, Debug, PartialEq)]
pub struct OutputTarget<'a> {
    /// File name without the directory; see [file_name].
    pub file: String,
    pub parts: Vec<&'a PartRecord>,
}

impl OutputTarget<'_> {
    /// `OutputData::Write`: the component sets of this database in part
    /// order, for one write of an output writer
    /// ([crate::chrono_io::output_ascii::OutputAscii::write]). `state`
    /// supplies the component states of a part; None ends the write.
    pub fn components(
        &self,
        state: impl FnMut(&&PartRecord) -> Option<Components>,
    ) -> Option<Vec<Components>> {
        self.parts.iter().map(state).collect()
    }
}

/// Constraint violations of the joints on one side of a suspension or of a
/// steering mechanism.
#[derive(Clone, Debug, PartialEq)]
pub struct ViolationGroup {
    /// Axle index and side, or the steering index and None.
    pub index: usize,
    pub side: Option<Side>,
    /// Joint name and violations in m or rad.
    pub joints: Vec<(String, Vec<f64>)>,
}

/// `ChVehicle::AnyOutput`: any part of the list writes output.
pub fn any_output(parts: &[PartRecord]) -> bool {
    parts.iter().any(PartRecord::output_enabled)
}

impl AxleRecord {
    /// `ChAxle::GetWheel`. None when the location does not match the number
    /// of wheels (the C++ class asserts this in debug builds only).
    pub fn wheel(&self, side: Side, location: WheelLocation) -> Option<&WheelRecord> {
        let base = match (location, self.wheels.len()) {
            (WheelLocation::Single, 2) | (WheelLocation::Inner, 4) => 0,
            (WheelLocation::Outer, 4) => 2,
            _ => return None,
        };
        self.wheels.get(base + usize::from(side == Side::Right))
    }

    /// `ChAxle::GetBrake`.
    pub fn brake(&self, side: Side) -> Option<&PartRecord> {
        self.brakes.get(usize::from(side == Side::Right))
    }

    /// `ChAxle::SetOutput`: suspension, brakes, wheels and anti-roll bar.
    pub fn set_output(&mut self, state: bool) {
        self.set_mechanism_output(state);
        for wheel in &mut self.wheels {
            wheel.part.set_output(state);
        }
    }

    fn set_mechanism_output(&mut self, state: bool) {
        self.suspension.set_output(state);
        for part in self.brakes.iter_mut().chain(&mut self.antiroll) {
            part.set_output(state);
        }
    }

    fn valid(&self) -> bool {
        matches!(self.brakes.len(), 0 | 2) && matches!(self.wheels.len(), 2 | 4)
    }
}

/// The tag line of a part in the LogSubsystemTypes texts.
pub(super) fn tag_line(part: &PartRecord, vehicle: u16) -> String {
    let tag = part.body_tag(vehicle);
    format!(
        "         vehicle tag: {vehicle}         body tag:    {tag} [ {} + {} ]\n",
        extract_vehicle_tag(tag),
        extract_part_tag(tag)
    )
}

impl OutputSettings {
    /// `ChVehicle::SetOutput`. The frame count and the next output time are
    /// kept, as in C++. A negative or nonfinite step or a name above
    /// [MAX_NAME] bytes is rejected.
    pub fn set(
        &mut self,
        format: OutputFormat,
        mode: OutputMode,
        dir: &str,
        name: &str,
        step: f64,
    ) -> Option<()> {
        if !(step >= 0. && step.is_finite()) || dir.len().max(name.len()) > MAX_NAME {
            return None;
        }
        *self = Self {
            format,
            mode,
            dir: dir.to_owned(),
            name: name.to_owned(),
            step,
            ..self.clone()
        };
        Some(())
    }

    /// The output test of `ChVehicle::Advance` at system time `time` in s:
    /// the frame to write now, or None. A due output moves the next time by
    /// one step from its previous value, not from `time`.
    pub fn due(&mut self, time: f64) -> Option<i64> {
        if self.format == OutputFormat::None || time.is_nan() || time < self.next {
            return None;
        }
        let frame = self.frame;
        self.next += self.step;
        self.frame += 1;
        Some(frame)
    }

    /// The database `<name>_<stem>` for `parts`; None without a format.
    pub(super) fn target<'a>(
        &self,
        stem: &str,
        parts: Vec<&'a PartRecord>,
    ) -> Option<OutputTarget<'a>> {
        let file = file_name(&format!("{}_{stem}", self.name), self.mode, self.format)?;
        Some(OutputTarget { file, parts })
    }

    pub(super) fn valid(&self) -> bool {
        self.step >= 0. && self.frame >= 0
    }
}

pub(super) fn list(parts: &[PartRecord], compiled_quirks: bool) -> Value {
    Value::Array(
        parts
            .iter()
            .map(|p| p.component_list(compiled_quirks))
            .collect(),
    )
}

impl VehicleRecord {
    /// A record from its JSON form; see [PartRecord::from_value] for the
    /// limits. Every axle has two or four wheels and no brake or two.
    pub fn from_value(value: &Value) -> Option<Self> {
        let car = Self::read(Some(value))?;
        let counts = [
            car.axles.len(),
            car.steerings.len(),
            car.subchassis.len(),
            car.rear_chassis.len(),
            car.connectors.len(),
        ];
        let valid = counts.iter().all(|&n| n <= MAX_AXLES)
            && car.axles.iter().all(AxleRecord::valid)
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

    /// Every part once: chassis, rear chassis, connectors, subchassis,
    /// steering, axles, driveline, engine and transmission.
    pub fn parts(&self) -> impl Iterator<Item = &PartRecord> {
        std::iter::once(&self.chassis)
            .chain(&self.rear_chassis)
            .chain(&self.connectors)
            .chain(&self.subchassis)
            .chain(&self.steerings)
            .chain(self.axles.iter().flat_map(|a| {
                std::iter::once(&a.suspension)
                    .chain(&a.brakes)
                    .chain(
                        a.wheels
                            .iter()
                            .flat_map(|w| std::iter::once(&w.part).chain(&w.tire)),
                    )
                    .chain(&a.antiroll)
            }))
            .chain(&self.driveline)
            .chain(
                self.powertrain
                    .iter()
                    .flat_map(|p| [&p.engine, &p.transmission]),
            )
    }

    /// `ChWheeledVehicle::GetWheel`.
    pub fn wheel(&self, axle: usize, side: Side, location: WheelLocation) -> Option<&WheelRecord> {
        self.axles.get(axle)?.wheel(side, location)
    }

    /// `ChWheeledVehicle::GetTire`.
    pub fn tire(&self, axle: usize, side: Side, location: WheelLocation) -> Option<&PartRecord> {
        self.wheel(axle, side, location)?.tire.as_ref()
    }

    /// `ChWheeledVehicle::GetBrake`.
    pub fn brake(&self, axle: usize, side: Side) -> Option<&PartRecord> {
        self.axles.get(axle)?.brake(side)
    }

    /// `ChVehicle::HasBushings`: a joint of any part is a bushing. The parts
    /// add theirs to the load container of the chassis.
    pub fn has_bushings(&self) -> bool {
        self.parts().any(PartRecord::has_bushings)
    }

    /// `ChWheeledVehicle::GetBodyList`: chassis, rear chassis, subchassis,
    /// then per axle suspension, wheels with their tires and anti-roll bar,
    /// then steering.
    pub fn body_list(&self) -> Vec<&BodyItem> {
        let mut parts: Vec<&PartRecord> = vec![&self.chassis];
        parts.extend(self.rear_chassis.iter().chain(&self.subchassis));
        for axle in &self.axles {
            parts.push(&axle.suspension);
            for wheel in &axle.wheels {
                parts.push(&wheel.part);
                parts.extend(&wheel.tire);
            }
            parts.extend(&axle.antiroll);
        }
        parts.extend(&self.steerings);
        parts.iter().flat_map(|p| &p.components.bodies).collect()
    }

    /// `ChWheeledVehicle::ExportComponentList`. The C++ export has no rear
    /// chassis (`ChWheeledVehicle.cpp:516`, a TODO); the default adds
    /// `rear chassis`, `wheel`, `tire` and `driveline` and `compiled_quirks`
    /// writes the C++ members only.
    pub fn component_list(&self, compiled_quirks: bool) -> Value {
        let q = compiled_quirks;
        let parts = |f: &dyn Fn(&AxleRecord) -> Vec<&PartRecord>| {
            Value::Array(
                self.axles
                    .iter()
                    .flat_map(f)
                    .map(|p| p.component_list(q))
                    .collect(),
            )
        };
        let mut fields = vec![
            ("name", Value::Str(self.name.clone())),
            ("template", Value::Str(self.template.clone())),
            ("chassis", self.chassis.component_list(q)),
            ("subchassis", list(&self.subchassis, q)),
            ("steering", list(&self.steerings, q)),
            ("suspension", parts(&|a| vec![&a.suspension])),
            ("brake", parts(&|a| a.brakes.iter().collect())),
            ("anti-roll bar", parts(&|a| a.antiroll.iter().collect())),
        ];
        if !q {
            fields.push(("rear chassis", list(&self.rear_chassis, q)));
            let wheels = |a: &AxleRecord| -> Vec<PartRecord> {
                a.wheels.iter().map(|w| w.part.clone()).collect()
            };
            let all: Vec<_> = self.axles.iter().flat_map(wheels).collect();
            fields.push(("wheel", list(&all, q)));
            fields.push((
                "tire",
                parts(&|a| a.wheels.iter().filter_map(|w| w.tire.as_ref()).collect()),
            ));
            if let Some(line) = &self.driveline {
                fields.push(("driveline", line.component_list(q)));
            }
        }
        Value::object(fields)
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

    /// `SetSubchassisVisualizationType`.
    pub fn set_subchassis_visualization(&mut self, vis: VisualizationType) {
        for part in &mut self.subchassis {
            part.set_visualization(vis);
        }
    }

    /// `SetSteeringVisualizationType`.
    pub fn set_steering_visualization(&mut self, vis: VisualizationType) {
        for part in &mut self.steerings {
            part.set_visualization(vis);
        }
    }

    /// `SetSuspensionVisualizationType`.
    pub fn set_suspension_visualization(&mut self, vis: VisualizationType) {
        for axle in &mut self.axles {
            axle.suspension.set_visualization(vis);
        }
    }

    /// `SetWheelVisualizationType`.
    pub fn set_wheel_visualization(&mut self, vis: VisualizationType) {
        for wheel in self.axles.iter_mut().flat_map(|a| &mut a.wheels) {
            wheel.part.set_visualization(vis);
        }
    }

    /// `SetTireVisualizationType`: wheels without a tire are skipped.
    pub fn set_tire_visualization(&mut self, vis: VisualizationType) {
        let wheels = self.axles.iter_mut().flat_map(|a| &mut a.wheels);
        for tire in wheels.filter_map(|w| w.tire.as_mut()) {
            tire.set_visualization(vis);
        }
    }

    /// `ChVehicle::SetChassisCollide`: main and rear chassis.
    pub fn set_chassis_collide(&mut self, state: bool) {
        for part in std::iter::once(&mut self.chassis).chain(&mut self.rear_chassis) {
            part.collide = state;
        }
    }

    /// `ChWheeledVehicle::SetWheelCollide`.
    pub fn set_wheel_collide(&mut self, state: bool) {
        for wheel in self.axles.iter_mut().flat_map(|a| &mut a.wheels) {
            wheel.part.collide = state;
        }
    }

    /// `ChVehicle::SetChassisOutput`: main and rear chassis.
    pub fn set_chassis_output(&mut self, state: bool) {
        for part in std::iter::once(&mut self.chassis).chain(&mut self.rear_chassis) {
            part.set_output(state);
        }
    }

    /// `SetAxleOutput`: suspension, brakes and anti-roll bar of axle `id`.
    /// An axle without brakes is accepted; the C++ function dereferences the
    /// missing brakes (`ChWheeledVehicle.cpp:592`).
    pub fn set_axle_output(&mut self, id: usize, state: bool) -> Option<()> {
        self.axles.get_mut(id)?.set_mechanism_output(state);
        Some(())
    }

    /// `SetSteeringOutput`.
    pub fn set_steering_output(&mut self, id: usize, state: bool) -> Option<()> {
        self.steerings.get_mut(id)?.set_output(state);
        Some(())
    }

    /// `SetSubchassisOutput`.
    pub fn set_subchassis_output(&mut self, id: usize, state: bool) -> Option<()> {
        self.subchassis.get_mut(id)?.set_output(state);
        Some(())
    }

    /// `SetDrivelineOutput`; no effect without a driveline.
    pub fn set_driveline_output(&mut self, state: bool) {
        if let Some(line) = &mut self.driveline {
            line.set_output(state);
        }
    }

    /// `ChVehicle::SetOutput` ([OutputSettings::set]).
    pub fn set_output(
        &mut self,
        format: OutputFormat,
        mode: OutputMode,
        dir: &str,
        name: &str,
        step: f64,
    ) -> Option<()> {
        self.output.set(format, mode, dir, name, step)
    }

    /// The frame to write at system time `time` in s ([OutputSettings::due]).
    pub fn output_due(&mut self, time: f64) -> Option<i64> {
        self.output.due(time)
    }

    /// `ChWheeledVehicle::InitializeOutput` and `WriteOutput`: the databases
    /// of the parts with output enabled, in write order. An axle database
    /// holds its suspension, brakes and anti-roll bar and depends on the
    /// suspension flag alone. The C++ class fixes the databases at the first
    /// output and fails on a flag that is set later; here they follow the
    /// flags.
    pub fn output_targets(&self) -> Vec<OutputTarget<'_>> {
        let target = |stem: String, enabled: bool, parts| {
            enabled.then(|| self.output.target(&stem, parts)).flatten()
        };
        let single = |stem: &str, part| {
            target(
                stem.to_owned(),
                PartRecord::output_enabled(part),
                vec![part],
            )
        };
        let line = self.driveline.iter().map(|d| single("driveline", d));
        let lists = [
            ("chassis_rear", &self.rear_chassis),
            ("subchassis", &self.subchassis),
            ("steering", &self.steerings),
        ];
        let lists = lists.into_iter().flat_map(|(stem, parts)| {
            let named = parts.iter().enumerate();
            named.map(move |(i, part)| single(&format!("{stem}_{i}"), part))
        });
        let axles = self.axles.iter().enumerate().map(|(i, a)| {
            let parts = std::iter::once(&a.suspension);
            let parts = parts.chain(&a.brakes).chain(&a.antiroll).collect();
            target(format!("axle_{i}"), a.suspension.output_enabled(), parts)
        });
        std::iter::once(single("chassis", &self.chassis))
            .chain(line)
            .chain(lists)
            .chain(axles)
            .flatten()
            .collect()
    }

    /// The parts of `SaveCheckpoint` and `LoadCheckpoint`, in file order;
    /// see [super::VehicleCheckpoint]. Wheels, tires and connectors have no
    /// section.
    pub fn checkpoint_parts(&self) -> Vec<&PartRecord> {
        let mut parts: Vec<&PartRecord> = vec![&self.chassis];
        parts.extend(self.rear_chassis.iter().chain(&self.subchassis));
        parts.extend(&self.steerings);
        for axle in &self.axles {
            parts.push(&axle.suspension);
            parts.extend(axle.brakes.iter().chain(&axle.antiroll));
        }
        parts.extend(&self.driveline);
        if let Some(p) = &self.powertrain {
            parts.extend([&p.engine, &p.transmission]);
        }
        parts
    }

    /// `ChWheeledVehicle::LogConstraintViolations`: the joints of each
    /// suspension by side (the `_L` or `_R` suffix of the joint name), then
    /// those of each steering mechanism.
    pub fn constraint_violations(&self) -> Vec<ViolationGroup> {
        let joints = |part: &PartRecord, suffix: &str| {
            part.components
                .joints
                .iter()
                .filter(|j| j.name.ends_with(suffix))
                .map(|j| (j.name.clone(), j.violations.clone()))
                .collect()
        };
        let mut groups = Vec::new();
        for (index, axle) in self.axles.iter().enumerate() {
            for (side, suffix) in [(Side::Left, "_L"), (Side::Right, "_R")] {
                groups.push(ViolationGroup {
                    index,
                    side: Some(side),
                    joints: joints(&axle.suspension, suffix),
                });
            }
        }
        for (index, part) in self.steerings.iter().enumerate() {
            groups.push(ViolationGroup {
                index,
                side: None,
                joints: joints(part, ""),
            });
        }
        groups
    }

    /// `ChWheeledVehicle::LogSubsystemTypes`: the text of the C++ function
    /// with two corrections: a wheel without a tire writes no tire line (the
    /// C++ function dereferences the missing tire,
    /// `ChWheeledVehicle.cpp:452-456`) and the vehicle tag of a brake ends
    /// its line. `compiled_quirks` keeps the C++ line of the brake.
    pub fn subsystem_types(&self, compiled_quirks: bool) -> String {
        let mut text = String::from("\nSubsystem types\n");
        let tags = |p: &PartRecord| tag_line(p, self.tag);
        let mut line = |s: String| text.write_str(&s).expect("a String accepts all text");
        line(format!("Chassis:        {}\n", self.chassis.template));
        line(tags(&self.chassis));
        if let Some(p) = &self.powertrain {
            line(format!(
                "Powertrain:\n  Engine:       {}\n  Transmission: {}\n",
                p.engine.template, p.transmission.template
            ));
        }
        if let Some(d) = &self.driveline {
            line(format!("Driveline:      {}\n", d.template));
        }
        for (i, s) in self.steerings.iter().enumerate() {
            line(format!("Steering {i}:     {}\n{}", s.template, tags(s)));
        }
        for (i, axle) in self.axles.iter().enumerate() {
            let s = &axle.suspension;
            line(format!(
                "Axle {i}\n  Suspension:   {}\n{}",
                s.template,
                tags(s)
            ));
            if let Some(bar) = &axle.antiroll {
                line(format!("  Antiroll bar: {}\n{}", bar.template, tags(bar)));
            }
            if let Some(brake) = axle.brakes.first() {
                let end = if compiled_quirks { "" } else { "\n" };
                line(format!(
                    "  Brake:        {}\n         vehicle tag: {}{end}",
                    brake.template, self.tag
                ));
            }
            if let Some(wheel) = axle.wheels.first() {
                let part = &wheel.part;
                line(format!("  Wheel:        {}\n{}", part.template, tags(part)));
                if let Some(tire) = &wheel.tire {
                    line(format!("  Tire:         {}\n", tire.template));
                }
            }
        }
        text
    }
}
