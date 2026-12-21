// Copyright (c) 2014 projectchrono.org. BSD license, see LICENSE.
//! Chrono JSON archives of math values, commands and ChSystemNSC motor assemblies.
//! See [MathArchive] for by-value data and [SequenceArchive] for shared motion laws.
//! [AdmmArchive], [ApgdArchive], [BbArchive], [ProjectedSweepArchive] and [LumpedArchive]
//! store solver settings separately from simulation state. See also the HHT timestepper archive.
//!
//! Read initial angle or speed motor assemblies, including displaced
//! anchors on grounded rotors. Resume these assemblies from a completed step.
//! Object identities and shared command functions survive export. A simulation
//! is independent of the saved assembly. Use [SystemArchive::to_json] to
//! export that assembly or [Simulation::checkpoint_json] to save a new step.

mod admm;
mod anchor;
mod apgd;
mod bb;
mod bezier;
mod body;
mod factory;
mod functions;
mod hht;
mod lumped;
mod math_archive;
mod sequence;
mod settings;
mod simulation;
mod sweep;
mod vi;

use self::{
    body::{body, frame, vector},
    functions::Functions,
};
use crate::{
    math::{Frame, Quat, Vec3},
    physics::Body,
    vehicle_json::Object,
};
pub use admm::AdmmArchive;
pub use apgd::ApgdArchive;
pub use bb::BbArchive;
pub use factory::{archive_class, inspect_archive, ArchiveClass, ArchiveUse, ARCHIVE_CLASSES};
pub use functions::FunctionLibrary;
pub use hht::{HhtArchive, ImplicitArchive, NewmarkArchive};
pub use lumped::{LumpedArchive, LumpedPsorArchive};
pub use math_archive::{FrameArchive, FrameGroup, MathArchive, MathValue};
pub use sequence::SequenceArchive;
pub use settings::{SystemSettingsArchive, SystemSolver};
pub use simulation::Simulation;
use std::collections::{BTreeMap, BTreeSet};
pub use sweep::{ChronoPsorArchive, PJacobiArchive, ProjectedSweepArchive};

const MAX_BYTES: usize = 4 * 1024 * 1024;
const MAX_ID: u32 = i32::MAX as u32;

#[derive(Default)]
struct Metadata<'a> {
    function_classes: BTreeSet<&'a str>,
    versions: BTreeSet<&'a str>,
    types: BTreeMap<u32, &'a str>,
    references: Vec<(u32, &'a str)>,
}

impl<'a> Metadata<'a> {
    fn visit(&mut self, o: &'a Object) -> Option<()> {
        if o.contains("_type") && !o.contains("_object_ID") && !o.contains("_reference_ID") {
            return None;
        }
        if o.contains("_object_ID") {
            let id = o.id("_object_ID")?;
            let class = o.string("_type")?;
            let registration = archive_class(class, None)?;
            if registration.is_abstract
                || !(1..=MAX_ID).contains(&id)
                || self.types.insert(id, class).is_some()
            {
                return None;
            }
            // Object keys are sorted. For operators the first operand is
            // visited before the second, matching ChFunctionOperator::ArchiveIn.
            // ChFunctionCycloidal only calls the base archive, without
            // writing or consuming a version for its concrete class.
            if class.starts_with("ChFunction") {
                let needs_version =
                    registration.writes_version() && self.function_classes.insert(class);
                if o.contains(&format!("_version_{class}")) != needs_version {
                    return None;
                }
            }
        }
        if o.contains("_reference_ID") {
            let id = o.id("_reference_ID")?;
            if id == 0 {
                if !o.only_keys(&["_reference_ID"]) {
                    return None;
                }
            } else {
                if !o.only_keys(&["_reference_ID", "_type"]) {
                    return None;
                }
                self.references.push((id, o.string("_type")?));
            }
        }
        for key in o.keys() {
            if key.starts_with("_version_") {
                let version = o.id(key)?;
                let valid = if key.starts_with("_version_Ch") {
                    archive_class(key.strip_prefix("_version_")?, Some(version))?.writes_version()
                } else {
                    version == u32::from(key == "_version_N6chrono26ChMatrix_dense_version_tagE")
                };
                if !valid || !self.versions.insert(key) {
                    return None;
                }
            } else if let Some(child) = o.object(key) {
                self.visit(child)?;
            } else if let Some(children) = o.objects(key) {
                for child in children {
                    self.visit(child)?;
                }
            }
        }
        Some(())
    }

    fn checked(root: &'a Object) -> Option<Self> {
        let mut meta = Self::default();
        meta.visit(root)?;
        for (id, kind) in &meta.references {
            if meta.types.get(id)? != kind {
                return None;
            }
        }
        Some(meta)
    }

    fn validate(root: &'a Object) -> Option<()> {
        let mut meta = Self::checked(root)?;
        // VersionRead consumes the version field in the first record of
        // each class. Merely finding it elsewhere in the document would
        // produce JSON that ChArchiveInJSON cannot read.
        let sys = root.object("sys")?;
        let assembly = sys.object("assembly")?;
        let body = assembly.objects("bodies")?.first()?;
        let coordinates = body.object("m_csys")?;
        let variables = body.object("variables")?;
        let links = assembly.objects("links")?;
        let motor = links.first()?;
        let mut require = |record: &Object, tags: &[&str]| {
            tags.iter()
                .all(|&tag| record.contains(tag) && meta.versions.remove(tag))
                .then_some(())
        };
        require(
            sys,
            &["_version_ChSystemNSC", "_version_N6chrono8ChSystemE"],
        )?;
        require(
            assembly,
            &[
                "_version_ChAssembly",
                "_version_ChPhysicsItem",
                "_version_N6chrono5ChObjE",
            ],
        )?;
        require(
            body,
            &[
                "_version_ChBody",
                "_version_N6chrono11ChBodyFrameE",
                "_version_N6chrono13ChFrameMovingIdEE",
                "_version_N6chrono7ChFrameIdEE",
            ],
        )?;
        require(coordinates, &["_version_N6chrono10ChCoordsysIdEE"])?;
        require(
            coordinates.object("pos")?,
            &["_version_N6chrono9ChVector3IdEE"],
        )?;
        require(
            coordinates.object("rot")?,
            &["_version_N6chrono12ChQuaternionIdEE"],
        )?;
        require(
            variables,
            &[
                "_version_ChVariablesBodyOwnMass",
                "_version_N6chrono11ChVariablesE",
            ],
        )?;
        require(
            variables.object("inertia")?,
            &["_version_N6chrono26ChMatrix_dense_version_tagE"],
        )?;
        // Speed and angle motors share the base classes, but Chrono writes
        // each concrete version at the first instance of that type.
        for class in ["ChLinkMotorRotationSpeed", "ChLinkMotorRotationAngle"] {
            if let Some(link) = links.iter().find(|o| o.string("_type") == Some(class)) {
                require(link, &[&format!("_version_{class}")])?;
            }
        }
        require(
            motor,
            &[
                "_version_N6chrono19ChLinkMotorRotationE",
                "_version_N6chrono11ChLinkMotorE",
                "_version_ChLinkMateGeneric",
                "_version_ChLinkMate",
                "_version_N6chrono6ChLinkE",
                "_version_N6chrono10ChLinkBaseE",
            ],
        )?;
        require(motor.object("m_func")?, &["_version_N6chrono10ChFunctionE"])?;
        require(sys.object("descriptor")?, &["_version_ChSystemDescriptor"])?;
        require(
            sys.object("solver")?,
            &[
                "_version_N6chrono19ChIterativeSolverVIE",
                "_version_N6chrono8ChSolverE",
            ],
        )?;
        let solver = sys.object("solver")?;
        let class = archive_class(solver.string("_type")?, None)?;
        if class.writes_version() {
            require(solver, &[&format!("_version_{}", class.name)])?;
        }
        for class in meta.function_classes {
            meta.versions.remove(format!("_version_{class}").as_str());
        }
        if !meta.versions.is_empty() {
            return None;
        }
        Some(())
    }
}

fn fields(o: &Object, allowed: &[&str]) -> bool {
    o.keys()
        .all(|k| k.starts_with("_version_") || allowed.contains(&k))
}

fn check_item(o: &Object, time: f64) -> Option<()> {
    o.string("m_name")?;
    o.signed("m_tag")?;
    (o.number("ChTime")? == time
        && o.object("visual_model")?.id("_reference_ID")? == 0
        && o.empty_array("cameras"))
    .then_some(())
}

fn check_system(sys: &Object, checkpoint: bool) -> Option<f64> {
    let time = sys.number("ch_time")?;
    let dt = sys.number("step")?;
    let steps = sys.id("stepcount")?;
    if !(time.is_finite() && dt.is_finite() && dt > 0.) {
        return None;
    }
    if checkpoint {
        if steps == 0 || time < dt || (steps == 1) != (time == dt) {
            return None;
        }
    } else if time != 0. || steps != 0 {
        return None;
    }
    if !fields(
        sys,
        &[
            "assembly",
            "G_acc",
            "ch_time",
            "step",
            "stepcount",
            "write_matrix",
            "use_sleeping",
            "descriptor",
            "solver",
            "max_penetration_recovery_speed",
            "composition_strategy",
        ],
    ) || sys.boolean("write_matrix")?
        || sys.boolean("use_sleeping")?
        || sys.number("max_penetration_recovery_speed")? < 0.
        || !sys.object("composition_strategy")?.only_keys(&[])
    {
        return None;
    }
    let descriptor = sys.object("descriptor")?;
    if !fields(descriptor, &["_object_ID", "_type"])
        || descriptor.string("_type")? != "ChSystemDescriptor"
    {
        return None;
    }
    descriptor.id("_object_ID")?;
    let solver = sys.object("solver")?;
    solver.id("_object_ID")?;
    let a = sys.object("assembly")?;
    check_item(a, time)?;
    (fields(
        a,
        &[
            "m_name",
            "m_tag",
            "ChTime",
            "visual_model",
            "cameras",
            "bodies",
            "links",
            "shafts",
            "meshes",
            "other_physics_items",
        ],
    ) && a.empty_array("shafts")
        && a.empty_array("meshes")
        && a.empty_array("other_physics_items"))
    .then_some(time)
}

/// Units of a motor's command function, independent of its function class.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum MotorKind {
    /// Relative angular velocity in radians per second.
    Speed,
    /// Relative angle in radians, before adding the archived offset.
    Angle,
}

#[derive(Clone, Copy, Debug)]
struct AngleMotor {
    first: usize,
    second: usize,
    markers: [Quat; 2],
    offset: f64,
}

#[derive(Clone, Copy, Debug)]
struct Motor {
    local: [Frame; 2],
    id: u32,
    first: usize,
    second: usize,
    function: u32,
    frame: Frame,
    angle: Option<AngleMotor>,
}

impl Motor {
    // Retain the original centering tolerance for checkpoint compatibility.
    fn displaced(markers: &[Frame; 2]) -> bool {
        markers.iter().any(|f| f.position.norm() > 1e-12)
    }

    fn endpoints(
        o: &Object,
        indices: &BTreeMap<u32, usize>,
        bodies: &[Body],
    ) -> Option<[(usize, Frame, Frame); 2]> {
        // ChLinkMate stores joint frames relative to each body. Support local Z
        // motors, including mounts displaced from the center of mass.
        let endpoint = |body_key: &str, frame_key: &str| {
            let index = *indices.get(&o.object(body_key)?.id("_reference_ID")?)?;
            let record = o.object(frame_key)?;
            if !record.only_keys(&["m_csys"]) {
                return None;
            }
            let local = frame(record.object("m_csys")?)?;
            if (local.rotation.rotate(Vec3::Z) - Vec3::Z).norm() > 1e-12 {
                return None;
            }
            let global = bodies[index].frame() * local;
            global
                .position
                .is_finite()
                .then_some((index, global, local))
        };
        Some([
            endpoint("m_body1", "m_frame1")?,
            endpoint("m_body2", "m_frame2")?,
        ])
    }

    fn read(
        o: &Object,
        indices: &BTreeMap<u32, usize>,
        bodies: &[Body],
        functions: &mut Functions,
        time: f64,
    ) -> Option<Self> {
        check_item(o, time)?;
        let angle = o.number("mrot")?;
        let offset = o.number("rot_offset")?;
        if !fields(
            o,
            &[
                "_type",
                "_object_ID",
                "m_name",
                "m_tag",
                "ChTime",
                "visual_model",
                "cameras",
                "disabled",
                "valid",
                "broken",
                "m_body1",
                "m_body2",
                "m_frame1",
                "m_frame2",
                "c_x",
                "c_y",
                "c_z",
                "c_rx",
                "c_ry",
                "c_rz",
                "m_func",
                "mrot",
                "rot_offset",
                "avoid_angle_drift",
            ],
        ) || o.boolean("disabled")?
            || !o.boolean("valid")?
            || o.boolean("broken")?
            || !angle.is_finite()
            || (time == 0. && angle != 0.)
            || !offset.is_finite()
            || !["c_x", "c_y", "c_z", "c_rx", "c_ry", "c_rz"]
                .iter()
                .all(|k| o.boolean(k) == Some(true))
        {
            return None;
        }
        let [(first, a, local_a), (second, b, local_b)] = Self::endpoints(o, indices, bodies)?;
        let angle_motor = match o.string("_type")? {
            "ChLinkMotorRotationSpeed" => {
                if (offset != 0. && offset != angle) || !o.boolean("avoid_angle_drift")? {
                    return None;
                }
                None
            }
            // Angle motors store a command offset, never a drift correction.
            "ChLinkMotorRotationAngle" if !o.contains("avoid_angle_drift") => Some(AngleMotor {
                first,
                second,
                markers: [local_a.rotation, local_b.rotation],
                offset,
            }),
            _ => return None,
        };
        // ChLinkMotorRotation forms its Jacobian from the signed
        // relative quaternion. Antipodal frames reverse that Jacobian but
        // leave the commanded velocity term unchanged.
        let relative = b.rotation.conjugate() * a.rotation;
        let residual = relative * Quat::from_axis_angle(Vec3::Z, -angle);
        if first == second
            // An orbiting COM advances along the tangent while the marker
            // rotates along an arc. Check the saved gap with the mate rows.
            || ((time == 0. || !Self::displaced(&[local_a, local_b]))
                && (a.position - b.position).norm() > 1e-12)
            || residual.w < 0.
            || residual.vector().norm() > 1e-12
        {
            return None;
        }
        Some(Self {
            id: o.id("_object_ID")?,
            first,
            second,
            frame: a,
            local: [local_a, local_b],
            function: functions.read(o.object("m_func")?)?,
            angle: angle_motor,
        })
    }
}

/// Metadata of a body or motor in a system archive. The signed user tag
/// can be shared by multiple items and is independent of the archive ID.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct ArchiveItem<'a> {
    pub class: &'static ArchiveClass,
    pub name: &'a str,
    pub tag: i32,
}

/// A validated assembly with the archive's original object IDs.
pub struct SystemArchive {
    source: Object,
    time: f64,
    gravity: Vec3,
    bodies: Vec<Body>,
    ids: Vec<u32>,
    motors: Vec<Motor>,
    functions: Functions,
    jacobi: Option<crate::solver::PJacobi>,
}

impl SystemArchive {
    /// Read an initial JSON object named `sys`. Unsupported records,
    /// duplicate identities and unresolved references are errors.
    /// Includes default PSOR and fixed-sweep PJacobi. PJacobi supports
    /// centered speed motors with up to 100,000 motor sweeps per step.
    pub fn parse(text: &str) -> Option<Self> {
        if text.len() > MAX_BYTES {
            return None;
        }
        Self::read(Object::parse_archive(text)?, false)
    }

    /// Resume a saved, unforced assembly of axially driven rotors.
    /// Recover each speed motor's missing drift angle from its signed
    /// rotation. Angle motors retain their original command offset.
    /// A checkpoint cannot be edited. Reactions start at zero until a step
    /// computes them from the restored velocities. PJacobi warm multipliers
    /// are absent from Chrono JSON, so they reset to zero on every reload.
    pub fn from_checkpoint(text: &str) -> Option<Self> {
        if text.len() > MAX_BYTES {
            return None;
        }
        Self::read(Object::parse_archive(text)?, true)
    }

    fn read(source: Object, checkpoint: bool) -> Option<Self> {
        let solver = source.object("sys")?.object("solver")?;
        if solver.string("_type")? == "ChSolverPJacobi" {
            let standalone = Object::archive_record([("solver", solver.clone())]);
            let jacobi = PJacobiArchive::from_json(&standalone.to_archive()?)?.solver;
            let mut model = Self::read_model(source, checkpoint)?;
            // Independent blocks are equivalent to a global Jacobi sweep
            // only when no block can terminate early on its own tolerance.
            if jacobi.tolerance != 0.
                || jacobi.max_iterations.checked_mul(model.motors.len())? > 100_000
                || model
                    .motors
                    .iter()
                    .any(|m| m.angle.is_some() || Motor::displaced(&m.local))
            {
                return None;
            }
            model.jacobi = Some(jacobi);
            return Some(model);
        }
        if !fields(
            solver,
            &[
                "_object_ID",
                "_type",
                "solver_type",
                "verbose",
                "m_max_iterations",
                "m_warm_start",
                "m_tolerance",
                "m_omega",
                "m_shlambda",
            ],
        ) || solver.string("_type")? != "ChSolverPSOR"
            || solver.string("solver_type")? != "PSOR"
            || solver.boolean("verbose")?
            || solver.boolean("m_warm_start")?
            || solver.id("m_max_iterations")? != 50
            || solver.number("m_tolerance")? != 0.
            || solver.number("m_omega")? != 1.
            || solver.number("m_shlambda")? != 1.
        {
            return None;
        }
        Self::read_model(source, checkpoint)
    }

    // Called only after the selected reader has checked the entire solver payload.
    fn read_model(mut source: Object, checkpoint: bool) -> Option<Self> {
        if !source.only_keys(&["sys"]) {
            return None;
        }
        Metadata::validate(&source)?;
        let sys = source.object("sys")?;
        let time = check_system(sys, checkpoint)?;
        let gravity = vector(sys.object("G_acc")?)?;
        let assembly = sys.object("assembly")?;
        let records = assembly.objects("bodies")?;
        let links = assembly.objects("links")?;
        if records.len() < 2 || links.is_empty() || links.len() >= records.len() {
            return None;
        }
        let mut indices = BTreeMap::new();
        let mut ids = Vec::new();
        let mut bodies = Vec::new();
        let mut offset = 0;
        for record in records {
            let id = record.id("_object_ID")?;
            indices.insert(id, bodies.len());
            ids.push(id);
            let body = body(record, time, gravity)?;
            if checkpoint
                && record.object("variables")?.id("offset")? != velocity_offset(&body, &mut offset)
            {
                return None;
            }
            bodies.push(body);
        }
        let mut functions = Functions::default();
        let motors = links
            .iter()
            .map(|o| Motor::read(o, &indices, &bodies, &mut functions, time))
            .collect::<Option<Vec<_>>>()?;
        if checkpoint {
            Simulation::check_rotors(&bodies, &motors)?;
            Simulation::check_spins(
                &bodies,
                &motors,
                &functions,
                time,
                sys.number("step")?,
                sys.number("max_penetration_recovery_speed")?,
            )?;
            // Speed motors initialize aux_dt to zero on load. Rebase
            // that offset once, keeping the command offset of angle motors.
            let links = source
                .object_mut("sys")?
                .object_mut("assembly")?
                .objects_mut("links")?;
            for (link, motor) in links.iter_mut().zip(&motors) {
                if motor.angle.is_none() {
                    link.set_number("rot_offset", link.number("mrot")?)?;
                }
            }
        }
        // Numeric tokens and escaped strings may expand during a rewrite.
        // Keep every accepted archive and every successful edit exportable.
        if source.to_archive()?.len() > MAX_BYTES {
            return None;
        }
        Some(Self {
            source,
            time,
            gravity,
            bodies,
            ids,
            motors,
            functions,
            jacobi: None,
        })
    }

    /// Serialize the saved assembly for ChArchiveInJSON. Field order can change.
    pub fn to_json(&self) -> Option<String> {
        let json = self.source.to_archive()?;
        (json.len() <= MAX_BYTES).then_some(json)
    }
    pub fn body_ids(&self) -> &[u32] {
        &self.ids
    }
    pub fn motor_count(&self) -> usize {
        self.motors.len()
    }
    /// Return the command type in archive link order.
    pub fn motor_kind(&self, index: usize) -> Option<MotorKind> {
        Some(if self.motors.get(index)?.angle.is_some() {
            MotorKind::Angle
        } else {
            MotorKind::Speed
        })
    }
    /// Motor ID, first body ID, second body ID and command function ID.
    pub fn motor_ids(&self, index: usize) -> Option<[u32; 4]> {
        let m = self.motors.get(index)?;
        Some([m.id, self.ids[m.first], self.ids[m.second], m.function])
    }
    fn item_slot(&self, id: u32) -> Option<(&'static str, usize)> {
        if let Some(i) = self.ids.iter().position(|&n| n == id) {
            return Some(("bodies", i));
        }
        Some(("links", self.motors.iter().position(|m| m.id == id)?))
    }

    /// Read ArchiveContainerName and GetTag by body or motor archive ID.
    /// Commands, solvers and unresolved IDs return None.
    pub fn item(&self, id: u32) -> Option<ArchiveItem<'_>> {
        let (group, index) = self.item_slot(id)?;
        let item = self
            .source
            .object("sys")?
            .object("assembly")?
            .objects(group)?
            .get(index)?;
        let class = archive_class(item.string("_type")?, None)?;
        if !class.archive_container_name || !class.get_tag {
            return None;
        }
        Some(ArchiveItem {
            class,
            name: item.string("m_name")?,
            tag: item.signed("m_tag")?,
        })
    }

    /// Set the signed user tag of a body or motor without changing its name,
    /// identity, or references. Saved checkpoints are read-only.
    pub fn set_tag(&mut self, id: u32, tag: i32) -> bool {
        if self.time != 0. || !self.item(id).is_some_and(|item| item.class.set_tag) {
            return false;
        }
        let change = || {
            let (group, index) = self.item_slot(id)?;
            let mut source = self.source.clone();
            source
                .object_mut("sys")?
                .object_mut("assembly")?
                .objects_mut(group)?
                .get_mut(index)?
                .set_number("m_tag", f64::from(tag))?;
            (source.to_archive()?.len() <= MAX_BYTES).then_some(source)
        };
        let Some(source) = change() else { return false };
        self.source = source;
        true
    }

    /// Evaluate an archived time function by ID through the third derivative.
    pub fn sample(&self, id: u32, time: f64) -> Option<[f64; 4]> {
        self.functions.sample(id, time)
    }
    /// Change a constant motor command or operand and all references to it atomically.
    pub fn set_constant(&mut self, id: u32, value: f64) -> bool {
        self.functions.constant(id).is_some()
            && value.is_finite()
            && self.edit_function(id, |node| node.set_number("m_constant", value))
    }

    /// Replace a shared ChFunctionPoly's coefficients in ascending power
    /// order. Accepts `1..=64` finite entries. Checkpoints are read-only.
    pub fn set_polynomial(&mut self, id: u32, coefficients: &[f64]) -> bool {
        (1..=functions::MAX_COEFFICIENTS).contains(&coefficients.len())
            && self.edit_function(id, |node| {
                if node.string("_type")? != "ChFunctionPoly" {
                    return None;
                }
                node.set_archive_numbers("m_coeffs", coefficients)
            })
    }

    /// Set the signed rise of a shared Poly23, Poly345, Cycloidal or
    /// ConstAcc profile. Durations, transition times and aliases are retained.
    pub fn set_height(&mut self, id: u32, height: f64) -> bool {
        height.is_finite()
            && self.edit_function(id, |node| {
                let field = match node.string("_type")? {
                    "ChFunctionPoly23" => "m_ampl",
                    "ChFunctionPoly345" | "ChFunctionCycloidal" => "m_height",
                    "ChFunctionConstAcc" => "m_displacement",
                    _ => return None,
                };
                node.set_number(field, height)
            })
    }

    fn edit_function(&mut self, id: u32, edit: impl Fn(&mut Object) -> Option<()>) -> bool {
        // Only definitions store command data. Editing an alias would
        // duplicate an object and break shared identity on C++ reload.
        fn update(f: &mut Object, id: u32, edit: &impl Fn(&mut Object) -> Option<()>) -> bool {
            if f.id("_object_ID") == Some(id) {
                return edit(f).is_some();
            }
            ["m_first_fun", "m_second_fun"].into_iter().any(|key| {
                f.object_mut(key)
                    .is_some_and(|child| update(child, id, edit))
            })
        }
        if self.time != 0. {
            return false;
        }
        let mut updated = self.source.clone();
        let change = || {
            let links = updated
                .object_mut("sys")?
                .object_mut("assembly")?
                .objects_mut("links")?;
            for motor in links {
                let f = motor.object_mut("m_func")?;
                if update(f, id, &edit) {
                    return Self::read(updated, false);
                }
            }
            None
        };
        let Some(next) = change() else { return false };
        *self = next;
        true
    }
    /// Instantiate independent grounded rotors. Each step samples the
    /// command graph at the current time. Angle motor reactions also use
    /// the outgoing target after the clock advances.
    pub fn simulation(&self) -> Option<Simulation> {
        let sim = Simulation::new(
            self.bodies.clone(),
            self.gravity,
            &self.motors,
            self.functions.clone(),
            self.jacobi,
        )?;
        sim.at_time(self.time)?.with_archive(self.source.clone())
    }
}

// Chrono assigns six velocity variables per free body in assembly order.
// The 4 MiB document limit bounds the number of bodies well below u32::MAX / 6.
fn velocity_offset(body: &Body, next: &mut u32) -> u32 {
    if body.fixed {
        return 0;
    }
    let start = *next;
    *next += 6;
    start
}

// Start with the exact document used to instantiate this simulation. In
// particular a later edit to the original archive cannot change its commands.
fn checkpoint(
    source: &Object,
    bodies: &[Body],
    time: f64,
    dt: f64,
    steps: u32,
    angles: &[f64],
) -> Option<String> {
    let mut document = source.clone();
    let sys = document.object_mut("sys")?;
    let gravity = vector(sys.object("G_acc")?)?;
    sys.set_number("ch_time", time)?;
    sys.set_number("step", dt)?;
    sys.set_number("stepcount", f64::from(steps))?;
    let assembly = sys.object_mut("assembly")?;
    assembly.set_number("ChTime", time)?;
    let records = assembly.objects_mut("bodies")?;
    if records.len() != bodies.len() {
        return None;
    }
    let mut offset = 0;
    let mut indices = BTreeMap::new();
    for (index, (record, b)) in records.iter_mut().zip(bodies).enumerate() {
        indices.insert(record.id("_object_ID")?, index);
        body::save_motion(record, b, time, gravity, velocity_offset(b, &mut offset))?;
    }
    let links = assembly.objects_mut("links")?;
    if links.len() != angles.len() {
        return None;
    }
    for (link, &integral) in links.iter_mut().zip(angles) {
        // As in ChLinkMotorRotation::Update, take the phase from the
        // marker frames. The speed integral identifies the number of turns.
        // Writing the integral alone lets accumulated roundoff drive a
        // spurious constraint torque when C++ restarts the assembly.
        let [(_, a, _), (_, b, _)] = Motor::endpoints(link, &indices, bodies)?;
        let relative = b.rotation.conjugate() * a.rotation;
        let residual = relative * Quat::from_axis_angle(Vec3::Z, -integral);
        let angle = integral + 2. * residual.z.atan2(residual.w);
        link.set_number("ChTime", time)?;
        link.set_number("mrot", angle)?;
        if link.string("_type")? == "ChLinkMotorRotationSpeed" {
            link.set_number("rot_offset", angle)?;
        }
    }
    // Apply the same consistency and size checks as an imported checkpoint.
    // Decline an unsupported state without affecting the simulation.
    SystemArchive::read(document, true)?.to_json()
}
