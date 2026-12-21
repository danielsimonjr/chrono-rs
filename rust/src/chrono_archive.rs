// Copyright (c) 2014 projectchrono.org. BSD license, see LICENSE.
//! Initial ChSystemNSC JSON archives following demo_CH_archive.cpp.
//!
//! Read an assembly of stationary, collision-free rigid bodies and rotational
//! speed motors. Preserve object identities and shared functions on export.
//! A simulation is independent of the input archive. Writing the archive
//! again saves the initial conditions, including any function edits.

mod body;
mod functions;
mod simulation;

use self::{
    body::{body, frame, vector},
    functions::Functions,
    simulation::MotorSpec,
};
use crate::{
    math::{Frame, Vec3},
    physics::Body,
    vehicle_json::Object,
};
pub use simulation::Simulation;
use std::collections::{BTreeMap, BTreeSet};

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
        if o.contains("_object_ID") {
            let id = o.id("_object_ID")?;
            let class = o.string("_type")?;
            if !(1..=MAX_ID).contains(&id) || self.types.insert(id, class).is_some() {
                return None;
            }
            // Object keys are sorted. For operators the first operand is
            // visited before the second, matching ChFunctionOperator::ArchiveIn.
            if class.starts_with("ChFunction")
                && self.function_classes.insert(class)
                && !o.contains(&format!("_version_{class}"))
            {
                return None;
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
                let expected = u32::from(key == "_version_N6chrono26ChMatrix_dense_version_tagE");
                if o.id(key)? != expected || !self.versions.insert(key) {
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

    fn validate(root: &'a Object) -> Option<()> {
        let mut meta = Self::default();
        meta.visit(root)?;
        // VersionRead consumes the version field in the first record of
        // each class. Merely finding it elsewhere in the document would
        // produce JSON that ChArchiveInJSON cannot read.
        let sys = root.object("sys")?;
        let assembly = sys.object("assembly")?;
        let body = assembly.objects("bodies")?.first()?;
        let coordinates = body.object("m_csys")?;
        let variables = body.object("variables")?;
        let motor = assembly.objects("links")?.first()?;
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
        require(
            motor,
            &[
                "_version_ChLinkMotorRotationSpeed",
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
        for class in meta.function_classes {
            meta.versions.remove(format!("_version_{class}").as_str());
        }
        if !meta.versions.is_empty() {
            return None;
        }
        for (id, kind) in meta.references {
            if *meta.types.get(&id)? != kind {
                return None;
            }
        }
        Some(())
    }
}

fn fields(o: &Object, allowed: &[&str]) -> bool {
    o.keys()
        .all(|k| k.starts_with("_version_") || allowed.contains(&k))
}

fn initial_item(o: &Object) -> Option<()> {
    o.string("m_name")?;
    o.signed("m_tag")?;
    (o.number("ChTime")? == 0.
        && o.object("visual_model")?.id("_reference_ID")? == 0
        && o.empty_array("cameras"))
    .then_some(())
}

fn check_system(sys: &Object) -> Option<()> {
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
    ) || sys.number("ch_time")? != 0.
        || sys.number("step")? <= 0.
        || sys.id("stepcount")? != 0
        || sys.boolean("write_matrix")?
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
    let a = sys.object("assembly")?;
    initial_item(a)?;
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
    .then_some(())
}

struct Motor {
    id: u32,
    first: usize,
    second: usize,
    function: u32,
    frame: Frame,
}

impl Motor {
    fn read(
        o: &Object,
        indices: &BTreeMap<u32, usize>,
        bodies: &[Body],
        functions: &mut Functions,
    ) -> Option<Self> {
        initial_item(o)?;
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
        ) || o.string("_type")? != "ChLinkMotorRotationSpeed"
            || o.boolean("disabled")?
            || !o.boolean("valid")?
            || o.boolean("broken")?
            || o.number("mrot")? != 0.
            || o.number("rot_offset")? != 0.
            || !o.boolean("avoid_angle_drift")?
            || !["c_x", "c_y", "c_z", "c_rx", "c_ry", "c_rz"]
                .iter()
                .all(|k| o.boolean(k) == Some(true))
        {
            return None;
        }
        // ChLinkMate stores joint frames relative to each body. Only centered
        // rotors about local Z with coincident reference frames are supported.
        let endpoint = |body_key: &str, frame_key: &str| {
            let index = *indices.get(&o.object(body_key)?.id("_reference_ID")?)?;
            let record = o.object(frame_key)?;
            if !record.only_keys(&["m_csys"]) {
                return None;
            }
            let local = frame(record.object("m_csys")?)?;
            if local.position.norm() > 1e-12
                || (local.rotation.rotate(Vec3::Z) - Vec3::Z).norm() > 1e-12
            {
                return None;
            }
            Some((index, bodies[index].frame() * local))
        };
        let (first, a) = endpoint("m_body1", "m_frame1")?;
        let (second, b) = endpoint("m_body2", "m_frame2")?;
        if first == second
            || (a.position - b.position).norm() > 1e-12
            || (a.rotation.conjugate() * b.rotation).vector().norm() > 1e-12
        {
            return None;
        }
        Some(Self {
            id: o.id("_object_ID")?,
            first,
            second,
            frame: a,
            function: functions.read(o.object("m_func")?)?,
        })
    }
}

/// A validated initial assembly with the archive's original object IDs.
pub struct SystemArchive {
    source: Object,
    gravity: Vec3,
    bodies: Vec<Body>,
    ids: Vec<u32>,
    motors: Vec<Motor>,
    functions: Functions,
}

impl SystemArchive {
    /// Read the versioned JSON object named `sys`. Unsupported records,
    /// duplicate identities and unresolved references are errors.
    pub fn parse(text: &str) -> Option<Self> {
        if text.len() > MAX_BYTES {
            return None;
        }
        Self::read(Object::parse_archive(text)?)
    }

    fn read(source: Object) -> Option<Self> {
        if !source.only_keys(&["sys"]) {
            return None;
        }
        Metadata::validate(&source)?;
        let sys = source.object("sys")?;
        check_system(sys)?;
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
        for record in records {
            let id = record.id("_object_ID")?;
            indices.insert(id, bodies.len());
            ids.push(id);
            bodies.push(body(record)?);
        }
        let mut functions = Functions::default();
        let motors = links
            .iter()
            .map(|o| Motor::read(o, &indices, &bodies, &mut functions))
            .collect::<Option<Vec<_>>>()?;
        // Numeric tokens and escaped strings may expand during a rewrite.
        // Keep every accepted archive and every successful edit exportable.
        if source.to_archive()?.len() > MAX_BYTES {
            return None;
        }
        Some(Self {
            source,
            gravity,
            bodies,
            ids,
            motors,
            functions,
        })
    }

    /// Serialize the initial model for ChArchiveInJSON. Field order can change.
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
    /// Motor ID, first body ID, second body ID and speed function ID.
    pub fn motor_ids(&self, index: usize) -> Option<[u32; 4]> {
        let m = self.motors.get(index)?;
        Some([m.id, self.ids[m.first], self.ids[m.second], m.function])
    }
    /// Evaluate an archived time function by ID through the third derivative.
    pub fn sample(&self, id: u32, time: f64) -> Option<[f64; 4]> {
        self.functions.sample(id, time)
    }
    /// Change a constant motor command or operand and all references to it atomically.
    pub fn set_constant(&mut self, id: u32, value: f64) -> bool {
        // Visit the stored definitions only. Traversing references here could
        // apply the same edit repeatedly on a shared function graph.
        fn update(f: &mut Object, id: u32, value: f64) -> bool {
            if f.id("_object_ID") == Some(id) {
                return f.set_number("m_constant", value).is_some();
            }
            ["m_first_fun", "m_second_fun"].into_iter().any(|key| {
                f.object_mut(key)
                    .is_some_and(|child| update(child, id, value))
            })
        }

        if self.functions.constant(id).is_none() || !value.is_finite() {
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
                if update(f, id, value) {
                    return Self::read(updated);
                }
            }
            None
        };
        let Some(next) = change() else { return false };
        *self = next;
        true
    }
    /// Instantiate centered flywheels with constant speed drives. Time-varying
    /// commands can be sampled separately but need position drift correction.
    pub fn simulation(&self) -> Option<Simulation> {
        let specs = self
            .motors
            .iter()
            .map(|m| {
                Some(MotorSpec {
                    first: m.first,
                    second: m.second,
                    frame: m.frame,
                    speed: self.functions.constant(m.function)?,
                })
            })
            .collect::<Option<Vec<_>>>()?;
        Simulation::new(self.bodies.clone(), self.gravity, &specs)
    }
}
