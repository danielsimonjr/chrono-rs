// Copyright (c) 2014 projectchrono.org. BSD license, see LICENSE.
//! Chrono JSON archives of math values, commands and ChSystemNSC and ChSystemSMC motor assemblies.
//! See [MathArchive] for by-value data and [SequenceArchive] for shared motion laws.
//! [AdmmArchive], [ApgdArchive], [BbArchive], [ProjectedSweepArchive] and [LumpedArchive]
//! store solver settings separately from simulation state. See also the HHT timestepper archive.
//!
//! Read initial angle, speed or torque motor assemblies, including displaced
//! anchors and passive ChLinkMateGeneric and ChLinkRevolute hinges in grounded rotor trees. The marker
//! Z axes on each moving body must be parallel, but can be oblique to inertia axes.
//! ChLinkLockRevolute, ChLinkLockPrismatic and ChLinkLockSpherical accept
//! fixed body markers. Spherical joints impose no spin-axis restriction.
//! PSOR also permits free bodies, spring-only systems and ungrounded
//! spherical-joint trees. Other constraint trees require a fixed support.
//! PSOR assemblies with only spherical joints or no constraints accept
//! initial translation and spin. Fixed bodies must remain stationary.
//! ChForce records can apply off-center forces and torques with independently
//! modulated components, points and magnitudes in body or world axes.
//! Nonstiff ChLinkRSDA springs can act in parallel with a motor or passive
//! mate on the same axis. Each step must turn less than pi radians.
//! Nonstiff ChLinkTSDA links apply built-in axial loads at body-local points.
//! Their endpoints must remain distinct.
//! Both system types require collision-free body records. Smooth contact laws
//! can be extracted for a separate rigid-body system through [SystemArchive::smc].
//! Resume these assemblies from a completed step.
//! Object identities and shared command functions survive export. A simulation
//! is independent of the saved assembly. Use [SystemArchive::to_json] to
//! export that assembly or [Simulation::checkpoint_json] to save a new step.

mod admm;
mod anchor;
mod apgd;
mod auxref;
mod bb;
mod bezier;
mod body;
mod casting;
mod direct;
mod distance;
mod explicit;
mod factory;
mod force;
mod functions;
mod hht;
mod lock;
mod lumped;
mod marker;
mod math_archive;
mod sequence;
mod settings;
mod simulation;
mod smc;
mod spring;
mod stepper;
mod sweep;
mod tsda;
mod vi;

use self::{
    body::{body, frame, vector},
    functions::Functions,
};
use crate::{
    coupled::Spindle,
    math::{Frame, Quat, Vec3},
    physics::{Body, Smc},
    vehicle_json::Object,
};
pub use admm::AdmmArchive;
pub use apgd::ApgdArchive;
pub use bb::BbArchive;
pub use casting::CastingMap;
pub use distance::DistanceArchive;
pub use explicit::{ExplicitArchive, ProjectedExplicitArchive};
pub use factory::{
    archive_class, inspect_archive, ArchiveClass, ArchiveUse, ClassFactory, ClassRegistration,
    ARCHIVE_CLASSES, MAX_CLASSES,
};
pub use functions::{
    function_class, Family, FunctionArchiveOptions, FunctionClass, FunctionLaw, FunctionLibrary,
    PositionLaw, RotationLaw, ScalarLaw, SegmentLine, SharedLaw, FUNCTION_CLASSES, MAX_LAW_DEPTH,
    MAX_SAMPLES, MAX_SAMPLE_WORK, MAX_TABLE_VALUES, MAX_TABLE_WORK, MAX_WORK,
};
pub use hht::{HhtArchive, ImplicitArchive, NewmarkArchive};
pub use lumped::{LumpedArchive, LumpedPsorArchive};
pub use math_archive::{FrameArchive, FrameGroup, MathArchive, MathValue};
pub use sequence::SequenceArchive;
pub use settings::{SystemSettingsArchive, SystemSolver};
pub use simulation::{Simulation, TorqueMotorState};
pub use spring::SpringState;
use std::collections::{BTreeMap, BTreeSet};
pub use sweep::{ChronoPsorArchive, PJacobiArchive, ProjectedSweepArchive};
pub use tsda::LinearSpringState;

const MAX_BYTES: usize = 4 * 1024 * 1024;
const MAX_ID: u32 = i32::MAX as u32;

/// The ChBodyEasy classes, whose first record in an archive has the version of the class.
const EASY_BODIES: [&str; 8] = [
    "ChBodyEasyBox",
    "ChBodyEasyClusterOfSpheres",
    "ChBodyEasyConvexHull",
    "ChBodyEasyConvexHullAuxRef",
    "ChBodyEasyCylinder",
    "ChBodyEasyEllipsoid",
    "ChBodyEasyMesh",
    "ChBodyEasySphere",
];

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
        // ChBody archives markers before forces. The two lists may
        // reference the same motion functions.
        let body =
            o.string("_type").and_then(body::base_class).is_some() && o.contains("_object_ID");
        if body {
            for marker in o.objects("markers")? {
                self.visit(marker)?;
            }
        }
        // ChForce writes move_x before f_x. Walking sorted member names
        // would encounter class versions and pointer definitions too late.
        let force = o.string("_type") == Some("ChForce") && o.contains("_object_ID");
        if force {
            for key in force::LAWS {
                self.visit(o.object(key)?)?;
            }
        }
        for key in o.keys() {
            if (body && key == "markers") || (force && force::LAWS.contains(&key)) {
                continue;
            }
            if key.starts_with("_version_") {
                let version = o.id(key)?;
                // ChSystemNSC v0 omitted the minimum bounce speed.
                let valid = if key == "_version_ChSystemNSC" && version == 0 {
                    true
                } else if key.starts_with("_version_Ch") {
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
        let bodies = assembly.objects("bodies")?;
        let body = bodies.first()?;
        let coordinates = body.object("m_csys")?;
        let variables = body.object("variables")?;
        let links = assembly.objects("links")?;
        let mut require = |record: &Object, tags: &[&str]| {
            tags.iter()
                .all(|&tag| record.contains(tag) && meta.versions.remove(tag))
                .then_some(())
        };
        let version = if sys.contains("_version_ChSystemSMC") {
            "_version_ChSystemSMC"
        } else {
            "_version_ChSystemNSC"
        };
        // A second system version, if present, is rejected as unconsumed.
        require(sys, &[version, "_version_N6chrono8ChSystemE"])?;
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
        if let Some(aux) = bodies.iter().find(|o| body::auxiliary(o)) {
            require(aux, &["_version_ChBodyAuxRef"])?;
        }
        require(coordinates, &["_version_N6chrono10ChCoordsysIdEE"])?;
        // The mesh of a hull comes before its frames, so its first vertex has the version of the vectors.
        require(
            match body.object("m_mesh") {
                Some(mesh) => mesh.objects("m_vertices")?.first()?,
                None => coordinates.object("pos")?,
            },
            &["_version_N6chrono9ChVector3IdEE"],
        )?;
        for class in EASY_BODIES {
            if let Some(first) = bodies.iter().find(|o| o.string("_type") == Some(class)) {
                require(first, &[&format!("_version_{class}")])?;
            }
        }
        if let Some(mesh) = bodies.iter().find_map(|o| o.object("m_mesh")) {
            require(
                mesh,
                &[
                    "_version_ChTriangleMeshConnected",
                    "_version_N6chrono14ChTriangleMeshE",
                    "_version_N6chrono10ChGeometryE",
                ],
            )?;
        }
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
        // Rotation motors share the base classes, but Chrono writes
        // each concrete version at the first instance of that type.
        for class in [
            "ChLinkRSDA",
            "ChLinkRevolute",
            "ChLinkTSDA",
            "ChLinkMotorRotationSpeed",
            "ChLinkMotorRotationAngle",
            "ChLinkMotorRotationTorque",
        ] {
            if let Some(link) = links.iter().find(|o| o.string("_type") == Some(class)) {
                require(link, &[&format!("_version_{class}")])?;
            }
        }
        if let Some(first) = links.first() {
            require(
                first,
                &[
                    "_version_N6chrono6ChLinkE",
                    "_version_N6chrono10ChLinkBaseE",
                ],
            )?;
        }
        // Lock subclasses inherit ChLinkLock's archive implementation.
        // Only the base class, mask and row types write versions.
        if let Some(lock) = links.iter().find(|o| {
            matches!(
                o.string("_type"),
                Some("ChLinkLockRevolute" | "ChLinkLockPrismatic" | "ChLinkLockSpherical")
            )
        }) {
            require(
                lock,
                &["_version_ChLinkLock", "_version_N6chrono13ChLinkMarkersE"],
            )?;
            let mask = lock.object("mask")?;
            require(mask, &["_version_ChLinkMaskLF", "_version_ChLinkMask"])?;
            require(
                mask.objects("constraints")?.first()?,
                &[
                    "_version_ChConstraintTwoBodies",
                    "_version_N6chrono15ChConstraintTwoE",
                    "_version_N6chrono12ChConstraintE",
                ],
            )?;
        }
        if let Some(mate) = links.iter().find(|o| {
            !is_load_link(o)
                && !matches!(
                    o.string("_type"),
                    Some(
                        "ChLinkRevolute"
                            | "ChLinkLockRevolute"
                            | "ChLinkLockPrismatic"
                            | "ChLinkLockSpherical"
                    )
                )
        }) {
            require(mate, &["_version_ChLinkMateGeneric", "_version_ChLinkMate"])?;
        }
        if let Some(marker) = bodies.iter().find_map(|b| b.objects("markers")?.first()) {
            require(marker, &["_version_ChMarker"])?;
        }
        if let Some(force) = bodies.iter().find_map(|b| b.objects("forces")?.first()) {
            require(force, &["_version_ChForce"])?;
        }
        let law = bodies.iter().find_map(|b| {
            if let Some(marker) = b.objects("markers")?.first() {
                marker.object("m_motion_X")
            } else {
                b.objects("forces")?.first()?.object("move_x")
            }
        });
        if let Some(first) = law {
            require(first, &["_version_N6chrono10ChFunctionE"])?;
        }
        if let Some(motor) = links.iter().find(|o| o.contains("m_func")) {
            require(
                motor,
                &[
                    "_version_N6chrono19ChLinkMotorRotationE",
                    "_version_N6chrono11ChLinkMotorE",
                ],
            )?;
            if law.is_none() {
                require(motor.object("m_func")?, &["_version_N6chrono10ChFunctionE"])?;
            }
        }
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

fn is_load_link(o: &Object) -> bool {
    matches!(o.string("_type"), Some("ChLinkRSDA" | "ChLinkTSDA"))
}

fn check_item(o: &Object, time: f64) -> Option<()> {
    o.string("m_name")?;
    o.signed("m_tag")?;
    (o.number("ChTime")? == time
        && o.object("visual_model")?.id("_reference_ID")? == 0
        && o.empty_array("cameras"))
    .then_some(())
}

fn check_system(sys: &Object, checkpoint: bool) -> Option<(f64, Option<Smc>)> {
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
    let smooth = sys.contains("_version_ChSystemSMC");
    let settings = if smooth { Some(smc::read(sys)?) } else { None };
    // SystemArchive accepts contact-free assemblies. Preserve this setting
    // on export and restart even though no contact consumes it here.
    let has_bounce_speed = !smooth && sys.id("_version_ChSystemNSC")? == 1;
    if has_bounce_speed {
        let speed = sys.number("min_bounce_speed")?;
        if !speed.is_finite() || speed < 0. {
            return None;
        }
    }
    let common = [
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
    ];
    if !sys.keys().all(|k| {
        k.starts_with("_version_")
            || common.contains(&k)
            || (smooth && smc::FIELDS.contains(&k))
            || (has_bounce_speed && k == "min_bounce_speed")
    }) || sys.boolean("write_matrix")?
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
    .then_some((time, settings))
}

/// Units of a motor's command function, independent of its function class.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum MotorKind {
    /// Relative angular velocity in radians per second.
    Speed,
    /// Relative angle in radians, before adding the archived offset.
    Angle,
    /// Applied torque on body 1 about marker 2's Z axis, in N m.
    Torque,
}

#[derive(Clone, Copy, Debug)]
struct AngleMotor {
    first: usize,
    second: usize,
    markers: [Quat; 2],
    offset: f64,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum Formulation {
    Mate,
    Revolute,
    Lock([u32; 2]),
    Prismatic([u32; 2]),
    Spherical([u32; 2]),
}

#[derive(Clone, Copy, Debug)]
struct Link {
    formulation: Formulation,
    local: [Frame; 2],
    id: u32,
    first: usize,
    second: usize,
    // Absent on a passive five-row revolute mate.
    function: Option<u32>,
    frame: Frame,
    angle: Option<AngleMotor>,
    torque_drive: bool,
    /// Rows that ChLinkMotorRotation::SetSpindleConstraint leaves on a motor. Every other link keeps the default.
    spindle: Spindle,
}

impl Link {
    /// Active rows x, y, z, rx, ry, rz in the axes of marker 2.
    fn mask(&self) -> [bool; 6] {
        if self.spherical() {
            [true, true, true, false, false, false]
        } else if self.slider() {
            [true, true, false, true, true, true]
        } else {
            let mut mask = self.spindle.mask();
            mask[5] = self.shadowed();
            mask
        }
    }

    /// Whether the motor row rz holds a shadow frame that turns by the commanded angle.
    fn shadowed(&self) -> bool {
        self.function.is_some() && !self.torque_drive
    }

    /// Whether the two markers can tilt against each other although the link is not a ball.
    fn tilting(&self) -> bool {
        self.spindle == Spindle::Free
    }

    /// The angle about Z, nearest to `angle`, that leaves no residual in the motor row of the relative rotation `q`.
    fn twist(q: Quat, angle: f64) -> f64 {
        let residual = q * Quat::from_axis_angle(Vec3::Z, -angle);
        angle + 2. * residual.z.atan2(residual.w)
    }

    /// The rotation of marker 1 in the axes of marker 2.
    fn relative(&self, bodies: &[Body]) -> Quat {
        (bodies[self.second].orientation * self.local[1].rotation).conjugate()
            * (bodies[self.first].orientation * self.local[0].rotation)
    }

    // Retain the original centering tolerance for checkpoint compatibility.
    fn slider(&self) -> bool {
        matches!(self.formulation, Formulation::Prismatic(_))
    }

    fn spherical(&self) -> bool {
        matches!(self.formulation, Formulation::Spherical(_))
    }

    fn slots(links: &[Self]) -> [Vec<usize>; 4] {
        let mut slots = std::array::from_fn(|_| Vec::new());
        for (i, link) in links.iter().enumerate() {
            let kind = if link.function.is_some() {
                0
            } else if link.spherical() {
                3
            } else if link.slider() {
                2
            } else {
                1
            };
            slots[kind].push(i);
        }
        slots
    }

    fn displaced(markers: &[Frame; 2]) -> bool {
        markers.iter().any(|f| f.position.norm() > 1e-12)
    }

    fn endpoints(
        o: &Object,
        indices: &BTreeMap<u32, usize>,
        bodies: &[Body],
    ) -> Option<[(usize, Frame, Frame); 2]> {
        // ChLinkMate stores the local joint frames. The marker's Z axis
        // need not be a principal inertia axis of either endpoint.
        let endpoint = |body_key: &str, frame_key: &str| {
            let index = *indices.get(&o.object(body_key)?.id("_reference_ID")?)?;
            let record = o.object(frame_key)?;
            if !record.only_keys(&["m_csys"]) {
                return None;
            }
            let local = frame(record.object("m_csys")?)?;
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
        markers: &[marker::Marker],
        time: f64,
    ) -> Option<Self> {
        check_item(o, time)?;
        if matches!(
            o.string("_type")?,
            "ChLinkLockRevolute" | "ChLinkLockPrismatic" | "ChLinkLockSpherical"
        ) {
            return lock::read(o, indices, markers, functions, time);
        }
        let direct = o.string("_type")? == "ChLinkRevolute";
        let hinge = direct || o.string("_type")? == "ChLinkMateGeneric";
        let torque_drive = o.string("_type")? == "ChLinkMotorRotationTorque";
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
        {
            return None;
        }
        let mask = ["c_x", "c_y", "c_z", "c_rx", "c_ry"];
        if direct {
            // ChLinkRevolute has no configurable constraint mask.
            if o.contains("c_rz") || mask.iter().any(|k| o.contains(k)) {
                return None;
            }
        } else if o.boolean("c_rz")? == (hinge || torque_drive) {
            return None;
        }
        let spindle = if direct {
            Spindle::Revolute
        } else {
            let rows = mask
                .iter()
                .map(|k| o.boolean(k))
                .collect::<Option<Vec<_>>>()?;
            let spindle = Spindle::ALL
                .into_iter()
                .find(|s| s.mask()[..5] == rows[..])?;
            if hinge && spindle != Spindle::Revolute {
                return None;
            }
            spindle
        };
        let [(first, a, local_a), (second, b, local_b)] = Self::endpoints(o, indices, bodies)?;
        // Only the constrained components of the gap must vanish.
        let gap = b.rotation.conjugate().rotate(a.position - b.position);
        let rows = spindle.mask();
        let held = |value: f64, row: usize| if rows[row] { value } else { 0. };
        let gap = Vec3::new(held(gap.x, 0), held(gap.y, 1), held(gap.z, 2));
        if first == second
            || ((time == 0. || !Self::displaced(&[local_a, local_b])) && gap.norm() > 1e-12)
        {
            return None;
        }
        let relative = b.rotation.conjugate() * a.rotation;
        if hinge {
            // Only the axial DOF may be free. Neither the initial twist nor
            // that at a checkpoint is prescribed by a passive attachment.
            if ["m_func", "mrot", "rot_offset", "avoid_angle_drift"]
                .iter()
                .any(|key| o.contains(key))
                || crate::math::hypot(relative.x, relative.y) > 1e-12
            {
                return None;
            }
            return Some(Self {
                formulation: if direct {
                    Formulation::Revolute
                } else {
                    Formulation::Mate
                },
                id: o.id("_object_ID")?,
                first,
                second,
                frame: a,
                local: [local_a, local_b],
                function: None,
                angle: None,
                torque_drive: false,
                spindle,
            });
        }
        let tilting = spindle == Spindle::Free;
        let angle = o.number("mrot")?;
        let offset = if torque_drive {
            0.
        } else {
            o.number("rot_offset")?
        };
        if !angle.is_finite() || (time == 0. && angle != 0.) || !offset.is_finite() {
            return None;
        }
        let angle_motor = match o.string("_type")? {
            "ChLinkMotorRotationSpeed" => {
                // The angle of tilted markers is not the twist that the row holds, see [Self::twist].
                let held = if tilting && time != 0. {
                    Self::twist(relative, angle)
                } else {
                    angle
                };
                let error = if tilting {
                    1e-12 * held.abs().max(1.)
                } else {
                    0.
                };
                if (offset != 0. && (offset - held).abs() > error)
                    || !o.boolean("avoid_angle_drift")?
                {
                    return None;
                }
                None
            }
            "ChLinkMotorRotationTorque"
                if !o.contains("rot_offset") && !o.contains("avoid_angle_drift") =>
            {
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
        let residual = relative * Quat::from_axis_angle(Vec3::Z, -angle);
        let error = if tilting && time != 0. {
            0.
        } else if tilting {
            residual.z.abs()
        } else {
            residual.vector().norm()
        };
        if residual.w < 0. || error > 1e-12 {
            return None;
        }
        Some(Self {
            formulation: Formulation::Mate,
            id: o.id("_object_ID")?,
            first,
            second,
            frame: a,
            local: [local_a, local_b],
            function: Some(functions.read(o.object("m_func")?)?),
            angle: angle_motor,
            torque_drive,
            spindle,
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
    auxiliary: BTreeMap<usize, auxref::CachedAcceleration>,
    markers: Vec<marker::Marker>,
    ids: Vec<u32>,
    links: Vec<Link>,
    motor_slots: Vec<usize>,
    hinge_slots: Vec<usize>,
    slider_slots: Vec<usize>,
    spherical_slots: Vec<usize>,
    functions: Functions,
    loads: force::Loads,
    smc: Option<Smc>,
    solver: SystemSolver,
}

impl SystemArchive {
    /// Read an initial JSON object named `sys`. Unsupported records,
    /// duplicate identities and unresolved references are errors.
    /// PSOR accepts at most 100,000 link sweeps per step, with the saved
    /// omega, sharpness, tolerance and warm-start choice. The archive stores
    /// no multipliers, so the first sweep after loading starts cold.
    /// PJacobi allows only
    /// centered speed motors with up to 100,000 motor sweeps per step.
    /// BB and APGD accept up to 128 links and 10,000 link
    /// iterations per step. BB's maximum Armijo window is 1,000. ADMM
    /// accepts up to 16 links, 10,000 iterations and a budget of 40,000
    /// for iterations times link count squared (dense Schur complement).
    pub fn parse(text: &str) -> Option<Self> {
        if text.len() > MAX_BYTES {
            return None;
        }
        Self::read(Object::parse_archive(text)?, false)
    }

    /// Resume a supported assembly from a completed dynamics step.
    /// Recover each speed motor's missing drift angle from its signed
    /// rotation. Angle motors retain their original command offset.
    /// A checkpoint cannot be edited. Reactions start at zero until a step
    /// computes them from the restored velocities. Warm multipliers
    /// are absent from Chrono JSON, so they reset to zero on every reload.
    pub fn from_checkpoint(text: &str) -> Option<Self> {
        if text.len() > MAX_BYTES {
            return None;
        }
        Self::read(Object::parse_archive(text)?, true)
    }

    fn read(source: Object, checkpoint: bool) -> Option<Self> {
        let solver = SystemSolver::nested(source.object("sys")?.object("solver")?)?;
        let model = Self::read_model(source, checkpoint, solver)?;
        // A global solve couples work budgets even for independent rotors.
        // ADMM also constructs a dense block with six rows per motor.
        let count = model.links.len();
        let supported = match solver {
            SystemSolver::Psor(s) => {
                !s.verbose && s.solver.max_iterations.checked_mul(count.max(1))? <= 100_000
            }
            SystemSolver::PJacobi(s) => {
                s.solver.tolerance == 0.
                    && s.solver.max_iterations.checked_mul(count)? <= 100_000
                    && model.links.iter().all(|m| {
                        m.function.is_some()
                            && m.angle.is_none()
                            && !m.torque_drive
                            && !Link::displaced(&m.local)
                    })
            }
            SystemSolver::Admm(s) => {
                count <= 16
                    && s.max_iterations <= 10_000
                    && count * count * s.max_iterations <= 40_000
            }
            SystemSolver::Bb(s) => {
                count <= 128
                    && s.solver.max_iterations.checked_mul(count)? <= 10_000
                    && s.armijo_window <= 1_000
            }
            SystemSolver::Apgd(s) => {
                count <= 128 && s.solver.max_iterations.checked_mul(count)? <= 10_000
            }
        };
        supported.then_some(model)
    }

    fn read_model(mut source: Object, checkpoint: bool, solver: SystemSolver) -> Option<Self> {
        if !source.only_keys(&["sys"]) {
            return None;
        }
        Metadata::validate(&source)?;
        let sys = source.object("sys")?;
        let (time, smc) = check_system(sys, checkpoint)?;
        let gravity = vector(sys.object("G_acc")?)?;
        let assembly = sys.object("assembly")?;
        let records = assembly.objects("bodies")?;
        let link_records = assembly.objects("links")?;
        let links: Vec<_> = link_records.iter().filter(|o| !is_load_link(o)).collect();
        if links.len() >= records.len() {
            return None;
        }
        let mut indices = BTreeMap::new();
        let mut ids = Vec::new();
        let mut bodies = Vec::new();
        let mut auxiliary = BTreeMap::new();
        let mut offset = 0;
        for record in records {
            let id = record.id("_object_ID")?;
            indices.insert(id, bodies.len());
            ids.push(id);
            let mut body = body(record, time)?;
            if body::auxiliary(record) {
                auxiliary.insert(
                    bodies.len(),
                    auxref::CachedAcceleration::read(record, &mut body, time)?,
                );
            }
            if checkpoint
                && record.object("variables")?.id("offset")? != velocity_offset(&body, &mut offset)
            {
                return None;
            }
            bodies.push(body);
        }
        let free = bodies.iter().filter(|b| !b.fixed).count();
        if free == 0 || (links.len() < free && !matches!(solver, SystemSolver::Psor(_))) {
            return None;
        }
        let mut functions = Functions::default();
        let mut loads = force::Loads::default();
        let mut markers = Vec::new();
        for (i, record) in records.iter().enumerate() {
            for item in record.objects("markers")? {
                markers.push(marker::Marker::read(
                    item,
                    record,
                    i,
                    &bodies[i],
                    time,
                    &mut functions,
                )?);
            }
            loads.read_body(i, record, time, &mut functions)?;
        }
        let applied = loads.evaluate(&bodies, &functions, time)?;
        for ((record, body), state) in records.iter().zip(&bodies).zip(&applied) {
            state.validate(record, time, gravity * body.mass())?;
        }
        let links = links
            .iter()
            .map(|o| Link::read(o, &indices, &bodies, &mut functions, &markers, time))
            .collect::<Option<Vec<_>>>()?;
        if !checkpoint
            && bodies
                .iter()
                .any(|b| b.velocity != Vec3::ZERO || b.angular_velocity != Vec3::ZERO)
            && (!matches!(solver, SystemSolver::Psor(_)) || links.iter().any(|l| !l.spherical()))
        {
            return None;
        }
        loads.springs = spring::Spring::read_all(link_records, &indices, &links, &bodies, time)?;
        loads.linear_springs = link_records
            .iter()
            .filter(|o| o.string("_type") == Some("ChLinkTSDA"))
            .map(|o| tsda::LinearSpring::read(o, &indices, &bodies, time))
            .collect::<Option<_>>()?;
        // Torque getters evaluate the current command even before a step.
        let torque_ids: Vec<_> = links
            .iter()
            .filter(|m| m.torque_drive)
            .filter_map(|m| m.function)
            .collect();
        functions.commands(&torque_ids, time)?;
        // Each free body has one fixed spin direction. Different trees
        // may share a fixed support without sharing an axis. A free spindle
        // lets its bodies tumble, so they can carry only balls besides it.
        let mut axes: Vec<Option<Vec3>> = vec![None; bodies.len()];
        let mut tumbling = vec![false; bodies.len()];
        for link in links.iter().filter(|l| l.tilting()) {
            for id in [link.first, link.second] {
                if !bodies[id].fixed && std::mem::replace(&mut tumbling[id], true) {
                    return None;
                }
            }
        }
        for link in links.iter().filter(|l| !l.spherical() && !l.tilting()) {
            if tumbling[link.first] || tumbling[link.second] {
                return None;
            }
            for (id, marker) in [link.first, link.second].into_iter().zip(link.local) {
                if bodies[id].fixed {
                    continue;
                }
                let axis = marker.rotation.rotate(Vec3::Z);
                let reference = axes[id].get_or_insert(axis);
                if reference.cross(axis).norm() > 1e-12 {
                    return None;
                }
            }
        }
        if checkpoint {
            Simulation::check_rotors(&bodies, &links)?;
            Simulation::check_spins(
                &bodies,
                &links,
                &functions,
                time,
                sys.number("step")?,
                sys.number("max_penetration_recovery_speed")?,
            )?;
            // Speed motors initialize aux_dt to zero on load. Rebase
            // that offset once, keeping the command offset of angle motors.
            let records = source
                .object_mut("sys")?
                .object_mut("assembly")?
                .objects_mut("links")?;
            for (link, motor) in records.iter_mut().filter(|o| !is_load_link(o)).zip(&links) {
                if motor.shadowed() && motor.angle.is_none() {
                    let angle = link.number("mrot")?;
                    let offset = if motor.tilting() {
                        Link::twist(motor.relative(&bodies), angle)
                    } else {
                        angle
                    };
                    link.set_number("rot_offset", offset)?;
                }
            }
        }
        // Numeric tokens and escaped strings may expand during a rewrite.
        // Keep every accepted archive and every successful edit exportable.
        if source.to_archive()?.len() > MAX_BYTES {
            return None;
        }
        let [motor_slots, hinge_slots, slider_slots, spherical_slots] = Link::slots(&links);
        Some(Self {
            source,
            time,
            gravity,
            bodies,
            auxiliary,
            markers,
            ids,
            links,
            motor_slots,
            hinge_slots,
            slider_slots,
            spherical_slots,
            functions,
            loads,
            smc,
            solver,
        })
    }

    /// Serialize the saved assembly for ChArchiveInJSON. Field order can change.
    pub fn to_json(&self) -> Option<String> {
        let json = self.source.to_archive()?;
        (json.len() <= MAX_BYTES).then_some(json)
    }
    /// Return the effective ChSystemSMC law, or None for ChSystemNSC.
    /// MultiStep currently evaluates as OneStep in Chrono. The original
    /// tangential model name survives export and checkpoint continuation.
    pub fn smc(&self) -> Option<Smc> {
        self.smc
    }

    pub fn body_ids(&self) -> &[u32] {
        &self.ids
    }

    /// The registered class of each body, as `ChBody` or `ChBodyEasySphere`.
    pub fn body_classes(&self) -> impl Iterator<Item = &str> {
        let assembly = self.source.object("sys").and_then(|o| o.object("assembly"));
        let records = assembly.and_then(|o| o.objects("bodies"));
        records
            .into_iter()
            .flatten()
            .filter_map(|o| o.string("_type"))
    }
    pub fn motor_count(&self) -> usize {
        self.motor_slots.len()
    }
    /// Return the command type in motor order, skipping passive mates.
    pub fn motor_kind(&self, index: usize) -> Option<MotorKind> {
        let link = self.links.get(*self.motor_slots.get(index)?)?;
        Some(if link.angle.is_some() {
            MotorKind::Angle
        } else if link.torque_drive {
            MotorKind::Torque
        } else {
            MotorKind::Speed
        })
    }
    /// Motor ID, first body ID, second body ID and command function ID.
    pub fn motor_ids(&self, index: usize) -> Option<[u32; 4]> {
        let m = self.links.get(*self.motor_slots.get(index)?)?;
        Some([m.id, self.ids[m.first], self.ids[m.second], m.function?])
    }
    /// Number of ChLinkLockPrismatic guides, indexed in archive order.
    pub fn slider_count(&self) -> usize {
        self.slider_slots.len()
    }

    /// Slider, first body and second body archive IDs.
    pub fn slider_ids(&self, index: usize) -> Option<[u32; 3]> {
        let s = self.links.get(*self.slider_slots.get(index)?)?;
        Some([s.id, self.ids[s.first], self.ids[s.second]])
    }

    /// First and second marker archive IDs, in slider endpoint order.
    pub fn slider_marker_ids(&self, index: usize) -> Option<[u32; 2]> {
        match self.links.get(*self.slider_slots.get(index)?)?.formulation {
            Formulation::Prismatic(ids) => Some(ids),
            _ => None,
        }
    }

    /// Number of ChLinkLockSpherical joints, indexed in archive order.
    pub fn spherical_count(&self) -> usize {
        self.spherical_slots.len()
    }

    /// Spherical joint, first body and second body archive IDs.
    pub fn spherical_ids(&self, index: usize) -> Option<[u32; 3]> {
        let s = self.links.get(*self.spherical_slots.get(index)?)?;
        Some([s.id, self.ids[s.first], self.ids[s.second]])
    }

    /// First and second marker archive IDs, in joint endpoint order.
    pub fn spherical_marker_ids(&self, index: usize) -> Option<[u32; 2]> {
        match self
            .links
            .get(*self.spherical_slots.get(index)?)?
            .formulation
        {
            Formulation::Spherical(ids) => Some(ids),
            _ => None,
        }
    }

    /// Number of passive hinges, excluding all motors.
    pub fn hinge_count(&self) -> usize {
        self.hinge_slots.len()
    }
    /// Hinge ID and the two body IDs in archive endpoint order.
    pub fn hinge_ids(&self, index: usize) -> Option<[u32; 3]> {
        let h = self.links.get(*self.hinge_slots.get(index)?)?;
        Some([h.id, self.ids[h.first], self.ids[h.second]])
    }
    /// Body-owned marker IDs used by ChLinkLockRevolute, in hinge endpoint
    /// order. Mate and direct hinges have embedded frames and return None.
    pub fn hinge_marker_ids(&self, index: usize) -> Option<[u32; 2]> {
        match self.links.get(*self.hinge_slots.get(index)?)?.formulation {
            Formulation::Lock(ids) => Some(ids),
            _ => None,
        }
    }

    /// Number of nonstiff rotational spring-damper-actuators in link order.
    pub fn spring_count(&self) -> usize {
        self.loads.springs.len()
    }

    /// Spring link ID followed by its two body IDs, in attachment order.
    pub fn spring_ids(&self, index: usize) -> Option<[u32; 3]> {
        let spring = self.loads.springs.get(index)?;
        Some([
            spring.id,
            self.ids[spring.ends[0]],
            self.ids[spring.ends[1]],
        ])
    }

    /// Number of nonstiff translational spring-damper-actuators in link order.
    pub fn linear_spring_count(&self) -> usize {
        self.loads.linear_springs.len()
    }

    /// ChLinkTSDA ID followed by its two body IDs, in attachment order.
    pub fn linear_spring_ids(&self, index: usize) -> Option<[u32; 3]> {
        let spring = self.loads.linear_springs.get(index)?;
        Some([
            spring.id,
            self.ids[spring.ends[0]],
            self.ids[spring.ends[1]],
        ])
    }

    /// Body-owned ChMarker objects, in body order followed by marker order.
    pub fn marker_count(&self) -> usize {
        self.markers.len()
    }

    /// Marker and owning body archive object IDs, respectively.
    pub fn marker_ids(&self, index: usize) -> Option<[u32; 2]> {
        let marker = self.markers.get(index)?;
        Some([marker.id, self.ids[marker.body]])
    }

    fn item_slot(&self, id: u32) -> Option<(&'static str, usize)> {
        if let Some(i) = self.ids.iter().position(|&n| n == id) {
            return Some(("bodies", i));
        }
        let links = self
            .source
            .object("sys")?
            .object("assembly")?
            .objects("links")?;
        Some((
            "links",
            links.iter().position(|o| o.id("_object_ID") == Some(id))?,
        ))
    }

    /// Read ArchiveContainerName and GetTag by body or link archive ID.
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

    /// Set the signed user tag of a body or link without changing its name,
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
                let Some(f) = motor.object_mut("m_func") else {
                    continue;
                };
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
    /// Instantiate the saved assembly. Each step samples the
    /// command graph at the current time. Angle motor reactions also use
    /// the outgoing target after the clock advances.
    pub fn simulation(&self) -> Option<Simulation> {
        let mut sim = Simulation::new(
            self.bodies.clone(),
            self.gravity,
            &self.links,
            self.functions.clone(),
            self.loads.clone(),
            self.solver,
        )?;
        sim.auxiliary = self.auxiliary.clone();
        sim.markers = self.markers.clone();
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
    simulation: &Simulation,
    time: f64,
    dt: f64,
    steps: u32,
    angles: &[f64],
    loads: (&[force::Applied], &force::Loads),
) -> Option<String> {
    let bodies = simulation.bodies();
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
    let mut markers = simulation.markers.iter();
    for (index, (record, b)) in records.iter_mut().zip(bodies).enumerate() {
        indices.insert(record.id("_object_ID")?, index);
        body::save_motion(
            record,
            b,
            time,
            gravity,
            velocity_offset(b, &mut offset),
            loads.0.get(index)?,
        )?;
        for marker in record.objects_mut("markers")? {
            markers.next()?.save(marker, time)?;
        }
        if let Some(cache) = simulation.auxiliary.get(&index) {
            cache.save(record, b)?;
        }
    }
    let links = assembly.objects_mut("links")?;
    if links.iter().filter(|l| l.contains("m_func")).count() != angles.len() {
        return None;
    }
    let mut angles = angles.iter();
    let mut springs = loads.1.springs.iter();
    let mut linear_springs = loads.1.linear_springs.iter();
    for link in links.iter_mut() {
        if spring::is_spring(link) {
            springs.next()?.save(link)?;
        } else if link.string("_type") == Some("ChLinkTSDA") {
            linear_springs.next()?.save(link, bodies)?;
        }
        if !link.contains("m_func") {
            link.set_number("ChTime", time)?;
            continue;
        }
        let integral = *angles.next()?;
        // As in ChLinkMotorRotation::Update, take the phase from the
        // marker frames. The speed integral identifies the number of turns.
        // Writing the integral alone lets accumulated roundoff drive a
        // spurious constraint torque when C++ restarts the assembly.
        let [(_, a, _), (_, b, _)] = Link::endpoints(link, &indices, bodies)?;
        let relative = b.rotation.conjugate() * a.rotation;
        let twist = Link::twist(relative, integral);
        // Only a free spindle leaves both tilt rows open. Its archived angle
        // is the Z component of the rotation vector, tracked by the solver.
        let tilting = !link.boolean("c_rx")? && !link.boolean("c_ry")?;
        link.set_number("ChTime", time)?;
        link.set_number("mrot", if tilting { integral } else { twist })?;
        if link.string("_type")? == "ChLinkMotorRotationSpeed" {
            link.set_number("rot_offset", twist)?;
        }
    }
    // Apply the same consistency and size checks as an imported checkpoint.
    // Decline an unsupported state without affecting the simulation.
    SystemArchive::read(document, true)?.to_json()
}
