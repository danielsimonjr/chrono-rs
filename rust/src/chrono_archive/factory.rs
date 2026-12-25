// Copyright (c) 2014 projectchrono.org. BSD license, see LICENSE.
//! Immutable subset of ChClassFactory used by the JSON readers. These are
//! Chrono tags, independent of compiler-specific RTTI names and Rust TypeId.
use super::{sequence, Metadata, Object, MAX_BYTES};

/// C++ registration traits, including those of abstract base classes.
/// A registration does not imply the class can be loaded as a root document.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct ArchiveClass {
    pub name: &'static str,
    pub version: u32,
    pub polymorphic: bool,
    pub default_constructible: bool,
    pub is_abstract: bool,
    pub archive_in_constructor: bool,
    pub archive_in: bool,
    pub archive_out_constructor: bool,
    pub archive_out: bool,
    pub get_tag: bool,
    pub set_tag: bool,
    pub archive_container_name: bool,
}

impl ArchiveClass {
    const fn new(name: &'static str) -> Self {
        Self {
            name,
            version: 0,
            polymorphic: true,
            default_constructible: true,
            is_abstract: false,
            archive_in_constructor: false,
            archive_in: true,
            archive_out_constructor: false,
            archive_out: true,
            get_tag: false,
            set_tag: false,
            archive_container_name: false,
        }
    }

    const fn tagged(name: &'static str) -> Self {
        Self {
            get_tag: true,
            set_tag: true,
            archive_container_name: true,
            ..Self::new(name)
        }
    }

    // The ChBodyEasy classes have both archive constructors instead of a public default constructor.
    const fn easy(name: &'static str) -> Self {
        Self {
            default_constructible: false,
            archive_in_constructor: true,
            archive_out_constructor: true,
            ..Self::tagged(name)
        }
    }

    // These classes serialize only base class versions.
    pub(super) fn writes_version(&self) -> bool {
        !matches!(
            self.name,
            "ChFunctionCycloidal"
                | "ChLinkLockPrismatic"
                | "ChLinkLockRevolute"
                | "ChLinkLockSpherical"
                | "ChSolverAPGD"
                | "ChSolverPJacobi"
                | "ChSolverPSOR"
        )
    }
}

/// Sorted, case-sensitive tags present in supported Chrono JSON archives.
pub const ARCHIVE_CLASSES: &[ArchiveClass] = &[
    ArchiveClass::tagged("ChAssembly"),
    ArchiveClass::tagged("ChBody"),
    ArchiveClass::tagged("ChBodyAuxRef"),
    ArchiveClass::easy("ChBodyEasyBox"),
    ArchiveClass::easy("ChBodyEasyClusterOfSpheres"),
    ArchiveClass::easy("ChBodyEasyConvexHull"),
    ArchiveClass::easy("ChBodyEasyConvexHullAuxRef"),
    ArchiveClass::easy("ChBodyEasyCylinder"),
    ArchiveClass::easy("ChBodyEasyEllipsoid"),
    ArchiveClass::easy("ChBodyEasyMesh"),
    ArchiveClass::easy("ChBodyEasySphere"),
    ArchiveClass::new("ChConstraintTwoBodies"),
    ArchiveClass::tagged("ChForce"),
    ArchiveClass::new("ChFunctionConst"),
    ArchiveClass::new("ChFunctionConstAcc"),
    ArchiveClass::new("ChFunctionCycloidal"),
    ArchiveClass::new("ChFunctionFillet3"),
    ArchiveClass::new("ChFunctionOperator"),
    ArchiveClass::new("ChFunctionPoly"),
    ArchiveClass::new("ChFunctionPoly23"),
    ArchiveClass::new("ChFunctionPoly345"),
    ArchiveClass::new("ChFunctionPositionXYZFunctions"),
    ArchiveClass::new("ChFunctionRamp"),
    ArchiveClass::new("ChFunctionRotationAxis"),
    ArchiveClass::new("ChFunctionSequence"),
    ArchiveClass::new("ChFunctionSine"),
    ArchiveClass::tagged("ChLinkLock"),
    ArchiveClass::tagged("ChLinkLockPrismatic"),
    ArchiveClass::tagged("ChLinkLockRevolute"),
    ArchiveClass::tagged("ChLinkLockSpherical"),
    ArchiveClass::new("ChLinkMask"),
    ArchiveClass::new("ChLinkMaskLF"),
    ArchiveClass {
        is_abstract: true,
        default_constructible: false,
        ..ArchiveClass::tagged("ChLinkMate")
    },
    ArchiveClass::tagged("ChLinkMateGeneric"),
    ArchiveClass::tagged("ChLinkMotorRotationAngle"),
    ArchiveClass::tagged("ChLinkMotorRotationSpeed"),
    ArchiveClass::tagged("ChLinkMotorRotationTorque"),
    ArchiveClass::tagged("ChLinkRSDA"),
    ArchiveClass::tagged("ChLinkRevolute"),
    ArchiveClass::tagged("ChLinkTSDA"),
    ArchiveClass::tagged("ChMarker"),
    ArchiveClass::tagged("ChPhysicsItem"),
    ArchiveClass::new("ChSolverADMM"),
    ArchiveClass::new("ChSolverAPGD"),
    ArchiveClass::new("ChSolverBB"),
    ArchiveClass::new("ChSolverPJacobi"),
    ArchiveClass::new("ChSolverPSOR"),
    ArchiveClass::new("ChSystemDescriptor"),
    ArchiveClass::new("ChSystemNSC"),
    ArchiveClass::new("ChSystemSMC"),
    ArchiveClass::new("ChTimestepperHHT"),
    ArchiveClass::new("ChTriangleMeshConnected"),
    ArchiveClass::new("ChVariablesBodyOwnMass"),
];

/// Look up an exact factory tag, optionally requiring a specific archive version.
pub fn archive_class(name: &str, version: Option<u32>) -> Option<&'static ArchiveClass> {
    let index = ARCHIVE_CLASSES
        .binary_search_by_key(&name, |c| c.name)
        .ok()?;
    let class = &ARCHIVE_CLASSES[index];
    version.is_none_or(|v| v == class.version).then_some(class)
}

/// A registered type encountered by value, as a base, or behind a pointer.
/// Counts include only non-null pointer definitions and references.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct ArchiveUse {
    pub class: &'static ArchiveClass,
    pub definitions: usize,
    pub references: usize,
}

/// Inspect class metadata in up to 4 MiB of Chrono JSON, in tag order.
/// Checks registered tags, versions, shared object IDs and reference types.
/// Requires at least one known tag. Embedded RTTI names are not listed.
/// Use the corresponding archive reader to validate payloads and layout.
pub fn inspect_archive(text: &str) -> Option<Vec<ArchiveUse>> {
    if text.len() > MAX_BYTES {
        return None;
    }
    let mut root = Object::parse_archive(text)?;
    sequence::repair_version(&mut root)?;
    let meta = Metadata::checked(&root)?;
    let mut result = Vec::new();
    for class in ARCHIVE_CLASSES {
        let definitions = meta
            .types
            .values()
            .filter(|&&name| name == class.name)
            .count();
        let versioned = meta
            .versions
            .contains(format!("_version_{}", class.name).as_str());
        if definitions > 0 && versioned != class.writes_version() {
            return None;
        }
        if definitions > 0 || versioned {
            let references = meta
                .references
                .iter()
                .filter(|(_, name)| *name == class.name)
                .count();
            result.push(ArchiveUse {
                class,
                definitions,
                references,
            });
        }
    }
    (!result.is_empty()).then_some(result)
}
