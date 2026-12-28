// Copyright (c) 2014 projectchrono.org. BSD license, see LICENSE.
//! ChClassFactory: [ClassFactory] is a registry of classes, which the reader of the
//! generic archive model creates objects with, and [ARCHIVE_CLASSES] the immutable subset
//! of the registrations of Chrono that the JSON readers of whole systems use. These are
//! Chrono tags, independent of compiler-specific RTTI names and Rust TypeId.
use super::casting::valid;
use super::{sequence, Metadata, Object, MAX_BYTES};
use crate::chrono_serialization::model::{Archive, ClassObject, NameValue};
use std::collections::BTreeMap;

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

/// Most classes of one [ClassFactory].
pub const MAX_CLASSES: usize = 4096;

/// Longest `typeid` name of a registered class, bytes.
const MAX_TYPE_NAME: usize = 1024;

/// `ChClassRegistration<t>`: a class with its name, its version and what the factory
/// calls. The object of an [Archive] stands for the class: `create()` copies it, and its
/// members are those that the archive functions of the class write and read.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct ClassRegistration {
    /// `get_tag_name()`: the name given to `CH_FACTORY_REGISTER`.
    pub name: String,
    /// `get_type_index()`: the `typeid` name of the class.
    pub type_name: String,
    /// `CH_CLASS_VERSION` (default 0).
    pub version: i32,
    /// `is_polymorphic()`.
    pub polymorphic: bool,
    /// `is_default_constructible()`.
    pub default_constructible: bool,
    /// `is_abstract()`.
    pub is_abstract: bool,
    /// `has_ArchiveInConstructor()`.
    pub archive_in_constructor: bool,
    /// `has_ArchiveIn()`.
    pub archive_in: bool,
    /// `has_ArchiveOutConstructor()`.
    pub archive_out_constructor: bool,
    /// `has_ArchiveOut()`.
    pub archive_out: bool,
    /// `has_GetTag()`.
    pub get_tag: bool,
    /// The object of the archive that stands for the class.
    pub object: usize,
}

impl ClassRegistration {
    /// `CH_FACTORY_REGISTER` of the class of an object with a registered name: a
    /// polymorphic class with a default constructor, `ArchiveOut` and `ArchiveIn`, and with
    /// the two archive constructors if the object has constructor parameters.
    pub fn of(archive: &Archive, object: usize) -> Result<Self, String> {
        let name = archive
            .objects
            .get(object)
            .and_then(|class| class.registered.as_deref())
            .ok_or("the object does not exist or has no registered name")?;
        Self::named(archive, object, name)
    }

    /// `ChClassRegistration(mtag_name)`: [Self::of] with the name `name`.
    pub fn named(archive: &Archive, object: usize, name: &str) -> Result<Self, String> {
        let class = archive
            .objects
            .get(object)
            .ok_or("the object does not exist")?;
        let parameters = class.constructor_members > 0;
        Ok(Self {
            name: name.to_owned(),
            type_name: class.type_name.clone(),
            version: class.version,
            polymorphic: true,
            default_constructible: true,
            is_abstract: false,
            archive_in_constructor: parameters,
            archive_in: true,
            archive_out_constructor: parameters,
            archive_out: true,
            get_tag: class.has_get_tag(),
            object,
        })
    }

    /// Whether `create()`, or `archive_in_create()` with an archive, makes an object.
    pub fn can_create(&self, from_archive: bool) -> bool {
        self.default_constructible || (from_archive && self.archive_in_constructor)
    }
}

/// `ChClassFactory`: the classes by name and by `typeid` name. Each factory is
/// independent, where C++ has one per process (`GetGlobalClassFactory`): a new factory
/// and one whose last class was unregistered are the same. The compiled factory is freed
/// with its last class and then used again (ChClassFactory.cpp:29).
///
/// An operation on a class that is not registered is an error with its name, in the words
/// of the C++ exception.
#[derive(Clone, Debug, Default, PartialEq, Eq)]
pub struct ClassFactory {
    classes: BTreeMap<String, ClassRegistration>,
    /// `class_map_typeids`: the `typeid` name and the name of its last registration.
    types: BTreeMap<String, String>,
    /// Look up types as compiled. A name registered again for another type leaves the
    /// first type registered for good, and unregistering one of two names of a type takes
    /// the type from the other name (ChClassFactory.h:299 to 307). By default a type is
    /// registered exactly while a name is registered for it.
    pub compiled_quirks: bool,
}

impl ClassFactory {
    /// `ChClassFactory()`: no classes.
    pub fn new() -> Self {
        Self::default()
    }

    /// `ClassRegister(keyName, mregistration)`: the last registration of a name replaces
    /// the one before, which is returned. Refuses, without a change, a name that no tag of
    /// an archive can have, an empty or overlong `typeid` name, a class that is both
    /// abstract and default-constructible, and more than [MAX_CLASSES] names.
    pub fn register(
        &mut self,
        class: ClassRegistration,
    ) -> Result<Option<ClassRegistration>, String> {
        if !valid(&class.name) {
            return Err(
                "a class name has 1 to 128 letters, digits and characters of _.:<>-".into(),
            );
        }
        if class.type_name.is_empty() || class.type_name.len() > MAX_TYPE_NAME {
            return Err("a type name has 1 to 1024 bytes".into());
        }
        if class.is_abstract && class.default_constructible {
            return Err("an abstract class has no default constructor".into());
        }
        if self.classes.len() >= MAX_CLASSES && !self.classes.contains_key(&class.name) {
            return Err(format!("the factory holds at most {MAX_CLASSES} classes"));
        }
        let (name, type_name) = (class.name.clone(), class.type_name.clone());
        let replaced = self.classes.insert(name.clone(), class);
        self.types.insert(type_name.clone(), name);
        if let Some(old) = replaced.as_ref().filter(|old| old.type_name != type_name) {
            self.forget_type(old);
        }
        Ok(replaced)
    }

    /// `ClassUnregister(keyName)`. The compiled function reads through a null pointer for a
    /// name that is not registered (ChClassFactory.h:305).
    pub fn unregister(&mut self, name: &str) -> Result<ClassRegistration, String> {
        self.find(name, "ClassUnregister")?;
        let class = self.classes.remove(name).ok_or("no such class")?;
        if self.compiled_quirks {
            self.types.remove(&class.type_name);
        } else {
            self.forget_type(&class);
        }
        Ok(class)
    }

    /// Give the type of a registration that is gone to another name of it, if there is one.
    fn forget_type(&mut self, gone: &ClassRegistration) {
        if self.compiled_quirks || self.types.get(&gone.type_name) != Some(&gone.name) {
            return;
        }
        let other = self
            .classes
            .values()
            .find(|c| c.type_name == gone.type_name)
            .map(|c| c.name.clone());
        match other {
            Some(name) => self.types.insert(gone.type_name.clone(), name),
            None => self.types.remove(&gone.type_name),
        };
    }

    /// `IsClassRegistered(keyName)`.
    pub fn is_registered(&self, name: &str) -> bool {
        self.classes.contains_key(name)
    }

    /// `IsClassRegistered(type_index)`.
    pub fn is_type_registered(&self, type_name: &str) -> bool {
        self.types.contains_key(type_name)
    }

    /// `GetClass(keyName)`.
    pub fn class(&self, name: &str) -> Option<&ClassRegistration> {
        self.classes.get(name)
    }

    /// The registration of a `typeid` name.
    pub fn class_of_type(&self, type_name: &str) -> Option<&ClassRegistration> {
        self.classes
            .get(self.types.get(type_name)?)
            .filter(|c| c.type_name == type_name)
    }

    /// `GetClassTagName(type_index)`.
    pub fn class_tag_name(&self, type_name: &str) -> Result<&str, String> {
        self.types.get(type_name).map(String::as_str).ok_or_else(|| {
            format!("ChClassFactory::GetClassTagName() cannot find the class with type_index::name: {type_name}. Please register it.\n")
        })
    }

    /// The registrations by name; their number is `_GetNumberOfRegisteredClasses()`.
    pub fn classes(&self) -> impl ExactSizeIterator<Item = &ClassRegistration> {
        self.classes.values()
    }

    /// The class of a name for the factory function `function`, which the error names.
    pub(crate) fn find(&self, name: &str, function: &str) -> Result<&ClassRegistration, String> {
        self.classes.get(name).ok_or_else(|| {
            format!("ChClassFactory::{function}() cannot find the class with name {name}. Please register it.\n")
        })
    }

    /// The class that `create(name)` makes an object of, by its default constructor or,
    /// `from_archive`, by `ArchiveInConstructor`.
    /// [ArchiveIn::create_class](crate::chrono_serialization::archive_in::ArchiveIn::create_class)
    /// makes the object.
    pub fn creator(&self, name: &str, from_archive: bool) -> Result<&ClassRegistration, String> {
        let class = self.find(name, "create")?;
        if class.can_create(from_archive) {
            Ok(class)
        } else {
            Err(format!("ChClassFactory::create() failed for class {}: it has no default constructor nor archive constructor.\n", class.type_name))
        }
    }

    /// `archive_out(name, archive_out, ptr)`: the members of `object` that `ArchiveOut` of
    /// the class writes, for any archive head; none for a class without that function.
    pub fn archive_out<'a>(
        &self,
        name: &str,
        object: &'a ClassObject,
    ) -> Result<&'a [NameValue], String> {
        Ok(if self.find(name, "archive_out")?.archive_out {
            object.archived_members()
        } else {
            &[]
        })
    }

    /// `archive_out_constructor(name, archive_out, ptr)`: the constructor parameters of
    /// `object` that `ArchiveOutConstructor` writes; none for a class without that
    /// function. The error names `archive_out()`, as compiled (ChClassFactory.h:377).
    pub fn archive_out_constructor<'a>(
        &self,
        name: &str,
        object: &'a ClassObject,
    ) -> Result<&'a [NameValue], String> {
        Ok(if self.find(name, "archive_out")?.archive_out_constructor {
            object.constructor_parameters()
        } else {
            &[]
        })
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
    ArchiveClass {
        version: 1,
        ..ArchiveClass::new("ChSystemNSC")
    },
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
