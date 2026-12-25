// Copyright (c) 2014 projectchrono.org. BSD license, see LICENSE.
//! The name-value model of `chrono/serialization/ChArchive.h` and the traversal of
//! `ChArchiveOut`: what the `ArchiveOut` functions of a set of C++ classes write, as
//! data, and the walk that hands it to an archive head ([Sink]).
//!
//! - [NameValue] is `ChNameValue`: a name, a [Value], the `NVP_*` flags and the FMI
//!   causality and variability.
//! - [Value] is `ChValue`: a scalar of one of the ten C++ types of the archive, an enum
//!   ([EnumMapper]), a getter and setter pair ([GetSet]), a container, a class object
//!   written by value, a shared or raw pointer, or a `VersionWrite<T>()` call.
//! - [ClassObject] is a C++ object with `ArchiveOut`: its `typeid` name, the registered
//!   class name and version of the class factory, `GetTag`, `SetTag`,
//!   `ArchiveContainerName` and its members. Objects live in an [Archive] and values
//!   refer to them by index, so two pointers to one object share the index, as two C++
//!   pointers share the address.
//! - [ArchiveOut] is the pointer bookkeeping of `ChArchiveOut`: object IDs from
//!   1,000,000,001 on, cut pointers, external pointers and tags, shallow pointers and
//!   containers, `GetTag` as ID and the class versions.
//!
//! The heads are [ascii](super::ascii) (ChArchiveOutASCII), [explorer](super::explorer)
//! (ChObjectExplorer) and [utils](super::utils) (ChArchivePointerMap,
//! ChArchiveSetUniqueTags). The FMI head `ChOutputFMU` is [crate::fmi_output].

use crate::fmi3::{Causality, Variability};
use std::collections::{HashMap, HashSet};

/// `NVP_TRACK_OBJECT`: the object written by value is tracked, so a later pointer to it
/// writes only its ID.
pub const NVP_TRACK_OBJECT: u8 = 1 << 0;
/// `NVP_SHALLOW`: [ArchiveOut::cut_shallow_pointers] cuts this pointer.
pub const NVP_SHALLOW: u8 = 1 << 1;
/// `NVP_SHALLOWCONTAINER`: [ArchiveOut::empty_shallow_containers] writes this container
/// empty.
pub const NVP_SHALLOWCONTAINER: u8 = 1 << 2;

/// Most values in one archive model: objects, members and container items together.
pub const MAX_VALUES: usize = 1 << 20;
/// Deepest nesting of objects, pointers and containers that a traversal follows.
pub const MAX_DEPTH: usize = 64;
/// Most values that one traversal visits: an object written by value from many places is
/// written each time, so a small model can stand for a large archive.
pub const MAX_STEPS: usize = 1 << 24;
/// The first object ID of `ChArchiveOut` (`currentID = 1e9`); the first object gets one
/// more.
pub const FIRST_ID: i64 = 1_000_000_000;

/// The `typeid(T).name()` of GCC for the scalar types, as ChObjectExplorer results and
/// array heads print them.
pub mod type_names {
    pub const BOOL: &str = "b";
    pub const INT: &str = "i";
    pub const DOUBLE: &str = "d";
    pub const FLOAT: &str = "f";
    pub const CHAR: &str = "c";
    pub const UNSIGNED: &str = "j";
    pub const UNSIGNED_LONG: &str = "m";
    pub const UNSIGNED_LONG_LONG: &str = "y";
    pub const STRING: &str = "NSt7__cxx1112basic_stringIcSt11char_traitsIcESaIcEEE";
}

/// `ChEnumMapper<Te>` bound to one value: the value as an integer and the table of
/// `ChEnumNamePair` entries in the order of `AddMapping`.
#[derive(Clone, Debug, Default, PartialEq, Eq)]
pub struct EnumMapper {
    value: i32,
    names: Vec<(String, i32)>,
}

impl EnumMapper {
    /// A mapper of the value `value` with an empty table (`ChEnumMapper()`).
    pub fn new(value: i32) -> Self {
        Self {
            value,
            names: Vec::new(),
        }
    }

    /// `AddMapping(name, enumid)`.
    pub fn add_mapping(&mut self, name: &str, id: i32) {
        self.names.push((name.to_owned(), id));
    }

    /// `AddMapping(auto_name, enumid, custom_name)`: the custom name unless it is empty,
    /// as `CH_ENUM_VAL(FAT, "fatty")` gives.
    pub fn add_mapping_custom(&mut self, auto_name: &str, id: i32, custom_name: &str) {
        let name = if custom_name.is_empty() {
            auto_name
        } else {
            custom_name
        };
        self.add_mapping(name, id);
    }

    /// The table entries `(name, enumid)` in the order added.
    pub fn mappings(&self) -> &[(String, i32)] {
        &self.names
    }

    /// `GetValueAsInt()`.
    pub fn value_as_int(&self) -> i32 {
        self.value
    }

    /// `SetValueAsInt(mval)`.
    pub fn set_value_as_int(&mut self, value: i32) {
        self.value = value;
    }

    /// `GetValueAsString()`: the name of the first entry with the value, else the value
    /// in decimal.
    pub fn value_as_string(&self) -> String {
        self.names
            .iter()
            .find(|(_, id)| *id == self.value)
            .map_or_else(|| self.value.to_string(), |(n, _)| n.clone())
    }

    /// `SetValueAsString(mname)`: the value of the first entry with the name, else the
    /// integer that the text starts with (`istringstream >> int`: leading white space, a
    /// sign, digits). Returns false with the value unchanged for a text without one, or
    /// one outside `int`.
    pub fn set_value_as_string(&mut self, name: &str) -> bool {
        if let Some((_, id)) = self.names.iter().find(|(n, _)| n == name) {
            self.value = *id;
            return true;
        }
        let text = name.trim_start_matches([' ', '\t', '\n', '\r', '\x0b', '\x0c']);
        let sign = usize::from(text.starts_with(['+', '-']));
        let digits = text[sign..].bytes().take_while(u8::is_ascii_digit).count();
        match text[..sign + digits].parse::<i32>() {
            Ok(v) if digits > 0 => {
                self.value = v;
                true
            }
            _ => false,
        }
    }
}

/// The value type of a `FunGetSet<T>` pair of `ChArchiveOut`: a getter and a setter that
/// in-memory heads such as `ChOutputFMU` bind. Every head of this module ignores it, as
/// the base class does.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum GetSet {
    Bool,
    Int,
    Double,
    Float,
    Char,
    Unsigned,
    Text,
    UnsignedLong,
    UnsignedLongLong,
}

/// A container that `ChArchiveOut` writes with `out_array_pre`, one value per item and
/// `out_array_end`: `std::vector`, `std::list`, `std::unordered_set`, a fixed C array,
/// or `std::map` and `std::unordered_map`, whose items are pairs ([Archive::pair]).
#[derive(Clone, Debug, PartialEq)]
pub struct Container {
    /// `typeid(...).name()` of the container.
    pub type_name: String,
    /// A fixed C array (`T[N]`): the only container whose `IsArray()` is true.
    pub fixed: bool,
    /// The items, named `0`, `1`, ... when written.
    pub items: Vec<Value>,
    /// The item that `ChArchiveIn` reads each item of the document into: `T element;`
    /// of the container's value type. Without one, the first item before the read
    /// stands for it.
    pub item: Option<Box<Value>>,
}

/// A shared or raw pointer: the object of [Archive::objects] that it points to, or null,
/// and its static type `T`: the `typeid` name that a pointer to an unregistered class
/// prints and the `CH_CLASS_VERSION` that `GetClassRegisteredVersion()` reports.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct Pointer {
    pub target: Option<usize>,
    pub static_type: String,
    pub static_version: i32,
}

impl Pointer {
    /// A pointer to the object `object` of static type `static_type`.
    pub fn to(object: usize, static_type: &str) -> Self {
        Self {
            target: Some(object),
            static_type: static_type.to_owned(),
            static_version: 0,
        }
    }

    /// The same pointer with the class version of its static type.
    #[must_use]
    pub fn with_version(mut self, version: i32) -> Self {
        self.static_version = version;
        self
    }

    /// A null pointer of static type `static_type`.
    pub fn null(static_type: &str) -> Self {
        Self {
            target: None,
            static_type: static_type.to_owned(),
            static_version: 0,
        }
    }
}

/// `ChValue`: one value that an `ArchiveOut` writes.
#[derive(Clone, Debug, PartialEq)]
pub enum Value {
    Bool(bool),
    Int(i32),
    Double(f64),
    Float(f32),
    Char(i8),
    /// `unsigned int`.
    Unsigned(u32),
    /// `std::string`.
    Text(String),
    /// `unsigned long` (64 bits on the platforms of the reference).
    UnsignedLong(u64),
    /// `unsigned long long`.
    UnsignedLongLong(u64),
    /// `ChEnumMapper<Te>`.
    Enum(EnumMapper),
    /// `FunGetSet<T>`: ignored by every head of this module.
    GetSet(GetSet),
    /// A container of items.
    Container(Container),
    /// An object of [Archive::objects] written by value.
    Object(usize),
    /// `std::shared_ptr<T>`.
    Shared(Pointer),
    /// `T*`.
    Raw(Pointer),
    /// `VersionWrite<T>()` of the class named here (the registered name, else the
    /// `typeid` name) with its `CH_CLASS_VERSION`.
    Version(String, i32),
}

impl Value {
    /// The `typeid(T).name()` of the value: the GCC name of a scalar, the string type for
    /// a string or an enum (ChObjectExplorer keeps the enum name as a string), the
    /// container type, or the class type of an object or of a pointed object.
    pub fn type_name<'a>(&'a self, archive: &'a Archive) -> &'a str {
        use type_names::*;
        match self {
            Value::Bool(_) => BOOL,
            Value::Int(_) => INT,
            Value::Double(_) => DOUBLE,
            Value::Float(_) => FLOAT,
            Value::Char(_) => CHAR,
            Value::Unsigned(_) => UNSIGNED,
            Value::Text(_) | Value::Enum(_) => STRING,
            Value::UnsignedLong(_) => UNSIGNED_LONG,
            Value::UnsignedLongLong(_) => UNSIGNED_LONG_LONG,
            Value::GetSet(_) | Value::Version(..) => "",
            Value::Container(c) => &c.type_name,
            Value::Object(i) => archive.objects.get(*i).map_or("", |o| &o.type_name),
            Value::Shared(p) | Value::Raw(p) => &p.static_type,
        }
    }

    /// `IsArray()`: true only for a fixed C array (`std::is_array`).
    pub fn is_array(&self) -> bool {
        matches!(self, Value::Container(c) if c.fixed)
    }

    /// `IsClass()`: true for a class type (`std::is_class`): a string, an enum name, a
    /// standard container, an object, a pointed object.
    pub fn is_class(&self) -> bool {
        match self {
            Value::Text(_) | Value::Enum(_) | Value::Object(_) => true,
            Value::Container(c) => !c.fixed,
            Value::Shared(_) | Value::Raw(_) => true,
            _ => false,
        }
    }

    /// `IsPointer()`: a value of pointer type. A pointer member reaches the heads as the
    /// pointed object, so ChObjectExplorer results are never pointers.
    pub fn is_pointer(&self) -> bool {
        false
    }

    /// `IsNull()`: a null pointer.
    pub fn is_null(&self) -> bool {
        matches!(self, Value::Shared(p) | Value::Raw(p) if p.target.is_none())
    }

    /// `IsPolymorphic()`: the pointed or written class has virtual functions; a class
    /// object with a registered name stands for one.
    pub fn is_polymorphic(&self, archive: &Archive) -> bool {
        match self {
            Value::Object(i) => archive
                .objects
                .get(*i)
                .is_some_and(|o| o.registered.is_some()),
            Value::Shared(p) | Value::Raw(p) => p
                .target
                .and_then(|i| archive.objects.get(i))
                .is_some_and(|o| o.registered.is_some()),
            _ => false,
        }
    }

    /// A `std::list<T>`, `std::vector<T>` or `std::unordered_set<T>` of `items`.
    pub fn list(type_name: &str, items: Vec<Value>) -> Self {
        Value::Container(Container {
            type_name: type_name.to_owned(),
            fixed: false,
            items,
            item: None,
        })
    }

    /// A fixed C array `T[N]` of `items` (`IsArray()` true).
    pub fn fixed_array(type_name: &str, items: Vec<Value>) -> Self {
        Value::Container(Container {
            type_name: type_name.to_owned(),
            fixed: true,
            items,
            item: None,
        })
    }
}

/// `ChNameValue<T>`: a value with its name, `NVP_*` flags and FMI metadata.
#[derive(Clone, Debug, PartialEq)]
pub struct NameValue {
    pub name: String,
    pub value: Value,
    /// `flags()`: [NVP_TRACK_OBJECT], [NVP_SHALLOW] and [NVP_SHALLOWCONTAINER].
    pub flags: u8,
    /// `GetCausality()` (default local).
    pub causality: Causality,
    /// `GetVariability()` (default continuous).
    pub variability: Variability,
}

impl NameValue {
    /// `CHNVP(value, name)`: no flags, local and continuous.
    pub fn new(name: &str, value: Value) -> Self {
        Self {
            name: name.to_owned(),
            value,
            flags: 0,
            causality: Causality::Local,
            variability: Variability::Continuous,
        }
    }

    /// The same pair with the `NVP_*` flags.
    #[must_use]
    pub fn with_flags(mut self, flags: u8) -> Self {
        self.flags = flags;
        self
    }

    /// `name()`.
    pub fn name(&self) -> &str {
        &self.name
    }

    /// `GetCausality()`.
    pub fn causality(&self) -> Causality {
        self.causality
    }

    /// `GetVariability()`.
    pub fn variability(&self) -> Variability {
        self.variability
    }
}

/// A C++ object with an `ArchiveOut` function.
#[derive(Clone, Debug, PartialEq)]
pub struct ClassObject {
    /// `typeid(T).name()`.
    pub type_name: String,
    /// The name of `CH_FACTORY_REGISTER`, for a registered class.
    pub registered: Option<String>,
    /// `CH_CLASS_VERSION` of the class (default 0).
    pub version: i32,
    /// `GetTag()` of a class that has one; -1 is the tag that is not set.
    pub tag: Option<i32>,
    /// The class has `SetTag(int)`.
    pub settable_tag: bool,
    /// `ArchiveContainerName()` of a class that has one.
    pub container_name: Option<String>,
    /// What `ArchiveOutConstructor` and then `ArchiveOut` write, in order.
    pub members: Vec<NameValue>,
    /// How many of the first members are the constructor parameters, which
    /// `ArchiveOutConstructor` writes and `ArchiveInConstructor` reads: only behind a
    /// pointer, not for an object written by value.
    pub constructor_members: usize,
}

impl ClassObject {
    /// An unregistered class without tag or container name.
    pub fn new(type_name: &str, members: Vec<NameValue>) -> Self {
        Self {
            type_name: type_name.to_owned(),
            registered: None,
            version: 0,
            tag: None,
            settable_tag: false,
            container_name: None,
            members,
            constructor_members: 0,
        }
    }

    /// The constructor parameters that `ArchiveOutConstructor` writes.
    pub fn constructor_parameters(&self) -> &[NameValue] {
        &self.members[..self.constructor_members.min(self.members.len())]
    }

    /// The members that `ArchiveOut` writes.
    pub fn archived_members(&self) -> &[NameValue] {
        &self.members[self.constructor_members.min(self.members.len())..]
    }

    /// `GetClassRegisteredName()`: empty for a class that is not registered.
    pub fn registered_name(&self) -> &str {
        self.registered.as_deref().unwrap_or("")
    }

    /// `GetClassRegisteredVersion()`.
    pub fn registered_version(&self) -> i32 {
        self.version
    }

    /// `HasGetTag()`.
    pub fn has_get_tag(&self) -> bool {
        self.tag.is_some()
    }

    /// `HasSetTag()`.
    pub fn has_set_tag(&self) -> bool {
        self.settable_tag
    }

    /// `HasArchiveContainerName()`.
    pub fn has_container_name(&self) -> bool {
        self.container_name.is_some()
    }
}

/// The objects that the values of one archive refer to.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct Archive {
    pub objects: Vec<ClassObject>,
}

impl Archive {
    /// Add an object and return its index.
    pub fn add(&mut self, object: ClassObject) -> usize {
        self.objects.push(object);
        self.objects.len() - 1
    }

    /// `std::pair<T, Tv>` as `ChArchiveOut` writes it: a `_wrap_pair` object with the
    /// members `first` and `second`. `type_name` is the `typeid` name of `_wrap_pair`.
    pub fn pair(&mut self, type_name: &str, first: Value, second: Value) -> Value {
        Value::Object(self.add(ClassObject::new(
            type_name,
            vec![
                NameValue::new("first", first),
                NameValue::new("second", second),
            ],
        )))
    }

    /// `std::complex<T>`: a `_wrap_complex` object with the members `real` and `imag`.
    pub fn complex(&mut self, type_name: &str, real: f64, imag: f64) -> Value {
        Value::Object(self.add(ClassObject::new(
            type_name,
            vec![
                NameValue::new("real", Value::Double(real)),
                NameValue::new("imag", Value::Double(imag)),
            ],
        )))
    }

    /// `std::map<T, Tv>` or `std::unordered_map<T, Tv>` with the entries in the order of
    /// iteration: a container of pairs of the type `pair_type`.
    pub fn map(&mut self, type_name: &str, pair_type: &str, entries: Vec<(Value, Value)>) -> Value {
        let items = entries
            .into_iter()
            .map(|(k, v)| self.pair(pair_type, k, v))
            .collect();
        Value::list(type_name, items)
    }

    /// The number of values of the model: objects, their members and container items.
    pub fn size(&self) -> usize {
        fn count(v: &Value) -> usize {
            match v {
                Value::Container(c) => {
                    1 + c.items.iter().map(count).sum::<usize>()
                        + c.item.as_deref().map_or(0, count)
                }
                _ => 1,
            }
        }
        self.objects
            .iter()
            .map(|o| 1 + o.members.iter().map(|m| count(&m.value)).sum::<usize>())
            .sum()
    }

    /// Whether every object index of the value is below `n`.
    fn refers_within(&self, v: &Value, n: usize) -> bool {
        match v {
            Value::Object(i) => *i < n,
            Value::Shared(p) | Value::Raw(p) => p.target.is_none_or(|i| i < n),
            Value::Container(c) => {
                c.items.iter().all(|x| self.refers_within(x, n))
                    && c.item.as_deref().is_none_or(|x| self.refers_within(x, n))
            }
            _ => true,
        }
    }

    /// Check that every object index exists and the model holds at most [MAX_VALUES]
    /// values.
    pub fn validate(&self) -> Result<(), String> {
        if self.size() > MAX_VALUES {
            return Err("the archive model holds too many values".into());
        }
        if self
            .objects
            .iter()
            .any(|o| o.constructor_members > o.members.len())
        {
            return Err("an object has more constructor parameters than members".into());
        }
        let n = self.objects.len();
        if self
            .objects
            .iter()
            .all(|o| o.members.iter().all(|m| self.refers_within(&m.value, n)))
        {
            Ok(())
        } else {
            Err("a value refers to a missing object".into())
        }
    }
}

/// An archive head: the `out` functions of a `ChArchiveOut` subclass. The traversal of
/// [ArchiveOut] calls them.
pub trait Sink {
    /// `out(ChNameValue<T>)` of a scalar, a string, an enum or a getter and setter pair.
    fn scalar(&mut self, value: &NameValue) -> Result<(), String>;
    /// `out(ChValue&, tracked, obj_ID)` of an object written by value. Returns true when
    /// the head reads the members (`CallArchiveOut`); [Sink::end_object] follows them.
    fn begin_object(
        &mut self,
        value: &NameValue,
        index: usize,
        object: &ClassObject,
        tracked: bool,
        id: i64,
    ) -> Result<bool, String>;
    /// The end of an object whose members the head read.
    fn end_object(&mut self) {}
    /// `out_ref(ChValue&, already_inserted, obj_ID, ext_ID)` of a pointer. Returns true
    /// when the head reads the members of the pointed object; [Sink::end_ref] follows
    /// them. A head that reads through a null pointer gets an error from the traversal.
    fn begin_ref(
        &mut self,
        value: &NameValue,
        index: Option<usize>,
        object: Option<&ClassObject>,
        already: bool,
        id: i64,
        external: usize,
    ) -> Result<bool, String>;
    /// The head calls `CallArchiveOutConstructor` for a new pointed object: ChArchiveOutJSON
    /// and ChArchiveOutBinary do, ChArchiveOutASCII and the search heads do not.
    fn takes_constructor_parameters(&self) -> bool {
        false
    }
    /// The end of a pointed object whose members the head read.
    fn end_ref(&mut self) {}
    /// `out_array_pre(ChValue&, size)`.
    fn array_pre(&mut self, value: &NameValue, size: usize);
    /// `out_array_between(ChValue&, size)`, after each item.
    fn array_between(&mut self, _value: &NameValue, _size: usize) {}
    /// `out_array_end(ChValue&, size)`.
    fn array_end(&mut self, value: &NameValue, size: usize);
}

/// The settings and the pointer maps of `ChArchive` and `ChArchiveOut`.
#[derive(Clone, Debug)]
pub struct ArchiveOut {
    /// `SetUseVersions` (`ChArchive` default true; ChArchiveOutASCII and ChObjectExplorer
    /// turn it off).
    pub use_versions: bool,
    /// `SetClusterClassVersions` (default true): only the first `VersionWrite` of a class
    /// writes its version.
    pub cluster_class_versions: bool,
    /// `SetCutAllPointers`: pointers are not written at all.
    pub cut_all_pointers: bool,
    /// `SetCutShallowPointers`: pointers flagged [NVP_SHALLOW] are not written.
    pub cut_shallow_pointers: bool,
    /// `SetEmptyShallowContainers`: containers flagged [NVP_SHALLOWCONTAINER] are written
    /// empty.
    pub empty_shallow_containers: bool,
    /// `SetUseGetTagAsID`: an object with a tag other than -1 gets an ID from its tag.
    pub use_gettag_as_id: bool,
    /// `CutPointers()`: the objects whose pointers are not written.
    pub cut_pointers: HashSet<usize>,
    /// `ExternalPointersMap()` / `UnbindExternalPointer`: the objects written as an
    /// external ID.
    pub external_pointers: HashMap<usize, usize>,
    /// `ExternalTags()`: the tags whose objects are written as an external ID.
    pub external_tags: HashSet<usize>,
    /// Reproduce the compiled C++ where it contradicts its documentation or reads
    /// through a null pointer: the tag ID is written as the tag (the documentation of
    /// `SetUseGetTagAsID` says with a negative sign, ChArchive.cpp:23), and a null
    /// pointer with external tags is an error (the compiled class reads the tag through
    /// the null pointer, ChArchive.h:1238, and crashes).
    pub compiled_quirks: bool,
    internal_ptr_id: HashMap<usize, i64>,
    current_id: i64,
    class_versions: HashSet<String>,
    steps: usize,
}

impl Default for ArchiveOut {
    fn default() -> Self {
        Self::new()
    }
}

impl ArchiveOut {
    /// The defaults of `ChArchive` and `ChArchiveOut`.
    pub fn new() -> Self {
        Self {
            use_versions: true,
            cluster_class_versions: true,
            cut_all_pointers: false,
            cut_shallow_pointers: false,
            empty_shallow_containers: false,
            use_gettag_as_id: false,
            cut_pointers: HashSet::new(),
            external_pointers: HashMap::new(),
            external_tags: HashSet::new(),
            compiled_quirks: false,
            internal_ptr_id: HashMap::new(),
            current_id: FIRST_ID,
            class_versions: HashSet::new(),
            steps: 0,
        }
    }

    /// `UnbindExternalPointer(ptr, ID)`: the object is written as the external ID.
    pub fn unbind_external_pointer(&mut self, object: usize, id: usize) {
        self.external_pointers.insert(object, id);
    }

    /// The ID of an object written before (by pointer or tracked by value), if any.
    pub fn object_id(&self, object: usize) -> Option<i64> {
        self.internal_ptr_id.get(&object).copied()
    }

    /// `PutPointer`: the ID of the object and whether it was stored before.
    fn put_pointer(&mut self, archive: &Archive, object: usize) -> (bool, i64) {
        if let Some(id) = self.internal_ptr_id.get(&object) {
            return (true, *id);
        }
        let tag = archive.objects[object].tag.filter(|t| *t != -1);
        let id = match tag {
            Some(t) if self.use_gettag_as_id => {
                if self.compiled_quirks {
                    i64::from(t)
                } else {
                    -i64::from(t)
                }
            }
            _ => {
                self.current_id += 1;
                self.current_id
            }
        };
        self.internal_ptr_id.insert(object, id);
        (false, id)
    }

    /// `archive_out << CHNVP(...)`: write one name-value pair through the head. The
    /// model must hold the objects that the values name ([Archive::validate]), and the
    /// walk visits at most [MAX_STEPS] values.
    pub fn write(
        &mut self,
        archive: &Archive,
        sink: &mut dyn Sink,
        value: &NameValue,
    ) -> Result<(), String> {
        archive.validate()?;
        if !archive.refers_within(&value.value, archive.objects.len()) {
            return Err("a value refers to a missing object".into());
        }
        self.steps = 0;
        self.out(archive, sink, value, 0)
    }

    /// Write members of an object, as its `ArchiveOut` does.
    fn members(
        &mut self,
        archive: &Archive,
        sink: &mut dyn Sink,
        members: &[NameValue],
        depth: usize,
    ) -> Result<(), String> {
        for member in members {
            self.out(archive, sink, member, depth + 1)?;
        }
        Ok(())
    }

    fn out(
        &mut self,
        archive: &Archive,
        sink: &mut dyn Sink,
        nv: &NameValue,
        depth: usize,
    ) -> Result<(), String> {
        if depth > MAX_DEPTH {
            return Err("the archive nests too deep".into());
        }
        self.steps += 1;
        if self.steps > MAX_STEPS {
            return Err("the archive walk visits too many values".into());
        }
        match &nv.value {
            Value::Version(class, version) => {
                if self.use_versions
                    && (!self.cluster_class_versions || self.class_versions.insert(class.clone()))
                {
                    // out_version: characters that XML and FMU names refuse become '_'.
                    let name: String = class
                        .chars()
                        .map(|c| if "<> :".contains(c) { '_' } else { c })
                        .collect();
                    sink.scalar(&NameValue::new(
                        &format!("_version_{name}"),
                        Value::Int(*version),
                    ))?;
                }
                Ok(())
            }
            Value::Container(c) => {
                if self.empty_shallow_containers && nv.flags & NVP_SHALLOWCONTAINER != 0 {
                    sink.array_pre(nv, 0);
                    sink.array_end(nv, 0);
                    return Ok(());
                }
                let n = c.items.len();
                sink.array_pre(nv, n);
                for (i, item) in c.items.iter().enumerate() {
                    self.out(
                        archive,
                        sink,
                        &NameValue::new(&i.to_string(), item.clone()),
                        depth + 1,
                    )?;
                    sink.array_between(nv, n);
                }
                sink.array_end(nv, n);
                Ok(())
            }
            Value::Object(i) => {
                let mut id = 0;
                let tracked = nv.flags & NVP_TRACK_OBJECT != 0;
                if tracked {
                    let (already, obj_id) = self.put_pointer(archive, *i);
                    if already {
                        return Err(format!(
                            "Cannot serialize tracked object '{}' by value, AFTER already serialized by pointer.",
                            nv.name
                        ));
                    }
                    id = obj_id;
                }
                if sink.begin_object(nv, *i, &archive.objects[*i], tracked, id)? {
                    self.members(archive, sink, archive.objects[*i].archived_members(), depth)?;
                    sink.end_object();
                }
                Ok(())
            }
            Value::Shared(Pointer { target, .. }) | Value::Raw(Pointer { target, .. }) => {
                let cut = target.is_some_and(|i| self.cut_pointers.contains(&i));
                if self.cut_all_pointers
                    || cut
                    || (self.cut_shallow_pointers && nv.flags & NVP_SHALLOW != 0)
                {
                    return Ok(());
                }
                let (mut already, mut id, mut external) = (false, 0, 0);
                if let Some(e) = target.and_then(|i| self.external_pointers.get(&i)) {
                    already = true;
                    external = *e;
                }
                if !self.external_tags.is_empty() {
                    match target {
                        Some(i) => {
                            if let Some(tag) = archive.objects[*i].tag {
                                // CallGetTag converts the int tag to size_t: -1 never matches a tag.
                                if let Ok(t) = usize::try_from(tag) {
                                    if self.external_tags.contains(&t) {
                                        already = true;
                                        external = t;
                                    }
                                }
                            }
                        }
                        None if self.compiled_quirks => {
                            return Err(
                                "the tag of a null pointer is read (ChArchive.h:1238)".into()
                            )
                        }
                        None => {}
                    }
                }
                if !already {
                    match target {
                        Some(i) => (already, id) = self.put_pointer(archive, *i),
                        // PutPointer of the null pointer: ID 0, stored.
                        None => already = true,
                    }
                }
                let object = target.map(|i| &archive.objects[i]);
                if sink.begin_ref(nv, *target, object, already, id, external)? {
                    let i = target.ok_or_else(|| {
                        format!("the head reads through the null pointer '{}'", nv.name)
                    })?;
                    let object = &archive.objects[i];
                    if sink.takes_constructor_parameters() {
                        self.members(archive, sink, object.constructor_parameters(), depth)?;
                    }
                    self.members(archive, sink, object.archived_members(), depth)?;
                    sink.end_ref();
                }
                Ok(())
            }
            _ => sink.scalar(nv),
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn enum_mapper_maps_names_and_numbers() {
        let mut m = EnumMapper::new(1);
        m.add_mapping("SLOW", 0);
        m.add_mapping_custom("FAST", 1, "fast!");
        m.add_mapping_custom("OFF", 5, "");
        assert_eq!(m.value_as_string(), "fast!");
        m.set_value_as_int(9);
        assert_eq!((m.value_as_int(), m.value_as_string()), (9, "9".to_owned()));
        assert!(m.set_value_as_string("OFF") && m.value_as_int() == 5);
        assert!(m.set_value_as_string("  -12abc") && m.value_as_int() == -12);
        for bad in ["", "abc", "-", "99999999999"] {
            assert!(
                !m.set_value_as_string(bad) && m.value_as_int() == -12,
                "{bad}"
            );
        }
        assert_eq!(m.mappings().len(), 3);
    }
}
