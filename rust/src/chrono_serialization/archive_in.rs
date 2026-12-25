//! `ChArchiveIn` (chrono/serialization/ChArchive.h) with the readers of `ChArchiveInJSON`
//! (ChArchiveJSON.h), `ChArchiveInXML` (ChArchiveXML.h) and `ChArchiveInBinary`
//! (ChArchiveBinary.h) over the archive [model](super::model): what `ChArchiveOutJSON`,
//! `ChArchiveOutXML` or `ChArchiveOutBinary` wrote is read into the values of a model, as the `ArchiveIn` functions of the classes read it. The members of an object are read in the order of its
//! [ClassObject::members]; a [Value::Version] member is `VersionRead<T>()`.
//!
//! A pointer whose object is written in full creates an object: a copy of an object of
//! the model that stands for a constructed class. The class named by `_type` is created
//! when [ArchiveIn::factory] has it (`ChClassFactory::create`), else, as documented
//! (ChArchive.h:82), the static type of the pointer: a class of the factory found by its
//! `typeid` name, or one of the unregistered classes of [ArchiveIn::set_templates]
//! (`new T`). The `_type` is read when the static type is polymorphic. The constructor
//! parameters of a class with `ArchiveInConstructor` are read before its members.
//!
//! A read changes nothing when it fails: the model and the pointer maps of the reader are
//! those from before the call. The compiled reader leaves what it read before the error.
//!
//! A missing token is an error, or, after `TryTolerateMissingTokens(true)`, leaves the
//! value as it was, except that a `std::vector`, `std::list`, map or set is cleared
//! before it is looked up, as the C++ templates do. A tolerated missing version token
//! records no version: the compiled reader records the indeterminate value of an
//! uninitialized `int` (ChArchive.cpp:68).
//!
//! The items of a container keep the order of the document, except that a `std::map`
//! (`typeid` name `St3map...`) sorts its pairs by key (`std::less`) and keeps the last
//! value of a repeated key (`operator[]`); a `std::unordered_map` keeps one pair for a
//! repeated key, at its first place, with the last value; a `std::unordered_set` keeps
//! the first of equal items. The order of hashing of the unordered containers is not
//! specified by the C++ standard: they keep the order of the document.
//!
//! The JSON reader is the one of [crate::json]: as RapidJSON, it keeps a repeated key and
//! finds the first; its syntax errors do not quote the text.
//!
//! The XML reader reads the text of an element by the C++ type of the value, with the
//! functions of [super::number_text]: a number may have other text behind it, a minus
//! sign wraps an unsigned number, and an unsigned int keeps the low 32 bits. As
//! compiled, a bool compares as many characters as the text has, so an empty text and
//! `t` are true; a text ends at a NUL; the items of a container are counted with the
//! texts between them and found by the names 0, 1 and so on; an object is not checked to
//! have members; an object ID that is missing is 0, which is the null pointer. A string
//! with a reference to half a surrogate pair is refused: a model holds UTF-8 only.
//!
//! The binary reader takes the values of a `ChArchiveOutBinary` stream in the order of
//! the members: the stream has no names, so no token is missing. It refuses a stream that
//! ends early, a count over the limits below, a bool that is not 0 or 1 and a string that
//! is not UTF-8. The compiled reader does not look at the state of its stream or at the
//! size of a string or container (ChArchiveBinary.cpp:185 and 311), and goes on after an
//! unknown pointer tag (ChArchiveBinary.cpp:262), so that it takes a damaged stream, runs
//! out of memory or crashes; here all are errors.

use super::binary::{BinaryReader, LongWidth};
use super::model::{Archive, ClassObject, NameValue, Value, MAX_DEPTH, MAX_STEPS, MAX_VALUES};
use super::number_text::{from_chars_f32, from_chars_f64, stoi, stoull};
use super::rapidxml::Document;
use crate::chrono_archive::{ClassFactory, ClassRegistration};
use crate::json::Value as Json;
use std::cell::RefCell;
use std::cmp::Ordering;
use std::collections::HashMap;

/// Largest document that [ArchiveIn::read_json], [ArchiveIn::read_xml] and
/// [ArchiveIn::read_binary] parse, bytes: its tree, the values read and their ChArchiveOutASCII text stay below 96 MiB of Wasm memory.
pub const MAX_DOCUMENT: usize = 1 << 20;

/// Most values that one read adds to the model (items read and copies of templates): with
/// the largest model of a 4 MiB input and its copy, they stay below 96 MiB of Wasm memory.
pub const MAX_READ_VALUES: usize = 1 << 18;

/// Most bytes of text (names, type names and strings) that the copies of templates of
/// one read add to the model.
pub const MAX_READ_BYTES: usize = 16 << 20;

/// The reader state of `ChArchive` and `ChArchiveIn` that a read changes.
#[derive(Clone, Debug, Default)]
struct Maps {
    internal_id_ptr: HashMap<u64, Option<usize>>,
    external_id_ptr: HashMap<u64, usize>,
    shared_ptr_map: HashMap<usize, String>,
    class_versions: HashMap<String, Option<i32>>,
    counter_external_conflict_rebind: i32,
}

/// `ChArchiveIn` with the token lookup of `ChArchiveInJSON` and `ChArchiveInXML` (or the
/// tolerance flags of `ChArchiveInBinary`).
#[derive(Clone, Debug)]
pub struct ArchiveIn {
    /// `SetUseVersions` (default true).
    pub use_versions: bool,
    /// `SetClusterClassVersions` (default true): only the first `VersionRead` of a class
    /// reads its version, and the version is recorded.
    pub cluster_class_versions: bool,
    /// `SetOnExternalConflictRebind` (default true): an object written in full whose ID
    /// is an external ID is read and dropped, and the pointer binds the external object.
    pub on_external_conflict_rebind: bool,
    /// The classes that pointers create by name, whose objects are objects of the model.
    pub factory: ClassFactory,
    /// The `typeid` names of abstract classes that are not registered but that pointers
    /// name as their static type: the `_type` of such a pointer is read, and one that the
    /// factory does not have is an error with its name.
    pub abstract_types: Vec<String>,
    /// The objects of the model that stand for `new T` of unregistered classes.
    templates: Vec<usize>,
    can_tolerate_missing_tokens: bool,
    try_tolerate_missing_tokens: bool,
    maps: Maps,
    steps: usize,
    budget: usize,
    bytes: usize,
}

impl ArchiveIn {
    fn with_tolerance(can: bool) -> Self {
        let mut maps = Maps::default();
        // ChArchiveIn(): ID 0 is the null pointer.
        maps.internal_id_ptr.insert(0, None);
        Self {
            use_versions: true,
            cluster_class_versions: true,
            on_external_conflict_rebind: true,
            factory: ClassFactory::new(),
            abstract_types: Vec::new(),
            templates: Vec::new(),
            can_tolerate_missing_tokens: can,
            try_tolerate_missing_tokens: false,
            maps,
            steps: 0,
            budget: 0,
            bytes: 0,
        }
    }

    /// `ChArchiveInJSON`: it can tolerate missing tokens.
    pub fn json() -> Self {
        Self::with_tolerance(true)
    }

    /// `ChArchiveInXML`: it can tolerate missing tokens. The document text comes with
    /// [ArchiveIn::read_xml].
    pub fn xml() -> Self {
        Self::with_tolerance(true)
    }

    /// `ChArchiveInBinary`, which cannot tolerate missing tokens. Its
    /// compiled `TryTolerateMissingTokens` and `GetTolerateMissingTokens` return a flag
    /// that no constructor sets (ChArchive.cpp:54, ChArchiveBinary.cpp:127); here false.
    pub fn binary() -> Self {
        Self::with_tolerance(false)
    }

    /// `CanTolerateMissingTokens()`.
    pub fn can_tolerate_missing_tokens(&self) -> bool {
        self.can_tolerate_missing_tokens
    }

    /// `TryTolerateMissingTokens(try_tolerate)`: the new setting, always false for a
    /// reader that cannot tolerate missing tokens.
    pub fn try_tolerate_missing_tokens(&mut self, try_tolerate: bool) -> bool {
        if self.can_tolerate_missing_tokens {
            self.try_tolerate_missing_tokens = try_tolerate;
        }
        self.try_tolerate_missing_tokens
    }

    /// `GetTolerateMissingTokens()`.
    pub fn tolerate_missing_tokens(&self) -> bool {
        self.try_tolerate_missing_tokens
    }

    /// `SetOnExternalConflictRebind(set)`.
    pub fn set_on_external_conflict_rebind(&mut self, set: bool) {
        self.on_external_conflict_rebind = set;
    }

    /// `GetCounterExternalConflictRebind()`: how many objects were dropped for an
    /// external object.
    pub fn counter_external_conflict_rebind(&self) -> i32 {
        self.maps.counter_external_conflict_rebind
    }

    /// The objects of `archive` that stand for default-constructed classes. One with a
    /// registered name is registered in [ArchiveIn::factory] by
    /// [ClassRegistration::of], the others are `new T` of their `typeid` name. The first
    /// of a repeated name counts. After an error the reader is as before.
    pub fn set_templates(&mut self, archive: &Archive, templates: &[usize]) -> Result<(), String> {
        let mut factory = ClassFactory::new();
        let mut unregistered = Vec::new();
        for &t in templates.iter().rev() {
            let object = archive
                .objects
                .get(t)
                .ok_or("a template or an external pointer names a missing object")?;
            if object.registered.is_some() {
                factory.register(ClassRegistration::of(archive, t)?)?;
            } else {
                unregistered.push(t);
            }
        }
        unregistered.reverse();
        (self.factory, self.templates) = (factory, unregistered);
        Ok(())
    }

    /// `RebindExternalPointer(ptr, ID)`: a pointer written with the external ID `id`
    /// binds `object`.
    pub fn rebind_external_pointer(&mut self, object: usize, id: u64) {
        self.maps.external_id_ptr.insert(id, object);
    }

    /// `RebindExternalPointer(shared_ptr, ID, true_classname)`: also records the shared
    /// object with its class name.
    pub fn rebind_external_shared(&mut self, object: usize, id: u64, true_classname: &str) {
        self.rebind_external_pointer(object, id);
        self.maps
            .shared_ptr_map
            .entry(object)
            .or_insert_with(|| true_classname.to_owned());
    }

    /// `ExternalPointersMap()`: external ID to object.
    pub fn external_pointers(&self) -> &HashMap<u64, usize> {
        &self.maps.external_id_ptr
    }

    /// `SharedPointersMap()`: the objects held by shared pointers, with the class name
    /// they were created or rebound with.
    pub fn shared_pointers(&self) -> &HashMap<usize, String> {
        &self.maps.shared_ptr_map
    }

    /// The class versions recorded by clustered `VersionRead<T>()`, by the class name of
    /// the version token; None for a tolerated missing token.
    pub fn class_versions(&self) -> &HashMap<String, Option<i32>> {
        &self.maps.class_versions
    }

    /// `archive_in >> CHNVP(value, name)` on a `ChArchiveInJSON` of `text`, at most
    /// [MAX_DOCUMENT] bytes: the document must be a JSON object. Ok(false) when the name
    /// is missing and missing tokens are tolerated.
    pub fn read_json(
        &mut self,
        archive: &mut Archive,
        value: &mut NameValue,
        text: &str,
    ) -> Result<bool, String> {
        with_level(Source::Json(text), |level| {
            self.read_level(archive, value, level)
        })
        .map(|r| r.0)
    }

    /// `archive_in >> CHNVP(value, name)` on a `ChArchiveInXML` of `text`, at most
    /// [MAX_DOCUMENT] bytes. Ok(false) when no top element has the name and missing
    /// tokens are tolerated.
    pub fn read_xml(
        &mut self,
        archive: &mut Archive,
        value: &mut NameValue,
        text: &str,
    ) -> Result<bool, String> {
        with_level(Source::Xml(text), |level| {
            self.read_level(archive, value, level)
        })
        .map(|r| r.0)
    }

    /// `archive_in >> CHNVP(value, name)` on a `ChArchiveInBinary` of `bytes`, at most
    /// [MAX_DOCUMENT], written where `unsigned long` has the width `long`. Returns how
    /// many bytes the value took: the next value of the stream starts there.
    pub fn read_binary(
        &mut self,
        archive: &mut Archive,
        value: &mut NameValue,
        bytes: &[u8],
        long: LongWidth,
    ) -> Result<usize, String> {
        with_level(Source::Binary(bytes, long), |level| {
            self.read_level(archive, value, level)
        })
        .map(|r| r.1)
    }

    /// `ChClassFactory::create(name, ptr)`: a new object of the registered class `name` in
    /// `archive`, as its default constructor makes it. Returns its index.
    pub fn create_class(&mut self, archive: &mut Archive, name: &str) -> Result<usize, String> {
        let object = self.factory.creator(name, false)?.object;
        self.transact(archive, |reader, archive, before| {
            reader.instantiate_object(archive, before, object, 0)
        })
    }

    /// `ChClassFactory::create(name, archive_in, ptr)`: a new object of the registered
    /// class `name`, whose constructor parameters `ArchiveInConstructor` reads from the
    /// top level of `source`. A class without that function is created as by
    /// [ArchiveIn::create_class]. Returns the index of the object.
    pub fn create_class_from(
        &mut self,
        archive: &mut Archive,
        name: &str,
        source: Source,
    ) -> Result<usize, String> {
        let creator = self.factory.creator(name, true)?;
        let (object, constructor) = (creator.object, creator.archive_in_constructor);
        with_level(source, |level| {
            self.transact(archive, |reader, archive, before| {
                let created = reader.instantiate_object(archive, before, object, 0)?;
                if constructor {
                    reader.read_members(archive, before, created, Part::Constructor, level, 0)?;
                }
                Ok(created)
            })
        })
        .map(|r| r.0)
    }

    /// `ChClassFactory::archive_in(name, archive_in, ptr)`: `ArchiveIn` of the registered
    /// class `name` reads the members of `object` from the top level of `source`. Nothing
    /// is read for a class without that function.
    pub fn read_class(
        &mut self,
        archive: &mut Archive,
        name: &str,
        object: usize,
        source: Source,
    ) -> Result<(), String> {
        let reads = self.factory.find(name, "archive_in")?.archive_in;
        if object >= archive.objects.len() {
            return Err("the object does not exist".into());
        }
        if !reads {
            return Ok(());
        }
        with_level(source, |level| {
            self.transact(archive, |reader, archive, before| {
                reader.read_members(archive, before, object, Part::Archived, level, 0)
            })
        })
        .map(|r| r.0)
    }

    /// `archive_in >> CHNVP(value, name)` with the document level `level`. The model must
    /// hold the objects that the values name ([Archive::validate]); the read adds at most
    /// [MAX_READ_VALUES] values and [MAX_READ_BYTES] bytes of copied text, leaves at most
    /// [MAX_VALUES] values, and visits at most [MAX_STEPS] values.
    pub fn read(
        &mut self,
        archive: &mut Archive,
        value: &mut NameValue,
        level: &Json,
    ) -> Result<bool, String> {
        self.read_level(archive, value, Node::Json(level))
    }

    fn read_level(
        &mut self,
        archive: &mut Archive,
        value: &mut NameValue,
        level: Node,
    ) -> Result<bool, String> {
        let mut v = value.value.clone();
        let found = self.transact(archive, |reader, archive, before| {
            match reader.find(&Level::new(level), &value.name)? {
                Some(node) => reader
                    .read_value(archive, before, &mut v, &value.name, value.flags, node, 0)
                    .map(|()| true),
                None => {
                    missing(&mut v);
                    Ok(false)
                }
            }
        })?;
        value.value = v;
        Ok(found)
    }

    /// One read with fresh limits, given the model before it. The model and the pointer
    /// maps are restored after an error.
    fn transact<T>(
        &mut self,
        archive: &mut Archive,
        read: impl FnOnce(&mut Self, &mut Archive, &Archive) -> Result<T, String>,
    ) -> Result<T, String> {
        archive.validate()?;
        let n = archive.objects.len();
        if self.templates.iter().any(|t| *t >= n)
            || self.factory.classes().any(|c| c.object >= n)
            || self.maps.external_id_ptr.values().any(|o| *o >= n)
        {
            return Err("a template or an external pointer names a missing object".into());
        }
        let before = archive.clone();
        let maps = self.maps.clone();
        self.steps = 0;
        self.budget = (MAX_VALUES - archive.size()).min(MAX_READ_VALUES);
        self.bytes = MAX_READ_BYTES;
        let result = read(self, archive, &before);
        if result.is_err() {
            *archive = before;
            self.maps = maps;
        }
        result
    }

    /// `GetValueFromNameOrArray` in an object level, with `token_notfound`.
    fn find<'d>(&self, level: &Level<'d>, name: &str) -> Result<Option<Node<'d>>, String> {
        match level.get(name) {
            Some(v) => Ok(Some(v)),
            None if self.try_tolerate_missing_tokens => Ok(None),
            None => Err(format!("Cannot find '{name}'")),
        }
    }

    fn spend_bytes(&mut self, bytes: usize) -> Result<(), String> {
        self.bytes = self
            .bytes
            .checked_sub(bytes)
            .ok_or("the copies of templates hold too much text")?;
        Ok(())
    }

    fn spend(&mut self, values: usize) -> Result<(), String> {
        self.budget = self
            .budget
            .checked_sub(values)
            .ok_or("the archive model holds too many values")?;
        Ok(())
    }

    /// A copy of `value` with every object written by value copied too: the objects
    /// before the read come from `before`, those created by it from `archive`.
    fn instantiate(
        &mut self,
        archive: &mut Archive,
        before: &Archive,
        value: &Value,
        depth: usize,
    ) -> Result<Value, String> {
        if depth > MAX_DEPTH {
            return Err("the archive nests too deep".into());
        }
        self.spend(1)?;
        match value {
            Value::Text(t) => self.spend_bytes(t.len())?,
            Value::Container(c) => self.spend_bytes(c.type_name.len())?,
            Value::Shared(p) | Value::Raw(p) => self.spend_bytes(p.static_type.len())?,
            Value::Version(c, _) => self.spend_bytes(c.len())?,
            Value::Enum(m) => self.spend_bytes(m.mappings().iter().map(|(n, _)| n.len()).sum())?,
            _ => {}
        }
        Ok(match value {
            Value::Object(i) => Value::Object(self.instantiate_object(archive, before, *i, depth)?),
            Value::Container(c) => {
                let mut copy = c.clone();
                copy.items = Vec::with_capacity(c.items.len());
                for item in &c.items {
                    copy.items
                        .push(self.instantiate(archive, before, item, depth + 1)?);
                }
                Value::Container(copy)
            }
            v => v.clone(),
        })
    }

    fn instantiate_object(
        &mut self,
        archive: &mut Archive,
        before: &Archive,
        object: usize,
        depth: usize,
    ) -> Result<usize, String> {
        let source = before
            .objects
            .get(object)
            .or_else(|| archive.objects.get(object))
            .ok_or("a value refers to a missing object")?;
        let text = source.type_name.len()
            + source.registered.as_ref().map_or(0, String::len)
            + source.container_name.as_ref().map_or(0, String::len)
            + source.members.iter().map(|m| m.name.len()).sum::<usize>();
        self.spend(1)?;
        self.spend_bytes(text)?;
        let mut copy = ClassObject {
            members: Vec::new(),
            ..source.clone()
        };
        let members = source.members.clone();
        for m in members {
            let value = self.instantiate(archive, before, &m.value, depth + 1)?;
            copy.members.push(NameValue { value, ..m });
        }
        Ok(archive.add(copy))
    }

    /// The class that `CallConstructor(classname)` of a pointer to `static_type` creates.
    fn creator(
        &self,
        archive: &Archive,
        classname: &str,
        static_type: &str,
    ) -> Result<Creator, String> {
        let registered = |c: &ClassRegistration| Creator {
            object: c.object,
            constructor: c.archive_in_constructor,
            members: c.archive_in,
        };
        if self.factory.is_registered(classname) {
            return self.factory.creator(classname, true).map(registered);
        }
        let by_type = self.factory.class_of_type(static_type);
        if let Some(c) = by_type.filter(|c| c.can_create(true)) {
            return Ok(registered(c));
        }
        self.templates
            .iter()
            .copied()
            .find(|t| archive.objects[*t].type_name == static_type)
            .map(|object| Creator {
                object,
                constructor: true,
                members: true,
            })
            .ok_or_else(|| {
                format!("Cannot call CallConstructorDefault(). Class {classname} not registered, and is without default constructor.")
            })
    }

    /// `PutNewPointer`.
    fn put_new_pointer(&mut self, object: usize, id: u64) -> Result<(), String> {
        if self.maps.internal_id_ptr.contains_key(&id) {
            return Err(
                "Expected to create a new object from pointer, but was already created.".into(),
            );
        }
        self.maps.internal_id_ptr.insert(id, Some(object));
        Ok(())
    }

    /// `ArchiveInConstructor` or `ArchiveIn` of an object: that part of its members from
    /// the object level `level`.
    fn read_members(
        &mut self,
        archive: &mut Archive,
        before: &Archive,
        object: usize,
        part: Part,
        level: Node,
        depth: usize,
    ) -> Result<(), String> {
        let level = Level::new(level);
        let mut members = std::mem::take(&mut archive.objects[object].members);
        let mut result = Ok(());
        let (constructor, archived) =
            members.split_at_mut(archive.objects[object].constructor_members);
        for m in match part {
            Part::Constructor => constructor,
            Part::Archived => archived,
        } {
            result = self.read_member(archive, before, m, &level, depth + 1);
            if result.is_err() {
                break;
            }
        }
        archive.objects[object].members = members;
        result
    }

    fn read_member(
        &mut self,
        archive: &mut Archive,
        before: &Archive,
        member: &mut NameValue,
        level: &Level,
        depth: usize,
    ) -> Result<(), String> {
        if let Value::Version(class, _) = &member.value {
            if !self.use_versions
                || (self.cluster_class_versions && self.maps.class_versions.contains_key(class))
            {
                return Ok(());
            }
            // in_version: characters that XML and FMU names refuse become '_'.
            let token: String = class
                .chars()
                .map(|c| if "<> :".contains(c) { '_' } else { c })
                .collect();
            let name = format!("_version_{token}");
            let version = match self.find(level, &name)? {
                None => None,
                Some(node) => Some(
                    node.int()
                        .ok_or_else(|| format!("Invalid integer number after '{name}'"))?,
                ),
            };
            if self.cluster_class_versions {
                self.maps.class_versions.insert(class.clone(), version);
            }
            return Ok(());
        }
        match self.find(level, &member.name)? {
            Some(node) => self.read_value(
                archive,
                before,
                &mut member.value,
                &member.name,
                member.flags,
                node,
                depth,
            ),
            None => {
                missing(&mut member.value);
                Ok(())
            }
        }
    }

    /// `in(ChNameValue<T>)` of a value whose token `node` was found.
    #[allow(clippy::too_many_arguments)]
    fn read_value(
        &mut self,
        archive: &mut Archive,
        before: &Archive,
        value: &mut Value,
        name: &str,
        flags: u8,
        node: Node,
        depth: usize,
    ) -> Result<(), String> {
        if depth > MAX_DEPTH {
            return Err("the archive nests too deep".into());
        }
        self.steps += 1;
        if self.steps > MAX_STEPS {
            return Err("the archive read visits too many values".into());
        }
        let bad = |what: &str| Err(format!("{what} after '{name}'"));
        let shared = matches!(value, Value::Shared(_));
        match value {
            Value::Bool(b) => match node.flag() {
                Some(x) => *b = x,
                None => return bad("Invalid true/false flag"),
            },
            Value::Int(i) => match node.int() {
                Some(x) => *i = x,
                None => return bad("Invalid integer number"),
            },
            Value::Double(d) => match node.double() {
                Some(x) => *d = x,
                None => return bad("Invalid number"),
            },
            Value::Float(f) => match node.float() {
                Some(x) => *f = x,
                None => return bad("Invalid number"),
            },
            // static_cast<char> of an int keeps the low byte.
            Value::Char(c) => match node.char() {
                Some(x) => *c = x as i8,
                None => return bad("Invalid char code"),
            },
            Value::Unsigned(u) => match node.unsigned() {
                Some(x) => *u = x,
                None => return bad("Invalid unsigned integer number"),
            },
            Value::Text(s) => match node.text() {
                Some(x) => s.replace_range(.., x),
                None => return bad("Invalid string"),
            },
            Value::UnsignedLong(u) => match (node.unsigned_long(), node) {
                (Some(x), _) => *u = x,
                (None, Node::Xml(..)) => return bad("Invalid unsigned long integer number"),
                (None, _) => return bad("Invalid unsigned long number"),
            },
            Value::UnsignedLongLong(u) => match (node.unsigned_long_long(), node) {
                (Some(x), _) => *u = x,
                (None, Node::Xml(..)) => return bad("Invalid unsigned long long integer number"),
                (None, _) => return bad("Invalid unsigned long long number"),
            },
            Value::Enum(m) if matches!(node, Node::Binary(_)) => match node.int() {
                Some(x) => m.set_value_as_int(x),
                None => return bad("Invalid integer number"),
            },
            Value::Enum(m) => match node.text() {
                Some(x) => {
                    if !m.set_value_as_string(x) {
                        return Err(format!("Not recognized enum type '{x}'"));
                    }
                }
                None => return bad("Invalid string"),
            },
            // ChArchiveIn has no `in` for getter and setter pairs; VersionRead is read by
            // the members of a class.
            Value::GetSet(_) | Value::Version(..) => {}
            Value::Container(c) => {
                let Some(count) = node.count() else {
                    return bad("Invalid array [...]");
                };
                if c.fixed && count != c.items.len() {
                    return Err(format!(
                        "Size of [] saved array does not match size of receiver array {name}."
                    ));
                }
                let element = match (&c.item, c.items.first()) {
                    (Some(item), _) => item.as_ref().clone(),
                    (None, Some(first)) => first.clone(),
                    (None, None) if count == 0 => Value::Bool(false),
                    (None, None) => {
                        return Err(format!("the container '{name}' has no item to read into"))
                    }
                };
                if count > self.budget {
                    return Err("the archive model holds too many values".into());
                }
                let level = Level::new(node);
                let mut read = Vec::with_capacity(count);
                for k in 0..count {
                    let mut item = self.instantiate(archive, before, &element, depth + 1)?;
                    let name = k.to_string();
                    let node = match node {
                        Node::Json(Json::Array(items)) => items.get(k).map(Node::Json),
                        _ => self.find(&level, &name)?,
                    };
                    match node {
                        Some(node) => {
                            self.read_value(archive, before, &mut item, &name, 0, node, depth + 1)?
                        }
                        None => missing(&mut item),
                    }
                    read.push(item);
                }
                c.items = merge_keys(archive, &c.type_name, read);
            }
            Value::Object(i) => {
                if !node.is_object() {
                    return bad("Invalid object {...}");
                }
                // ChArchiveInXML reads the ID of an object that is not tracked too.
                let tracked = flags & super::model::NVP_TRACK_OBJECT != 0;
                if tracked || matches!(node, Node::Xml(..)) {
                    let id = node.object_id(name)?;
                    if tracked {
                        self.put_new_pointer(*i, id)?;
                    }
                }
                let class = self.factory.class_of_type(&archive.objects[*i].type_name);
                if class.is_none_or(|c| c.archive_in) {
                    self.read_members(archive, before, *i, Part::Archived, node, depth)?;
                }
            }
            Value::Shared(p) | Value::Raw(p) => {
                if !node.is_object() {
                    return bad("Invalid object {...}");
                }
                let polymorphic = self.factory.class_of_type(&p.static_type).map_or_else(
                    || self.abstract_types.contains(&p.static_type),
                    |c| c.polymorphic,
                );
                let Tags {
                    classname,
                    ref_id,
                    ext_id,
                    obj_id,
                } = node.tags(name, polymorphic)?;
                let classname = classname.to_owned();
                if let Some(obj_id) = obj_id {
                    let creator = self.creator(archive, &classname, &p.static_type)?;
                    let created =
                        self.instantiate_object(archive, before, creator.object, depth)?;
                    let mut read = |reader: &mut Self, part: Part, reads: bool| {
                        if reads {
                            reader.read_members(archive, before, created, part, node, depth)
                        } else {
                            Ok(())
                        }
                    };
                    read(self, Part::Constructor, creator.constructor)?;
                    let external = self.maps.external_id_ptr.get(&obj_id).copied();
                    match external {
                        Some(e) if self.on_external_conflict_rebind => {
                            // The data is read anyway to keep the document in step; the new
                            // object is dropped.
                            read(self, Part::Archived, creator.members)?;
                            p.target = Some(e);
                            self.maps.counter_external_conflict_rebind += 1;
                            if shared {
                                self.maps.shared_ptr_map.entry(e).or_insert(classname);
                            }
                        }
                        _ => {
                            self.put_new_pointer(created, obj_id)?;
                            read(self, Part::Archived, creator.members)?;
                            p.target = Some(created);
                            if shared {
                                self.maps.shared_ptr_map.insert(created, classname);
                            }
                        }
                    }
                } else {
                    // `(int)` of the ID, as the compiled messages print it.
                    let binary = matches!(node, Node::Binary(_));
                    match (ref_id.unwrap_or(0), ext_id.unwrap_or(0)) {
                        (0, 0) => p.target = None,
                        (0, e) => {
                            p.target =
                                Some(*self.maps.external_id_ptr.get(&e).ok_or_else(|| {
                                    let e = e as i32;
                                    if binary {
                                        format!("In object '{name}' the external reference ID {e} cannot be rebuilt.")
                                    } else {
                                        format!("In object '{name}' the _external_ID {e} is not valid.")
                                    }
                                })?);
                        }
                        (r, _) => {
                            p.target = match self.maps.internal_id_ptr.get(&r) {
                                Some(t) => *t,
                                None => Some(*self.maps.external_id_ptr.get(&r).ok_or_else(|| {
                                    let token = if binary { "reference ID" } else { "_reference_ID" };
                                    format!("In object '{name}' the {token} {} is not a valid number.", r as i32)
                                })?),
                            };
                        }
                    }
                    if shared {
                        if let Some(t) = p.target {
                            self.maps.shared_ptr_map.entry(t).or_insert(classname);
                        }
                    }
                }
            }
        }
        Ok(())
    }
}

/// The order of two scalar keys: `std::less` of the C++ type (a string compares its
/// bytes as unsigned characters, as `std::char_traits<char>`). None for other values.
fn key_order(a: &Value, b: &Value) -> Option<Ordering> {
    match (a, b) {
        (Value::Bool(x), Value::Bool(y)) => Some(x.cmp(y)),
        (Value::Int(x), Value::Int(y)) => Some(x.cmp(y)),
        (Value::Char(x), Value::Char(y)) => Some(x.cmp(y)),
        (Value::Unsigned(x), Value::Unsigned(y)) => Some(x.cmp(y)),
        (Value::UnsignedLong(x), Value::UnsignedLong(y))
        | (Value::UnsignedLongLong(x), Value::UnsignedLongLong(y)) => Some(x.cmp(y)),
        (Value::Double(x), Value::Double(y)) => x.partial_cmp(y),
        (Value::Float(x), Value::Float(y)) => x.partial_cmp(y),
        (Value::Text(x), Value::Text(y)) => Some(x.as_bytes().cmp(y.as_bytes())),
        (Value::Enum(x), Value::Enum(y)) => Some(x.value_as_int().cmp(&y.value_as_int())),
        _ => None,
    }
}

/// The container items as the C++ container holds them after `ChArchiveIn::in`: see the
/// module documentation. Items whose keys do not compare keep the order of the document.
fn merge_keys(archive: &Archive, type_name: &str, items: Vec<Value>) -> Vec<Value> {
    let sorted = type_name.starts_with("St3map");
    let unordered_map = type_name.starts_with("St13unordered_map");
    if !(sorted || unordered_map || type_name.starts_with("St13unordered_set")) {
        return items;
    }
    let key = |v: &Value| -> Option<Value> {
        if sorted || unordered_map {
            let Value::Object(i) = v else { return None };
            archive.objects[*i]
                .members
                .iter()
                .find(|m| m.name == "first")
                .map(|m| m.value.clone())
        } else {
            Some(v.clone())
        }
    };
    let keys: Vec<Option<Value>> = items.iter().map(key).collect();
    if keys.iter().any(Option::is_none)
        || keys
            .iter()
            .flatten()
            .any(|k| key_order(k, k) != Some(Ordering::Equal))
    {
        return items;
    }
    let keys: Vec<Value> = keys.into_iter().flatten().collect();
    let order = |a: &usize, b: &usize| key_order(&keys[*a], &keys[*b]).unwrap_or(Ordering::Equal);
    // Runs of equal keys, by a stable sort: (first place, place of the item kept).
    let mut by_key: Vec<usize> = (0..items.len()).collect();
    by_key.sort_by(order);
    let mut runs: Vec<(usize, usize)> = Vec::new();
    for k in by_key {
        match runs.last_mut() {
            Some(run) if order(&run.0, &k) == Ordering::Equal => {
                // operator[] assigns the value of a repeated key; insert keeps the first.
                if sorted || unordered_map {
                    run.1 = k;
                }
            }
            _ => runs.push((k, k)),
        }
    }
    if !sorted {
        runs.sort_by_key(|run| run.0);
    }
    let mut items: Vec<Option<Value>> = items.into_iter().map(Some).collect();
    runs.into_iter()
        .filter_map(|(_, kept)| items[kept].take())
        .collect()
}

/// The document of a `ChArchiveInJSON`, a `ChArchiveInXML` or a `ChArchiveInBinary`, the
/// last with the width of `unsigned long` where it was written: at most [MAX_DOCUMENT]
/// bytes.
#[derive(Clone, Copy, Debug)]
pub enum Source<'a> {
    Json(&'a str),
    Xml(&'a str),
    Binary(&'a [u8], LongWidth),
}

/// Parse a document and read from its top level. Also returns how many bytes of a stream
/// were taken (0 for a text).
fn with_level<T>(
    source: Source,
    read: impl FnOnce(Node) -> Result<T, String>,
) -> Result<(T, usize), String> {
    let size = match source {
        Source::Json(text) | Source::Xml(text) => text.len(),
        Source::Binary(bytes, _) => bytes.len(),
    };
    if size > MAX_DOCUMENT {
        return Err("the document is over 1 MiB".into());
    }
    match source {
        Source::Json(text) => {
            let document =
                Json::parse_keep_duplicates(text).ok_or("ERROR: the file has bad JSON syntax")?;
            if !matches!(document, Json::Object(_)) {
                return Err("ERROR: the file is not a valid JSON document".into());
            }
            Ok((read(Node::Json(&document))?, 0))
        }
        Source::Xml(text) => {
            let document = Document::parse(text.as_bytes())
                .map_err(|e| format!("XML parsing error: {} at: \n{}", e.what, e.line))?;
            if document.child_count(0) == 0 {
                return Err("The file is not a valid XML document".into());
            }
            Ok((read(Node::Xml(&document, 0))?, 0))
        }
        Source::Binary(bytes, long) => {
            let stream = RefCell::new(BinaryReader::new(bytes, long));
            let value = read(Node::Binary(&stream))?;
            let left = stream.borrow().remaining();
            Ok((value, size - left))
        }
    }
}

/// The class that a pointer creates: the object that is copied, and whether
/// `ArchiveInConstructor` and `ArchiveIn` read it.
struct Creator {
    object: usize,
    constructor: bool,
    members: bool,
}

/// The two parts of [ClassObject::members].
#[derive(Clone, Copy)]
enum Part {
    /// The constructor parameters (`ArchiveInConstructor`).
    Constructor,
    /// The other members (`ArchiveIn`).
    Archived,
}

/// A tolerated missing token: standard containers are cleared before the lookup, the
/// rest keeps its value.
fn missing(value: &mut Value) {
    if let Value::Container(c) = value {
        if !c.fixed {
            c.items.clear();
        }
    }
}

/// A token of a document: a JSON value, an XML element, or the next bytes of a stream.
#[derive(Clone, Copy)]
enum Node<'d> {
    Json(&'d Json),
    Xml(&'d Document, u32),
    Binary(&'d RefCell<BinaryReader<'d>>),
}

/// What stands before the members of a pointed object: its class name and one ID (a
/// document can have both a reference and an external ID).
struct Tags<'d> {
    classname: &'d str,
    ref_id: Option<u64>,
    ext_id: Option<u64>,
    /// Set when there is no other ID: the object follows.
    obj_id: Option<u64>,
}

/// A text as the C string that `value()` of rapidxml is read as.
fn c_string(text: &[u8]) -> &[u8] {
    let end = text.iter().position(|c| *c == 0).unwrap_or(text.len());
    &text[..end]
}

/// `!strncmp(value, flag, value_size)`.
fn is_flag(value: &[u8], flag: &[u8]) -> bool {
    let at = |text: &[u8], k: usize| text.get(k).copied().unwrap_or(0);
    // The NUL that ends the flag is compared too; strings equal up to a NUL are equal.
    let n = value.len().min(flag.len() + 1);
    (0..n).all(|k| at(value, k) == at(flag, k))
}

impl<'d> Node<'d> {
    fn find(self, name: &str) -> Option<Self> {
        match self {
            Node::Json(j) => j.get(name).map(Node::Json),
            Node::Xml(d, k) => d.first_node(k, name.as_bytes()).map(|k| Node::Xml(d, k)),
            // The stream has no names: the next value is the one asked for.
            Node::Binary(_) => Some(self),
        }
    }

    fn is_object(self) -> bool {
        !matches!(self, Node::Json(j) if !matches!(j, Json::Object(_)))
    }

    /// The count of items of a container.
    fn count(self) -> Option<usize> {
        match self {
            Node::Json(Json::Array(items)) => Some(items.len()),
            Node::Json(_) => None,
            Node::Xml(d, k) => Some(d.child_count(k)),
            Node::Binary(b) => usize::try_from(b.borrow_mut().u64()?).ok(),
        }
    }

    fn flag(self) -> Option<bool> {
        match self {
            Node::Json(j) => j.as_bool(),
            Node::Xml(d, k) if is_flag(d.value(k), b"true") => Some(true),
            Node::Xml(d, k) if is_flag(d.value(k), b"false") => Some(false),
            Node::Xml(..) => None,
            Node::Binary(b) => b.borrow_mut().bool(),
        }
    }

    /// The code of a char: an int of a text, one byte of a stream.
    fn char(self) -> Option<i32> {
        match self {
            Node::Binary(b) => b.borrow_mut().char().map(i32::from),
            _ => self.int(),
        }
    }

    /// RapidJSON `IsInt()`, or `std::stoi`.
    fn int(self) -> Option<i32> {
        match self {
            Node::Json(Json::Int(x)) => i32::try_from(*x).ok(),
            Node::Json(_) => None,
            Node::Xml(d, k) => stoi(c_string(d.value(k))),
            Node::Binary(b) => b.borrow_mut().i32(),
        }
    }

    /// RapidJSON `IsUint()`, or the low half of `std::stoul`.
    fn unsigned(self) -> Option<u32> {
        match self {
            Node::Json(Json::Int(x)) => u32::try_from(*x).ok(),
            Node::Json(_) => None,
            Node::Xml(d, k) => stoull(c_string(d.value(k))).map(|x| x as u32),
            Node::Binary(b) => b.borrow_mut().u32(),
        }
    }

    /// RapidJSON `IsUint64()`, or `std::stoull`.
    fn unsigned_long(self) -> Option<u64> {
        match self {
            Node::Json(j) => uint64(j),
            Node::Xml(d, k) => stoull(c_string(d.value(k))),
            Node::Binary(b) => b.borrow_mut().ulong(),
        }
    }

    fn unsigned_long_long(self) -> Option<u64> {
        match self {
            Node::Binary(b) => b.borrow_mut().u64(),
            _ => self.unsigned_long(),
        }
    }

    fn double(self) -> Option<f64> {
        match self {
            Node::Json(j) => j.as_f64(),
            Node::Xml(d, k) => from_chars_f64(d.value(k)),
            Node::Binary(b) => b.borrow_mut().u64().map(f64::from_bits),
        }
    }

    fn float(self) -> Option<f32> {
        match self {
            Node::Json(j) => j.as_f64().map(|x| x as f32),
            Node::Xml(d, k) => from_chars_f32(d.value(k)),
            Node::Binary(b) => b.borrow_mut().u32().map(f32::from_bits),
        }
    }

    fn text(self) -> Option<&'d str> {
        match self {
            Node::Json(j) => j.as_str(),
            Node::Xml(d, k) => std::str::from_utf8(c_string(d.value(k))).ok(),
            Node::Binary(b) => b.borrow_mut().string(),
        }
    }

    /// The class name and the IDs of a pointer. The `_type` of a class that is not
    /// polymorphic is not read.
    fn tags(self, name: &str, polymorphic: bool) -> Result<Tags<'d>, String> {
        let mut tags = Tags {
            classname: "",
            ref_id: None,
            ext_id: None,
            obj_id: None,
        };
        if let Node::Binary(b) = self {
            let mut b = b.borrow_mut();
            let bad = || format!("Invalid pointer tag after '{name}'");
            let mut tag = b.string().ok_or_else(bad)?;
            if tag == "typ" {
                tags.classname = b.string().ok_or_else(bad)?;
                tag = b.string().ok_or_else(bad)?;
            }
            let id = match tag {
                "rID" => &mut tags.ref_id,
                "eID" => &mut tags.ext_id,
                "oID" => &mut tags.obj_id,
                _ => return Err(bad()),
            };
            *id = Some(b.u64().ok_or_else(bad)?);
            return Ok(tags);
        }
        if polymorphic {
            tags.classname = self.class_name(name)?.unwrap_or_default();
        }
        tags.ref_id = self.id("_reference_ID", name)?;
        tags.ext_id = self.id("_external_ID", name)?;
        if tags.ref_id.is_none() && tags.ext_id.is_none() {
            tags.obj_id = Some(self.object_id(name)?);
        }
        Ok(tags)
    }

    /// `_type` of the token `name`.
    fn class_name(self, name: &str) -> Result<Option<&'d str>, String> {
        let text = match self {
            Node::Json(j) => j.get("_type").map(Json::as_str),
            Node::Xml(d, k) => d
                .first_attribute(k, b"_type")
                .map(|t| std::str::from_utf8(c_string(t)).ok()),
            Node::Binary(_) => None,
        };
        text.map(|t| t.ok_or_else(|| format!("Invalid string after '{name}'")))
            .transpose()
    }

    /// The ID `key` of the token `name`.
    fn id(self, key: &str, name: &str) -> Result<Option<u64>, String> {
        match self {
            Node::Json(j) => j
                .get(key)
                .map(|v| uint64(v).ok_or_else(|| format!("Wrong {key} for entry: '{name}'")))
                .transpose(),
            Node::Xml(d, k) => d
                .first_attribute(k, key.as_bytes())
                .map(|v| stoull(c_string(v)).ok_or_else(|| format!("Invalid {key} in '{name}'")))
                .transpose(),
            Node::Binary(_) => Ok(None),
        }
    }

    /// `_object_ID`: an error when a JSON object has none, 0 when an XML element has none.
    /// A stream has the class name and the ID of a tracked object.
    fn object_id(self, name: &str) -> Result<u64, String> {
        if let Node::Binary(_) = self {
            return self
                .tags(name, false)?
                .obj_id
                .ok_or_else(|| format!("Missing object ID for entry: '{name}'"));
        }
        match (self.id("_object_ID", name)?, self) {
            (Some(id), _) => Ok(id),
            (None, Node::Xml(..)) => Ok(0),
            (None, _) => Err(format!("Missing _object_ID for entry: '{name}'")),
        }
    }
}

/// Fewest tokens of a level that are found with an index.
const INDEXED: usize = 32;

/// An object, or an XML element whose children are looked up by name. The first token of
/// a name counts; a large level has an index, so that a hostile document with many
/// members or items takes no quadratic time.
struct Level<'d> {
    node: Node<'d>,
    index: Option<HashMap<&'d [u8], Node<'d>>>,
}

impl<'d> Level<'d> {
    fn new(node: Node<'d>) -> Self {
        let mut index = HashMap::new();
        match node {
            Node::Json(Json::Object(fields)) if fields.len() >= INDEXED => {
                for (name, value) in fields {
                    index.entry(name.as_bytes()).or_insert(Node::Json(value));
                }
            }
            Node::Xml(d, k) if d.child_count(k) >= INDEXED => {
                for child in d.children(k) {
                    index.entry(d.name(child)).or_insert(Node::Xml(d, child));
                }
            }
            _ => return Self { node, index: None },
        }
        let index = Some(index);
        Self { node, index }
    }

    fn get(&self, name: &str) -> Option<Node<'d>> {
        match &self.index {
            Some(index) => index.get(name.as_bytes()).copied(),
            None => self.node.find(name),
        }
    }
}

/// RapidJSON `IsUint64()`.
fn uint64(node: &Json) -> Option<u64> {
    match node {
        Json::Int(x) => u64::try_from(*x).ok(),
        Json::UInt(x) => Some(*x),
        _ => None,
    }
}
