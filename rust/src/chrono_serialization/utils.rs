// Copyright (c) 2014 projectchrono.org. BSD license, see LICENSE.
//! ChArchivePointerMap and ChArchiveSetUniqueTags of
//! `chrono/serialization/ChArchiveUtils.h`: archive heads that walk an object like a
//! serialization and collect, or set, the `GetTag()` values of the objects they meet.

use super::model::{Archive, ArchiveOut, ClassObject, NameValue, Sink, Value};
use std::collections::HashMap;

/// `ChArchivePointerMap`: the tags of the objects with a `GetTag()` other than -1.
#[derive(Clone, Debug)]
pub struct PointerMap {
    /// `process_objects_byval` (default false): objects written by value count.
    pub process_objects_byval: bool,
    /// `process_objects_byref` (default true): pointed objects count, the first time.
    pub process_objects_byref: bool,
    /// `build_map_id_ptr` (default true).
    pub build_map_id_ptr: bool,
    /// `build_map_ptr_id` (default true).
    pub build_map_ptr_id: bool,
    /// `pointer_map_id_ptr`: tag to object; a later object with the same tag wins.
    pub id_to_object: HashMap<usize, usize>,
    /// `pointer_map_ptr_id`: object to tag.
    pub object_to_id: HashMap<usize, usize>,
    /// `shared_ptr_map`: the objects reached through a `std::shared_ptr`, with the
    /// registered class name.
    pub shared: HashMap<usize, String>,
    archive: ArchiveOut,
}

impl Default for PointerMap {
    fn default() -> Self {
        Self::new()
    }
}

impl PointerMap {
    /// `ChArchivePointerMap()`.
    pub fn new() -> Self {
        Self {
            process_objects_byval: false,
            process_objects_byref: true,
            build_map_id_ptr: true,
            build_map_ptr_id: true,
            id_to_object: HashMap::new(),
            object_to_id: HashMap::new(),
            shared: HashMap::new(),
            archive: ArchiveOut::new(),
        }
    }

    /// `pointer_map << CHNVP(value, name)`: walk the value and add to the maps.
    pub fn write(&mut self, archive: &Archive, value: &NameValue) -> Result<(), String> {
        let mut bookkeeping = std::mem::take(&mut self.archive);
        let result = bookkeeping.write(archive, self, value);
        self.archive = bookkeeping;
        result
    }

    fn record(&mut self, index: usize, object: &ClassObject) {
        // CallGetTag returns an int that the maps store as size_t; -1 is skipped.
        if let Some(tag) = object.tag.filter(|t| *t != -1) {
            let tag = tag as usize;
            if self.build_map_id_ptr {
                self.id_to_object.insert(tag, index);
            }
            if self.build_map_ptr_id {
                self.object_to_id.insert(index, tag);
            }
        }
    }
}

impl Sink for PointerMap {
    fn scalar(&mut self, _value: &NameValue) -> Result<(), String> {
        Ok(())
    }

    fn begin_object(
        &mut self,
        _nv: &NameValue,
        index: usize,
        object: &ClassObject,
        _tracked: bool,
        _id: i64,
    ) -> Result<bool, String> {
        if self.process_objects_byval {
            self.record(index, object);
        }
        Ok(true)
    }

    fn begin_ref(
        &mut self,
        nv: &NameValue,
        index: Option<usize>,
        object: Option<&ClassObject>,
        already: bool,
        _id: i64,
        _external: usize,
    ) -> Result<bool, String> {
        let (Some(index), Some(object)) = (index, object) else {
            return Ok(false);
        };
        if already {
            return Ok(false);
        }
        if self.process_objects_byref && object.tag.is_some_and(|t| t != -1) {
            self.record(index, object);
            if matches!(nv.value, Value::Shared(_)) {
                self.shared
                    .entry(index)
                    .or_insert_with(|| object.registered_name().to_owned());
            }
        }
        Ok(true)
    }

    fn array_pre(&mut self, _value: &NameValue, _size: usize) {}

    fn array_end(&mut self, _value: &NameValue, _size: usize) {}
}

/// `ChArchiveSetUniqueTags`: give the objects with `GetTag()` and `SetTag()` unique tags,
/// in the order of the walk.
#[derive(Clone, Debug)]
pub struct SetUniqueTags {
    /// `currentID`: the next tag (default 1).
    pub current_id: i32,
    /// `process_objects_byval` (default true).
    pub process_objects_byval: bool,
    /// `process_objects_byref` (default true). The compiled `out_ref` tests
    /// `process_objects_byval` instead (ChArchiveUtils.h:154); with `compiled_quirks`
    /// this flag has no effect.
    pub process_objects_byref: bool,
    /// `skip_already_tagged` (default true): keep a tag other than -1.
    pub skip_already_tagged: bool,
    /// Reproduce the compiled `out_ref`, which tests `process_objects_byval`.
    pub compiled_quirks: bool,
    visits: Vec<usize>,
}

impl SetUniqueTags {
    /// `ChArchiveSetUniqueTags(starting_ID)`.
    pub fn new(starting_id: i32) -> Self {
        Self {
            current_id: starting_id,
            process_objects_byval: true,
            process_objects_byref: true,
            skip_already_tagged: true,
            compiled_quirks: false,
            visits: Vec::new(),
        }
    }

    /// `set_tags << CHNVP(value, name)`: walk the value and set the tags of the objects
    /// of `archive`. An error leaves the tags unchanged.
    pub fn write(&mut self, archive: &mut Archive, value: &NameValue) -> Result<(), String> {
        self.visits.clear();
        let mut bookkeeping = ArchiveOut::new();
        bookkeeping.write(archive, self, value)?;
        let mut next = self.current_id;
        let mut tags: Vec<Option<i32>> = archive.objects.iter().map(|o| o.tag).collect();
        for &i in &self.visits {
            if !(self.skip_already_tagged && tags[i] != Some(-1)) {
                tags[i] = Some(next);
                next = next.checked_add(1).ok_or("the tags overflow")?;
            }
        }
        for (object, tag) in archive.objects.iter_mut().zip(tags) {
            object.tag = tag;
        }
        self.current_id = next;
        Ok(())
    }
}

impl Sink for SetUniqueTags {
    fn scalar(&mut self, _value: &NameValue) -> Result<(), String> {
        Ok(())
    }

    fn begin_object(
        &mut self,
        _nv: &NameValue,
        index: usize,
        object: &ClassObject,
        _tracked: bool,
        _id: i64,
    ) -> Result<bool, String> {
        if self.process_objects_byval && object.has_set_tag() && object.has_get_tag() {
            self.visits.push(index);
        }
        Ok(true)
    }

    fn begin_ref(
        &mut self,
        _nv: &NameValue,
        index: Option<usize>,
        object: Option<&ClassObject>,
        already: bool,
        _id: i64,
        _external: usize,
    ) -> Result<bool, String> {
        let (Some(index), Some(object)) = (index, object) else {
            return Ok(false);
        };
        if already {
            return Ok(false);
        }
        let process = if self.compiled_quirks {
            self.process_objects_byval
        } else {
            self.process_objects_byref
        };
        if process && object.has_set_tag() && object.has_get_tag() {
            self.visits.push(index);
        }
        Ok(true)
    }

    fn array_pre(&mut self, _value: &NameValue, _size: usize) {}

    fn array_end(&mut self, _value: &NameValue, _size: usize) {}
}
