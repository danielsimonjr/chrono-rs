// Copyright (c) 2014 projectchrono.org. BSD license, see LICENSE.
//! `ChArchiveOutJSON` of `chrono/serialization/ChArchiveJSON.h` over the archive
//! [model](super::model), with the exact text of the compiled class: one item per line,
//! indented by one tab per level, `"name"\t: value`, objects and arrays with their
//! brackets on a line of their own. A `bool` is `true` or `false`, a `char` its number,
//! an enum its name, a pointer an object with `_type` (a registered class), and
//! `_object_ID` and the members, or `_reference_ID`, or `_external_ID`.
//!
//! Real numbers have the shortest text that reads back exactly, or six significant
//! digits (`full_precision` false).
//!
//! The compiled class writes text that no JSON reader takes in two cases, which
//! [ArchiveOutJson::compiled_quirks] reproduces: a string or a name with a quote, a
//! backslash or a control character is written as it is (ChArchiveJSON.cpp:117), here
//! escaped as JSON; a real number that is not finite is written as `inf` or `nan`
//! (ChArchiveJSON.cpp:77), here an error.

use super::model::{Archive, ArchiveOut, ClassObject, NameValue, Sink, Value};
use crate::{cxx_text, json};

/// Largest text that one archive writes, bytes, with the closing bracket.
pub const MAX_TEXT: usize = 8 << 20;

/// What [ArchiveOutJson::finish] appends: the destructor of the C++ class.
const CLOSING: &str = "\n}\n";

/// `ChArchiveOutJSON` writing into a string.
#[derive(Clone, Debug)]
pub struct ArchiveOutJson {
    /// The pointer bookkeeping and settings (versions are written by default).
    pub archive: ArchiveOut,
    /// The `full_precision` argument of the constructor (default true).
    pub full_precision: bool,
    /// Write strings without escapes and numbers that are not finite, as compiled.
    pub compiled_quirks: bool,
    text: String,
    items: usize,
}

impl Default for ArchiveOutJson {
    fn default() -> Self {
        Self::new(true)
    }
}

/// One level of brackets: `nitems` and `is_array` of the C++ class.
#[derive(Clone, Copy)]
struct Level {
    items: usize,
    array: bool,
}

struct Head<'a> {
    text: &'a mut String,
    levels: Vec<Level>,
    full_precision: bool,
    quirks: bool,
}

impl ArchiveOutJson {
    /// `ChArchiveOutJSON(stream, full_precision)`: the text starts with its bracket.
    pub fn new(full_precision: bool) -> Self {
        Self {
            archive: ArchiveOut::new(),
            full_precision,
            compiled_quirks: false,
            text: "{ ".into(),
            items: 0,
        }
    }

    /// `archive_out << CHNVP(value, name)`. After an error the text and the pointer
    /// maps are those from before the call.
    pub fn write(&mut self, archive: &Archive, value: &NameValue) -> Result<(), String> {
        let (before, length) = (self.archive.clone(), self.text.len());
        let mut head = Head {
            text: &mut self.text,
            levels: vec![Level {
                items: self.items,
                array: false,
            }],
            full_precision: self.full_precision,
            quirks: self.compiled_quirks,
        };
        let result = self
            .archive
            .write(archive, &mut head, value)
            .and_then(|()| head.check());
        let items = head.levels[0].items;
        match result {
            Ok(()) => self.items = items,
            Err(_) => {
                self.archive = before;
                self.text.truncate(length);
            }
        }
        result
    }

    /// The text of the closed archive (`~ChArchiveOutJSON()` writes the last bracket).
    pub fn finish(mut self) -> String {
        self.text.push_str(CLOSING);
        self.text
    }
}

impl Head<'_> {
    fn check(&self) -> Result<(), String> {
        if self.text.len() + CLOSING.len() > MAX_TEXT {
            Err("the JSON archive is too long".into())
        } else {
            Ok(())
        }
    }

    /// `indent()`: one tab per level.
    fn indent(&mut self) {
        for _ in 0..self.levels.len() {
            self.text.push('\t');
        }
    }

    /// `comma_cr()`: a comma after an item before, and a new line.
    fn comma_cr(&mut self) {
        if self.top().items > 0 {
            self.text.push(',');
        }
        self.text.push('\n');
    }

    fn top(&mut self) -> &mut Level {
        // The level of the document is never popped.
        self.levels.last_mut().expect("the document level")
    }

    fn string(&mut self, text: &str) {
        if self.quirks {
            self.text.push('"');
            self.text.push_str(text);
            self.text.push('"');
        } else {
            json::write_string(text, self.text);
        }
    }

    /// The indented name of an item; the items of an array have none.
    fn name(&mut self, name: &str) {
        self.indent();
        self.string(name);
        self.text.push_str("\t: ");
    }

    fn real(&self, value: f64, shortest: String) -> Result<String, String> {
        if !value.is_finite() && !self.quirks {
            return Err("a number that is not finite has no JSON text".into());
        }
        Ok(if self.full_precision {
            shortest
        } else {
            cxx_text::general(value, 6)
        })
    }

    fn open(&mut self, bracket: &str, array: bool) {
        self.indent();
        self.text.push_str(bracket);
        self.levels.push(Level { items: 0, array });
    }

    fn close(&mut self, bracket: char) {
        self.levels.pop();
        self.text.push('\n');
        self.indent();
        self.text.push(bracket);
        self.top().items += 1;
    }

    /// An item of the archive's own, such as `_object_ID`.
    fn own(&mut self, name: &str, value: &str) {
        self.comma_cr();
        self.name(name);
        self.text.push_str(value);
        self.top().items += 1;
    }

    fn begin(&mut self, name: &str, bracket: &str) {
        self.comma_cr();
        if !self.top().array {
            self.name(name);
            self.text.push('\n');
        }
        self.open(bracket, false);
    }
}

impl Sink for Head<'_> {
    fn scalar(&mut self, nv: &NameValue) -> Result<(), String> {
        let mut quoted = None;
        let value = match &nv.value {
            Value::Bool(b) => b.to_string(),
            Value::Int(i) => i.to_string(),
            Value::Double(x) => self.real(*x, cxx_text::shortest(*x))?,
            Value::Float(x) => self.real(f64::from(*x), cxx_text::shortest_f32(*x))?,
            Value::Char(c) => c.to_string(),
            Value::Unsigned(u) => u.to_string(),
            Value::UnsignedLong(u) | Value::UnsignedLongLong(u) => u.to_string(),
            Value::Text(s) => {
                quoted = Some(s.clone());
                String::new()
            }
            Value::Enum(e) => {
                quoted = Some(e.value_as_string());
                String::new()
            }
            // The base class ignores getter and setter pairs (`using ChArchiveOut::out`).
            _ => return Ok(()),
        };
        self.comma_cr();
        if self.top().array {
            self.indent();
        } else {
            self.name(&nv.name);
        }
        match quoted {
            Some(text) => self.string(&text),
            None => self.text.push_str(&value),
        }
        self.top().items += 1;
        self.check()
    }

    fn begin_object(
        &mut self,
        nv: &NameValue,
        _index: usize,
        _object: &ClassObject,
        tracked: bool,
        id: i64,
    ) -> Result<bool, String> {
        self.begin(&nv.name, "{");
        if tracked {
            // The ID is a size_t: the ID of a tag wraps.
            self.own("_object_ID", &(id as u64).to_string());
        }
        self.check()?;
        Ok(true)
    }

    fn end_object(&mut self) {
        self.close('}');
    }

    fn begin_ref(
        &mut self,
        nv: &NameValue,
        _index: Option<usize>,
        object: Option<&ClassObject>,
        already: bool,
        id: i64,
        external: usize,
    ) -> Result<bool, String> {
        self.begin(&nv.name, "{ ");
        let registered = object.map_or("", ClassObject::registered_name);
        if !registered.is_empty() {
            self.comma_cr();
            self.name("_type");
            self.string(registered);
            self.top().items += 1;
        }
        self.check()?;
        if !already {
            self.own("_object_ID", &(id as u64).to_string());
            return Ok(true);
        }
        if id != 0 || object.is_none() {
            self.own("_reference_ID", &(id as u64).to_string());
        }
        if external != 0 {
            self.own("_external_ID", &external.to_string());
        }
        self.close('}');
        Ok(false)
    }

    fn end_ref(&mut self) {
        self.close('}');
    }

    fn takes_constructor_parameters(&self) -> bool {
        true
    }

    fn array_pre(&mut self, nv: &NameValue, _size: usize) {
        self.comma_cr();
        if !self.top().array {
            self.name(&nv.name);
        }
        self.text.push('\n');
        self.open("[ ", true);
    }

    fn array_end(&mut self, _nv: &NameValue, _size: usize) {
        self.close(']');
    }
}
