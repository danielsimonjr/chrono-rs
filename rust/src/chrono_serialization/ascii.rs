// Copyright (c) 2014 projectchrono.org. BSD license, see LICENSE.
//! ChArchiveOutASCII of `chrono/serialization/ChArchiveASCII.h`: the human-readable dump
//! of an archive, with the exact text of the compiled class. Each value is a line,
//! indented by one tab per level: the name, a tab and the value (`double` and `float`
//! with six significant digits, as `std::ostream` prints them, a `bool` as 1 or 0, a
//! `char` as its character, strings and enum names in double quotes). Objects print
//! `name  [typeid]`, pointers `name-> [registered name] (registered type)` or
//! `name-> [typeid]` with `ID=` and `external_ID=`, containers `name  container of N
//! items, [typeid]` and their items between `[ ` and `] ` lines.

use super::model::{Archive, ArchiveOut, ClassObject, NameValue, Sink, Value};
use crate::cxx_text;

/// Largest text that one dump writes, bytes.
pub const MAX_TEXT: usize = 8 << 20;

/// `ChArchiveOutASCII` writing into a string.
#[derive(Clone, Debug)]
pub struct ArchiveOutAscii {
    /// The pointer bookkeeping and settings; `use_versions` starts false, as the
    /// constructor of the C++ class sets it.
    pub archive: ArchiveOut,
    /// `SetSuppressNames`: values without their names (a `char` keeps its name, as in the
    /// compiled class).
    pub suppress_names: bool,
    text: String,
    tablevel: usize,
}

impl Default for ArchiveOutAscii {
    fn default() -> Self {
        Self::new()
    }
}

struct Head<'a> {
    text: &'a mut String,
    tablevel: &'a mut usize,
    suppress_names: bool,
    use_versions: bool,
}

impl ArchiveOutAscii {
    /// `ChArchiveOutASCII(stream)`: no versions, names written.
    pub fn new() -> Self {
        let mut archive = ArchiveOut::new();
        archive.use_versions = false;
        Self {
            archive,
            suppress_names: false,
            text: String::new(),
            tablevel: 0,
        }
    }

    /// `SetSuppressNames(msu)`.
    pub fn set_suppress_names(&mut self, suppress: bool) {
        self.suppress_names = suppress;
    }

    /// `GetStream()`: the text written so far.
    pub fn text(&self) -> &str {
        &self.text
    }

    /// `archive_out << CHNVP(value, name)`. The text written before an error stays, as in
    /// the stream of the C++ class; an error leaves the indentation at the root.
    pub fn write(&mut self, archive: &Archive, value: &NameValue) -> Result<(), String> {
        let mut head = Head {
            text: &mut self.text,
            tablevel: &mut self.tablevel,
            suppress_names: self.suppress_names,
            use_versions: self.archive.use_versions,
        };
        let result = self.archive.write(archive, &mut head, value);
        self.tablevel = 0;
        if self.text.len() > MAX_TEXT {
            return Err("the ASCII dump is too long".into());
        }
        result
    }
}

impl Head<'_> {
    fn indent(&mut self) {
        for _ in 0..*self.tablevel {
            self.text.push('\t');
        }
    }

    fn check(&self) -> Result<(), String> {
        if self.text.len() > MAX_TEXT {
            Err("the ASCII dump is too long".into())
        } else {
            Ok(())
        }
    }
}

impl Sink for Head<'_> {
    fn scalar(&mut self, nv: &NameValue) -> Result<(), String> {
        let value = match &nv.value {
            Value::Bool(b) => u8::from(*b).to_string(),
            Value::Int(i) => i.to_string(),
            Value::Double(x) => cxx_text::general(*x, 6),
            Value::Float(x) => cxx_text::general(f64::from(*x), 6),
            Value::Char(c) => char::from(*c as u8).to_string(),
            Value::Unsigned(u) => u.to_string(),
            Value::Text(s) => format!("\"{s}\""),
            Value::UnsignedLong(u) | Value::UnsignedLongLong(u) => u.to_string(),
            Value::Enum(e) => format!("\"{}\"", e.value_as_string()),
            // The base class ignores getter and setter pairs.
            _ => return Ok(()),
        };
        self.indent();
        // out(ChNameValue<char>) writes the name also when names are suppressed.
        if !self.suppress_names || matches!(nv.value, Value::Char(_)) {
            self.text.push_str(&nv.name);
            self.text.push('\t');
        }
        self.text.push_str(&value);
        self.text.push('\n');
        self.check()
    }

    fn begin_object(
        &mut self,
        nv: &NameValue,
        _index: usize,
        object: &ClassObject,
        tracked: bool,
        id: i64,
    ) -> Result<bool, String> {
        self.indent();
        if !self.suppress_names {
            self.text.push_str(&nv.name);
            self.text.push_str("  ");
        }
        self.text.push('[');
        self.text.push_str(&object.type_name);
        self.text.push(']');
        if tracked {
            self.text.push_str(&format!(" (tracked)   ID= {id}"));
        }
        if self.use_versions {
            self.text
                .push_str(&format!(" version={}", object.registered_version()));
        }
        self.text.push_str(" \n");
        *self.tablevel += 1;
        self.check()?;
        Ok(true)
    }

    fn end_object(&mut self) {
        *self.tablevel -= 1;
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
        self.indent();
        if !self.suppress_names {
            self.text.push_str(&nv.name);
        }
        self.text.push_str("->");
        let (static_type, static_version) = match &nv.value {
            Value::Shared(p) | Value::Raw(p) => (p.static_type.as_str(), p.static_version),
            _ => ("", 0),
        };
        // The registered name of the pointed object, else the typeid name of the static type.
        let registered = object.map_or("", ClassObject::registered_name);
        if registered.is_empty() {
            self.text.push_str(&format!(" [{static_type}]"));
        } else {
            self.text
                .push_str(&format!(" [{registered}] (registered type)"));
        }
        if id != 0 {
            self.text.push_str(&format!("  ID={id}"));
        }
        if external != 0 {
            self.text.push_str(&format!("  external_ID={external}"));
        }
        if self.use_versions {
            self.text.push_str(&format!(" version={static_version}"));
        }
        self.text.push('\n');
        self.check()?;
        if already {
            return Ok(false);
        }
        if object.is_none() {
            // Unreachable for the compiled traversal, which stores the null pointer as
            // already written; kept as the class writes it.
            self.text.push_str("NULL\n");
            return Ok(false);
        }
        *self.tablevel += 1;
        Ok(true)
    }

    fn end_ref(&mut self) {
        *self.tablevel -= 1;
    }

    fn array_pre(&mut self, nv: &NameValue, size: usize) {
        self.indent();
        if !self.suppress_names {
            self.text.push_str(&nv.name);
            self.text.push_str("  ");
        }
        let type_name = match &nv.value {
            Value::Container(c) => c.type_name.as_str(),
            _ => "",
        };
        self.text
            .push_str(&format!("container of {size} items, [{type_name}]\n"));
        *self.tablevel += 1;
        self.indent();
        self.text.push_str("[ \n");
        *self.tablevel += 1;
    }

    fn array_end(&mut self, _nv: &NameValue, _size: usize) {
        *self.tablevel -= 1;
        self.indent();
        self.text.push_str("] \n");
        *self.tablevel -= 1;
    }
}
