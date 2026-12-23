// Copyright (c) 2014 projectchrono.org. BSD license, see LICENSE.
//! ChObjectExplorer of `chrono/serialization/ChObjectExplorer.h`: finds members of an
//! object by the names of its name-value pairs. A search path such as `leafs/1/x` goes
//! one level per `/`, the root is not part of it, `*` and `?` are wildcards, and a token
//! in single quotes matches the `ArchiveContainerName()` of an object in a container
//! (`leafs/'leafB'/x`).
//!
//! The compiled class has four defects, which `compiled_quirks` reproduces:
//! - a `bool` member never matches: its level test compares with the token count, not
//!   the last index (ChObjectExplorer.cpp, `out(ChNameValue<bool>)`);
//! - a `std::string` or `unsigned long long` member is skipped once any value was found,
//!   also by `FetchValues` (`if (this->found) return;`);
//! - the end of a container that the search did not enter leaves the level of the
//!   enclosing container when that one was entered (`out_array_end` tests the flag of
//!   the current level), so `*` also returns the second and later inner containers of a
//!   container of containers;
//! - the search follows a null pointer and crashes (`out_ref` calls `CallArchiveOut`
//!   without testing `IsNull`); the Rust form returns an error.
//!
//! Without them a search finds every matching member once.

use super::model::{Archive, ArchiveOut, ClassObject, NameValue, Sink, Value};

/// Longest search path, bytes.
pub const MAX_PATH: usize = 4096;
/// Most results of one search.
pub const MAX_RESULTS: usize = 1 << 16;

/// One result of a search: the name and the value of the member. A pointer member is
/// the pointed object ([Value::Object]); an enum is its name as a string.
#[derive(Clone, Debug, PartialEq)]
pub struct Found {
    /// `name()`.
    pub name: String,
    /// The value; `Value::Object(i)` for an object or a pointed object.
    pub value: Value,
    /// `GetTypeidName()`.
    pub type_name: String,
}

impl Found {
    /// `IsArray()`.
    pub fn is_array(&self) -> bool {
        self.value.is_array()
    }

    /// `IsClass()`.
    pub fn is_class(&self) -> bool {
        self.value.is_class()
    }

    /// `IsPointer()`: never, since a pointer member is found as the pointed object.
    pub fn is_pointer(&self) -> bool {
        self.value.is_pointer()
    }
}

/// `ChObjectExplorer`.
#[derive(Clone, Debug)]
pub struct ObjectExplorer {
    /// `SetUseWildcards` (default true).
    pub use_wildcards: bool,
    /// `SetUseUserNames` (default true).
    pub use_user_names: bool,
    /// Reproduce the four defects of the compiled class listed in the module text.
    pub compiled_quirks: bool,
    results: Vec<Found>,
    found_obj: bool,
    /// The pointer bookkeeping, which the compiled class keeps from one search to the
    /// next (with `compiled_quirks`).
    archive: ArchiveOut,
}

impl Default for ObjectExplorer {
    fn default() -> Self {
        Self::new()
    }
}

struct Search<'a> {
    tokens: Vec<String>,
    results: &'a mut Vec<Found>,
    found: bool,
    find_all: bool,
    found_obj: bool,
    tablevel: usize,
    in_array: Vec<bool>,
    use_wildcards: bool,
    use_user_names: bool,
    quirks: bool,
    archive: &'a Archive,
    /// The levels of containers that the search entered, without the quirk.
    entered: Vec<bool>,
}

/// `wildcard_compare`: `*` matches any run of characters and `?` any one character.
pub fn wildcard_compare(wildcard: &str, text: &str) -> bool {
    let (w, s) = (wildcard.as_bytes(), text.as_bytes());
    let (mut wi, mut si) = (0, 0);
    let (mut mp, mut cp) = (None, 0);
    while si < s.len() && w.get(wi) != Some(&b'*') {
        if w.get(wi) != Some(&s[si]) && w.get(wi) != Some(&b'?') {
            return false;
        }
        wi += 1;
        si += 1;
    }
    while si < s.len() {
        if w.get(wi) == Some(&b'*') {
            wi += 1;
            if wi == w.len() {
                return true;
            }
            mp = Some(wi);
            cp = si + 1;
        } else if w.get(wi) == Some(&s[si]) || w.get(wi) == Some(&b'?') {
            wi += 1;
            si += 1;
        } else {
            // The compiled loop restarts at the last star; without one, there is no match.
            let Some(m) = mp else { return false };
            wi = m;
            si = cp;
            cp += 1;
        }
    }
    while w.get(wi) == Some(&b'*') {
        wi += 1;
    }
    wi == w.len()
}

impl ObjectExplorer {
    /// `ChObjectExplorer()`: wildcards and user names on, no versions.
    pub fn new() -> Self {
        let mut archive = ArchiveOut::new();
        archive.use_versions = false;
        Self {
            use_wildcards: true,
            use_user_names: true,
            compiled_quirks: false,
            results: Vec::new(),
            found_obj: false,
            archive,
        }
    }

    /// `SetUseWildcards`.
    pub fn set_use_wildcards(&mut self, on: bool) {
        self.use_wildcards = on;
    }

    /// `GetUseWildcards`.
    pub fn use_wildcards(&self) -> bool {
        self.use_wildcards
    }

    /// `SetUseUserNames`.
    pub fn set_use_user_names(&mut self, on: bool) {
        self.use_user_names = on;
    }

    /// `GetUseUserNames`.
    pub fn use_user_names(&self) -> bool {
        self.use_user_names
    }

    /// `GetFetchResults()`: the results of the last search.
    pub fn fetch_results(&self) -> &[Found] {
        &self.results
    }

    /// `MatchName(token, string)`.
    pub fn match_name(&self, token: &str, name: &str) -> bool {
        if self.use_wildcards {
            wildcard_compare(token, name)
        } else {
            token == name
        }
    }

    fn scan(
        &mut self,
        archive: &Archive,
        root: &NameValue,
        path: &str,
        find_all: bool,
    ) -> Result<(), String> {
        if path.len() > MAX_PATH {
            return Err("the search path is too long".into());
        }
        // PrepareSearch: the root token, then one token per '/' (std::getline drops a last empty segment).
        let mut tokens = vec![String::new()];
        let mut segments: Vec<&str> = path.split('/').collect();
        if segments.last() == Some(&"") {
            segments.pop();
        }
        tokens.extend(segments.iter().map(|s| s.to_string()));
        self.results.clear();
        if !self.compiled_quirks {
            self.archive = ArchiveOut::new();
            self.archive.use_versions = false;
        }
        let mut search = Search {
            tokens,
            results: &mut self.results,
            found: false,
            find_all,
            found_obj: false,
            tablevel: 0,
            in_array: vec![false],
            use_wildcards: self.use_wildcards,
            use_user_names: self.use_user_names,
            quirks: self.compiled_quirks,
            archive,
            entered: Vec::new(),
        };
        let result = self.archive.write(archive, &mut search, root);
        self.found_obj = search.found_obj;
        if self.results.len() >= MAX_RESULTS {
            return Err("the search has too many results".into());
        }
        result
    }

    /// `FetchValue(val, root, property_name)`: the first member that matches the path,
    /// if any. `root` is the object searched (its name is not part of the path); the
    /// caller checks the type of the value.
    pub fn fetch_value(
        &mut self,
        archive: &Archive,
        root: usize,
        path: &str,
    ) -> Result<Option<Found>, String> {
        self.scan(
            archive,
            &NameValue::new("", Value::Object(root)),
            path,
            false,
        )?;
        Ok(self.results.first().cloned())
    }

    /// `FetchValue` for a `double` member: its value, or `None` when no member matches or
    /// the first match is not a `double`.
    pub fn fetch_double(
        &mut self,
        archive: &Archive,
        root: usize,
        path: &str,
    ) -> Result<Option<f64>, String> {
        Ok(match self.fetch_value(archive, root, path)? {
            Some(Found {
                value: Value::Double(x),
                ..
            }) => Some(x),
            _ => None,
        })
    }

    /// `FetchValues(root, value_name)`: every member that matches the path.
    pub fn fetch_values(
        &mut self,
        archive: &Archive,
        root: usize,
        path: &str,
    ) -> Result<&[Found], String> {
        self.scan(
            archive,
            &NameValue::new("", Value::Object(root)),
            path,
            true,
        )?;
        Ok(&self.results)
    }

    /// `FetchValues(ChValue& root, value_name)`: the search below a value found before.
    pub fn fetch_values_in(
        &mut self,
        archive: &Archive,
        root: &Found,
        path: &str,
    ) -> Result<&[Found], String> {
        self.scan(
            archive,
            &NameValue::new(&root.name, root.value.clone()),
            path,
            true,
        )?;
        Ok(&self.results)
    }

    /// `IsObject(root)`: whether the value has members (an object or a container).
    pub fn is_object(&mut self, archive: &Archive, root: &Value) -> Result<bool, String> {
        self.scan(archive, &NameValue::new("", root.clone()), "_", false)?;
        Ok(self.found_obj)
    }
}

impl Search<'_> {
    fn matches(&self, token: &str, name: &str) -> bool {
        if self.use_wildcards {
            wildcard_compare(token, name)
        } else {
            token == name
        }
    }

    fn push(&mut self, nv: &NameValue, value: Value) -> Result<(), String> {
        if self.results.len() >= MAX_RESULTS {
            return Err("the search has too many results".into());
        }
        let type_name = match &nv.value {
            Value::Enum(_) => super::model::type_names::STRING.to_owned(),
            v => v.type_name(self.archive).to_owned(),
        };
        self.results.push(Found {
            name: nv.name.clone(),
            value,
            type_name,
        });
        self.found = true;
        Ok(())
    }

    /// The test of out(ChValue&) and out_ref: the token, the root level, or a user name in
    /// quotes of an object in a container.
    fn object_matches(&self, nv: &NameValue, object: Option<&ClassObject>) -> bool {
        let token = &self.tokens[self.tablevel];
        if self.matches(token, &nv.name) || self.tablevel == 0 {
            return true;
        }
        self.tablevel > 0
            && self.in_array[self.tablevel]
            && self.use_user_names
            && token.len() >= 2
            && token.starts_with('\'')
            && token.ends_with('\'')
            && object
                .and_then(|o| o.container_name.as_deref())
                .is_some_and(|user| self.matches(&token[1..token.len() - 1], user))
    }

    fn enter(
        &mut self,
        nv: &NameValue,
        object: Option<&ClassObject>,
        as_value: Value,
    ) -> Result<bool, String> {
        if self.found && !self.find_all {
            return Ok(false);
        }
        if self.tablevel >= self.tokens.len() || !self.object_matches(nv, object) {
            return Ok(false);
        }
        self.found_obj = true;
        if self.tablevel + 1 == self.tokens.len() {
            self.push(nv, as_value)?;
            return Ok(false);
        }
        self.tablevel += 1;
        self.in_array.push(false);
        Ok(true)
    }

    fn leave(&mut self) {
        self.tablevel -= 1;
        self.in_array.pop();
    }
}

impl Sink for Search<'_> {
    fn scalar(&mut self, nv: &NameValue) -> Result<(), String> {
        let value = match &nv.value {
            Value::Enum(e) => Value::Text(e.value_as_string()),
            Value::GetSet(_) => return Ok(()),
            v => v.clone(),
        };
        let stop_on_any =
            self.quirks && matches!(nv.value, Value::Text(_) | Value::UnsignedLongLong(_));
        if self.found && (!self.find_all || stop_on_any) {
            return Ok(());
        }
        // out(ChNameValue<bool>) compares with the token count: a bool never matches.
        let level = if self.quirks && matches!(nv.value, Value::Bool(_)) {
            self.tokens.len()
        } else {
            self.tokens.len() - 1
        };
        if self.tablevel != level || level >= self.tokens.len() {
            return Ok(());
        }
        if self.matches(&self.tokens[self.tablevel], &nv.name) {
            self.push(nv, value)?;
        }
        Ok(())
    }

    fn begin_object(
        &mut self,
        nv: &NameValue,
        _index: usize,
        object: &ClassObject,
        _tracked: bool,
        _id: i64,
    ) -> Result<bool, String> {
        self.enter(nv, Some(object), nv.value.clone())
    }

    fn end_object(&mut self) {
        self.leave();
    }

    fn begin_ref(
        &mut self,
        nv: &NameValue,
        _index: Option<usize>,
        object: Option<&ClassObject>,
        _already: bool,
        _id: i64,
        _external: usize,
    ) -> Result<bool, String> {
        let target = _index;
        // Without the quirk a null pointer can be a result but has no members to search.
        if target.is_none() && !self.quirks && self.tablevel + 1 != self.tokens.len() {
            return Ok(false);
        }
        let value = target.map_or_else(|| nv.value.clone(), Value::Object);
        self.enter(nv, object, value)
    }

    fn end_ref(&mut self) {
        self.leave();
    }

    fn array_pre(&mut self, nv: &NameValue, _size: usize) {
        let skip = (self.found && !self.find_all) || self.tablevel >= self.tokens.len();
        let entered =
            !skip && (self.matches(&self.tokens[self.tablevel], &nv.name) || self.tablevel == 0);
        if entered {
            self.found_obj = true;
            if self.tablevel + 1 == self.tokens.len() {
                // The result list is bounded by MAX_RESULTS in push; a full list ends the search there.
                let _ = self.push(nv, nv.value.clone());
            }
            self.tablevel += 1;
            self.in_array.push(true);
        }
        self.entered.push(entered);
    }

    fn array_end(&mut self, _nv: &NameValue, _size: usize) {
        let entered = self.entered.pop().unwrap_or(false);
        let leave = if self.quirks {
            self.in_array[self.tablevel]
        } else {
            entered
        };
        if leave {
            self.tablevel -= 1;
            self.in_array.pop();
        }
    }
}
