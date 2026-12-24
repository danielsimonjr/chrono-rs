// Copyright (c) 2014 projectchrono.org. BSD license, see LICENSE.
//! ChArchiveXML text and the archive [Object] model.
//!
//! Mapping, as in ChArchiveOutXML and ChArchiveInXML:
//! - `_type`, `_object_ID`, `_reference_ID` and `_external_ID` are XML attributes. The reader checks the
//!   form of any other attribute and then ignores it, as ChArchiveInXML does.
//! - Every other member is a child element named after the member.
//! - An array is an element whose children are named `0`, `1`, ... in order.
//! - A scalar is the character data of its element. XML has no scalar types.
//!
//! The reader decides the scalar type from the text: `true` and `false` are
//! booleans, an integer token is an integer, a finite real token is a real number and
//! anything else is a string. A member named in `XmlOptions::string_keys` is always a string.
//! An element with no child, no attribute and only line breaks and tabs inside is an
//! empty array, or an empty object when its name is in `XmlOptions::empty_object_keys`. Names must use letters, digits and `_:.-`, so a member name with a
//! space cannot be written. Element names that start with a digit are accepted, as in
//! rapidxml. Input is bounded in size, depth and element count, and repeated names are
//! rejected.

use super::{Object, Value};
use crate::cxx_text;
use std::collections::BTreeMap;
use std::fmt::Write;

/// Largest text read or written, in bytes.
pub(crate) const MAX_BYTES: usize = 4 * 1024 * 1024;
/// Deepest element nesting. The matching JSON document must stay within the JSON depth limit.
const MAX_DEPTH: usize = 15;
const MAX_NODES: usize = 200_000;
const ATTRIBUTES: [&str; 4] = ["_type", "_object_ID", "_reference_ID", "_external_ID"];

fn name_ok(name: &str) -> bool {
    !name.is_empty()
        && name
            .bytes()
            .all(|c| c.is_ascii_alphanumeric() || b"_:.-".contains(&c))
}

fn is_index(name: &str) -> bool {
    !name.is_empty() && name.bytes().all(|c| c.is_ascii_digit())
}

fn xml_char(c: char) -> bool {
    matches!(c, '\t' | '\n' | '\r' | ' '..='\u{d7ff}' | '\u{e000}'..='\u{fffd}' | '\u{10000}'..)
}

fn digits_only(text: &str) -> bool {
    !text.is_empty() && text.len() <= 20 && text.bytes().all(|c| c.is_ascii_digit())
}

// ---------------------------------------------------------------- writing

fn escape(out: &mut String, text: &str, attribute: bool) -> Option<()> {
    for c in text.chars() {
        match c {
            '&' => out.push_str("&amp;"),
            '<' => out.push_str("&lt;"),
            '>' => out.push_str("&gt;"),
            '"' if attribute => out.push_str("&quot;"),
            '\n' => out.push_str("&#10;"),
            '\r' => out.push_str("&#13;"),
            c if xml_char(c) => out.push(c),
            _ => return None,
        }
    }
    Some(())
}

fn indent(out: &mut String, level: usize) {
    out.extend(std::iter::repeat_n('\t', level));
}

fn close(out: &mut String, level: usize, name: &str) {
    indent(out, level);
    out.push_str("</");
    out.push_str(name);
    out.push_str(">\n");
}

fn attributes(out: &mut String, object: &Object) -> Option<()> {
    for key in ATTRIBUTES {
        match (key, object.0.get(key)) {
            (_, None) => {}
            ("_type", Some(Value::Text(text))) => {
                out.push_str(" _type=\"");
                escape(out, text, true)?;
                out.push('"');
            }
            (_, Some(Value::Integer(text))) if key != "_type" && digits_only(text) => {
                write!(out, " {key}=\"{text}\"").ok()?;
            }
            _ => return None,
        }
    }
    Some(())
}

fn members(out: &mut String, object: &Object, level: usize) -> Option<()> {
    for (key, value) in &object.0 {
        if ATTRIBUTES.contains(&key.as_str()) {
            continue;
        }
        // A member named like an array index would read back as an array.
        if is_index(key) {
            return None;
        }
        element(out, key, value, level)?;
    }
    Some(())
}

fn object_element(out: &mut String, name: &str, object: &Object, level: usize) -> Option<()> {
    indent(out, level);
    out.push('<');
    out.push_str(name);
    attributes(out, object)?;
    out.push_str(">\n");
    members(out, object, level + 1)?;
    close(out, level, name);
    Some(())
}

fn scalar(
    out: &mut String,
    name: &str,
    level: usize,
    text: impl FnOnce(&mut String) -> Option<()>,
) -> Option<()> {
    indent(out, level);
    out.push('<');
    out.push_str(name);
    out.push('>');
    text(out)?;
    out.push_str("</");
    out.push_str(name);
    out.push_str(">\n");
    Some(())
}

fn element(out: &mut String, name: &str, value: &Value, level: usize) -> Option<()> {
    if !name_ok(name) {
        return None;
    }
    item_element(out, name, value, level)
}

/// [element] without the check of the name: the items of a container are named by their
/// index, which is not an XML name.
fn item_element(out: &mut String, name: &str, value: &Value, level: usize) -> Option<()> {
    if level > MAX_DEPTH || out.len() > MAX_BYTES {
        return None;
    }
    match value {
        Value::Object(object) => object_element(out, name, object, level),
        Value::Objects(items) => {
            indent(out, level);
            writeln!(out, "<{name}>").ok()?;
            for (i, item) in items.iter().enumerate() {
                if level + 1 > MAX_DEPTH {
                    return None;
                }
                object_element(out, &i.to_string(), item, level + 1)?;
            }
            close(out, level, name);
            Some(())
        }
        Value::VehicleNumbers(values) => {
            indent(out, level);
            writeln!(out, "<{name}>").ok()?;
            for (i, v) in values.iter().enumerate() {
                if !v.is_finite() || out.len() > MAX_BYTES {
                    return None;
                }
                scalar(out, &i.to_string(), level + 1, |o| {
                    o.push_str(&cxx_text::shortest(*v));
                    Some(())
                })?;
            }
            close(out, level, name);
            Some(())
        }
        Value::EmptyArray => {
            indent(out, level);
            writeln!(out, "<{name}>").ok()?;
            close(out, level, name);
            Some(())
        }
        // A container of containers: out_array_pre and out_array_end of each item nest
        // one level deeper (ChArchiveXML.cpp:143-167).
        Value::Arrays(items) => {
            indent(out, level);
            writeln!(out, "<{name}>").ok()?;
            for (i, item) in items.iter().enumerate() {
                item_element(out, &i.to_string(), item, level + 1)?;
            }
            close(out, level, name);
            Some(())
        }
        Value::Text(text) => scalar(out, name, level, |o| escape(o, text, false)),
        Value::Boolean(v) => scalar(out, name, level, |o| {
            o.push_str(if *v { "true" } else { "false" });
            Some(())
        }),
        Value::Integer(text) => scalar(out, name, level, |o| {
            let digits = text.strip_prefix('-').unwrap_or(text);
            digits_only(digits).then(|| o.push_str(text))
        }),
        Value::Number(v) => scalar(out, name, level, |o| {
            v.is_finite().then(|| o.push_str(&cxx_text::shortest(*v)))
        }),
        _ => None,
    }
}

/// Write the members of `root` as top-level elements, without an XML declaration.
pub(crate) fn write(root: &Object) -> Option<String> {
    let mut out = String::new();
    for (key, value) in &root.0 {
        if is_index(key) {
            return None;
        }
        element(&mut out, key, value, 0)?;
    }
    (out.len() <= MAX_BYTES).then_some(out)
}

// ---------------------------------------------------------------- reading

struct Element {
    name: String,
    attributes: Vec<(String, String)>,
    children: Vec<Element>,
    text: String,
}

struct Parser<'a> {
    rest: &'a str,
    nodes: usize,
}

fn entity(name: &str) -> Option<char> {
    match name {
        "lt" => Some('<'),
        "gt" => Some('>'),
        "amp" => Some('&'),
        "apos" => Some('\''),
        "quot" => Some('"'),
        _ => {
            let number = name.strip_prefix('#')?;
            let (digits, radix) = match number.strip_prefix('x') {
                Some(hex) => (hex, 16),
                None => (number, 10),
            };
            if digits.is_empty() || !digits.bytes().all(|c| c.is_ascii_hexdigit()) {
                return None;
            }
            char::from_u32(u32::from_str_radix(digits, radix).ok()?).filter(|&c| xml_char(c))
        }
    }
}

fn decode(mut raw: &str) -> Option<String> {
    let mut out = String::with_capacity(raw.len());
    while let Some((literal, tail)) = raw.split_once('&') {
        let (name, rest) = tail.split_once(';')?;
        out.push_str(literal);
        out.push(entity(name)?);
        raw = rest;
    }
    out.push_str(raw);
    Some(out)
}

impl<'a> Parser<'a> {
    fn take(&mut self, prefix: &str) -> bool {
        match self.rest.strip_prefix(prefix) {
            Some(tail) => {
                self.rest = tail;
                true
            }
            None => false,
        }
    }

    fn space(&mut self) -> bool {
        let before = self.rest.len();
        self.rest = self.rest.trim_start_matches([' ', '\t', '\n', '\r']);
        self.rest.len() < before
    }

    fn comment(&mut self) -> Option<bool> {
        if !self.take("<!--") {
            return Some(false);
        }
        let (_, tail) = self.rest.split_once("-->")?;
        self.rest = tail;
        Some(true)
    }

    fn name(&mut self) -> Option<&'a str> {
        let len = self
            .rest
            .bytes()
            .take_while(|c| c.is_ascii_alphanumeric() || b"_:.-".contains(c))
            .count();
        let (name, tail) = self.rest.split_at(len);
        self.rest = tail;
        name_ok(name).then_some(name)
    }

    fn element(&mut self, depth: usize) -> Option<Element> {
        if depth > MAX_DEPTH + 1 || self.nodes >= MAX_NODES || !self.take("<") {
            return None;
        }
        self.nodes += 1;
        let mut element = Element {
            name: self.name()?.to_owned(),
            attributes: Vec::new(),
            children: Vec::new(),
            text: String::new(),
        };
        // Every attribute name of the element, so that a repeated one is refused (XML 1.0, 3.1) in one pass.
        let mut names = std::collections::HashSet::new();
        loop {
            let spaced = self.space();
            if self.take("/>") {
                return Some(element);
            }
            if self.take(">") {
                break;
            }
            if !spaced {
                return None;
            }
            let key = self.name()?;
            // ChArchiveInXML asks only for the four attributes of ATTRIBUTES (ChArchiveXML.cpp:434-496), so any other
            // attribute is checked for form and then dropped: an element keeps at most four and the duplicate check
            // stays short.
            let known = ATTRIBUTES.contains(&key);
            self.space();
            if !self.take("=") {
                return None;
            }
            self.space();
            let quote = if self.take("\"") {
                '"'
            } else if self.take("'") {
                '\''
            } else {
                return None;
            };
            let (raw, tail) = self.rest.split_once(quote)?;
            if raw.contains('<') || !names.insert(key) {
                return None;
            }
            self.rest = tail;
            let value = decode(raw)?;
            if known {
                element.attributes.push((key.to_owned(), value));
            }
        }
        loop {
            let end = self.rest.find('<')?;
            let (raw, tail) = self.rest.split_at(end);
            if raw.contains("]]>") {
                return None;
            }
            element.text.push_str(&decode(raw)?);
            self.rest = tail;
            if self.comment()? {
                continue;
            }
            if self.take("</") {
                if self.name()? != element.name {
                    return None;
                }
                self.space();
                return self.take(">").then_some(element);
            }
            if self.rest.starts_with("<!") || self.rest.starts_with("<?") {
                return None;
            }
            element.children.push(self.element(depth + 1)?);
        }
    }
}

fn blank(text: &str) -> bool {
    text.chars().all(|c| matches!(c, ' ' | '\t' | '\n' | '\r'))
}

fn is_integer_token(text: &str) -> bool {
    digits_only(text.strip_prefix('-').unwrap_or(text))
}

fn is_real_token(text: &str) -> bool {
    text.bytes().any(|c| c.is_ascii_digit())
        && text
            .bytes()
            .all(|c| c.is_ascii_digit() || b"+-.eE".contains(&c))
}

fn scalar_value(text: &str, forced_string: bool) -> Value {
    if forced_string {
        return Value::Text(text.to_owned());
    }
    match text {
        "true" => Value::Boolean(true),
        "false" => Value::Boolean(false),
        _ if is_integer_token(text)
            && (text.parse::<i64>().is_ok() || text.parse::<u64>().is_ok()) =>
        {
            Value::Integer(text.to_owned())
        }
        _ if is_real_token(text) => match text.parse::<f64>() {
            Ok(v) if v.is_finite() => Value::Number(v),
            _ => Value::Text(text.to_owned()),
        },
        _ => Value::Text(text.to_owned()),
    }
}

fn is_leaf(e: &Element) -> bool {
    e.attributes.is_empty() && e.children.is_empty() && !(blank(&e.text) && e.text.contains('\n'))
}

fn number(e: &Element) -> Option<f64> {
    if !is_leaf(e) {
        return None;
    }
    match scalar_value(&e.text, false) {
        Value::Integer(text) => text.parse().ok(),
        Value::Number(v) => Some(v),
        _ => None,
    }
}

/// Member names that the text alone cannot type.
#[derive(Clone, Copy, Debug)]
pub struct XmlOptions<'a> {
    /// Members that always hold strings, such as names that can look like numbers.
    pub string_keys: &'a [&'a str],
    /// Members that are empty by-value objects. An empty container is an empty array otherwise.
    pub empty_object_keys: &'a [&'a str],
}

impl Default for XmlOptions<'_> {
    fn default() -> Self {
        Self {
            string_keys: &["m_name"],
            empty_object_keys: &["composition_strategy"],
        }
    }
}

fn record(e: &Element, opts: &XmlOptions) -> Option<Object> {
    if !blank(&e.text) {
        return None;
    }
    let mut map = BTreeMap::new();
    for (key, value) in &e.attributes {
        let value = match key.as_str() {
            "_type" => Value::Text(value.clone()),
            "_object_ID" | "_reference_ID" | "_external_ID" if digits_only(value) => {
                Value::Integer(value.clone())
            }
            _ => return None,
        };
        map.insert(key.clone(), value);
    }
    for child in &e.children {
        if ATTRIBUTES.contains(&child.name.as_str())
            || is_index(&child.name)
            || map
                .insert(child.name.clone(), convert(child, opts)?)
                .is_some()
        {
            return None;
        }
    }
    Some(Object(map))
}

fn convert(e: &Element, opts: &XmlOptions) -> Option<Value> {
    let is_array = e.attributes.is_empty()
        && !e.children.is_empty()
        && e.children
            .iter()
            .enumerate()
            .all(|(i, c)| c.name == i.to_string());
    if is_array {
        if !blank(&e.text) {
            return None;
        }
        if e.children.iter().all(is_leaf) {
            let values: Option<Vec<f64>> = e.children.iter().map(number).collect();
            return Some(Value::VehicleNumbers(values?));
        }
        let items: Vec<Value> = e
            .children
            .iter()
            .map(|c| convert(c, opts))
            .collect::<Option<_>>()?;
        if items.iter().all(|v| matches!(v, Value::Object(_))) {
            let objects = items.into_iter().filter_map(|v| match v {
                Value::Object(o) => Some(o),
                _ => None,
            });
            return Some(Value::Objects(objects.collect()));
        }
        // A container of containers: every item is an array.
        let arrays = items.iter().all(|v| {
            matches!(
                v,
                Value::VehicleNumbers(_) | Value::Objects(_) | Value::EmptyArray | Value::Arrays(_)
            )
        });
        return arrays.then_some(Value::Arrays(items));
    }
    if !e.attributes.is_empty() || !e.children.is_empty() {
        return record(e, opts).map(Value::Object);
    }
    if blank(&e.text) && e.text.contains('\n') {
        // C++ writes an empty array and an empty object the same way.
        return Some(if opts.empty_object_keys.contains(&e.name.as_str()) {
            Value::Object(Object::default())
        } else {
            Value::EmptyArray
        });
    }
    Some(scalar_value(
        &e.text,
        opts.string_keys.contains(&e.name.as_str()),
    ))
}

/// Read top-level elements as the members of one object. See the module notes for
/// the scalar rules. Returns `None` for malformed or oversized input.
pub(crate) fn read(text: &str, opts: &XmlOptions) -> Option<Object> {
    if text.len() > MAX_BYTES || !text.chars().all(xml_char) {
        return None;
    }
    let mut parser = Parser {
        rest: text.strip_prefix('\u{feff}').unwrap_or(text),
        nodes: 0,
    };
    parser.space();
    if parser.rest.starts_with("<?xml") {
        let (_, tail) = parser.rest.split_once("?>")?;
        parser.rest = tail;
    }
    let mut roots = BTreeMap::new();
    loop {
        parser.space();
        if parser.comment()? {
            continue;
        }
        if parser.rest.is_empty() {
            break;
        }
        let root = parser.element(1)?;
        if is_index(&root.name) || ATTRIBUTES.contains(&root.name.as_str()) {
            return None;
        }
        let value = convert(&root, opts)?;
        if roots.insert(root.name, value).is_some() {
            return None;
        }
    }
    // ChArchiveInXML throws when the document has no element.
    if roots.is_empty() {
        return None;
    }
    let object = Object(roots);
    // The text must also be acceptable to the JSON archive reader.
    Object::parse_archive(&object.to_archive()?)?;
    Some(object)
}

/// Path of the first difference between two documents. Numbers compare as reals:
/// an integer token and a real token that print as the same number are equal.
#[cfg(test)]
pub(crate) fn difference(a: &Object, b: &Object) -> Option<String> {
    fn real(v: &Value) -> Option<f64> {
        match v {
            Value::Integer(t) => t.parse::<f64>().ok(),
            Value::Number(x) => Some(*x),
            _ => None,
        }
    }
    fn same(a: &Value, b: &Value, path: &str) -> Option<String> {
        let bad = || Some(format!("{path}: {a:?} != {b:?}"));
        match (a, b) {
            (Value::Object(x), Value::Object(y)) => difference_at(x, y, path),
            (Value::Objects(x), Value::Objects(y)) => {
                if x.len() != y.len() {
                    return bad();
                }
                x.iter()
                    .zip(y)
                    .enumerate()
                    .find_map(|(i, (x, y))| difference_at(x, y, &format!("{path}/{i}")))
            }
            (Value::VehicleNumbers(x), Value::VehicleNumbers(y)) if x == y => None,
            (Value::EmptyArray, Value::EmptyArray) => None,
            (Value::Arrays(x), Value::Arrays(y)) if x.len() == y.len() => x
                .iter()
                .zip(y)
                .enumerate()
                .find_map(|(i, (a, b))| same(a, b, &format!("{path}/{i}"))),
            (Value::EmptyArray, Value::Objects(x)) | (Value::Objects(x), Value::EmptyArray)
                if x.is_empty() =>
            {
                None
            }
            (Value::Text(x), Value::Text(y)) if x == y => None,
            (Value::Boolean(x), Value::Boolean(y)) if x == y => None,
            (Value::Integer(x), Value::Integer(y)) if x == y => None,
            _ => match (real(a), real(b)) {
                (Some(x), Some(y)) if x == y => None,
                _ => bad(),
            },
        }
    }
    fn difference_at(a: &Object, b: &Object, path: &str) -> Option<String> {
        if let Some(key) =
            a.0.keys()
                .chain(b.0.keys())
                .find(|k| !(a.0.contains_key(*k) && b.0.contains_key(*k)))
        {
            return Some(format!("{path}/{key}: member missing on one side"));
        }
        a.0.iter()
            .find_map(|(k, v)| same(v, &b.0[k], &format!("{path}/{k}")))
    }
    difference_at(a, b, "")
}
