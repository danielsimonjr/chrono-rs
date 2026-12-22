//! JSON subsets for Chrono vehicle descriptions and archives. All modes reject
//! repeated decoded keys and nonfinite numbers.
use crate::math::Vec3;
use std::collections::BTreeMap;
use std::fmt::Write;

pub(crate) mod archive_binary;
pub(crate) mod archive_xml;
pub(crate) mod points;
pub(crate) mod sparse;

const MAX_OBJECT_DEPTH: usize = 16;

#[derive(Clone, Copy, PartialEq)]
enum Mode {
    Flat,
    Nested,
    Tabulated,
    Suspension,
    Vehicle,
    Archive,
}

#[derive(Clone, Debug)]
enum Value {
    Text(String),
    Strings([String; 2]),
    Boolean(bool),
    Number(f64),
    // Archive integer fields must survive even outside f64's exact range.
    Integer(String),
    EmptyArray,
    Object(Object),
    Objects(Vec<Object>),
    VehicleNumbers(Vec<f64>),
    Vector(Vec3),
    Numbers(Vec<f64>),
    Pairs(Vec<[f64; 2]>),
    Table(Vec<Vec<f64>>),
}

#[derive(Clone, Debug, Default)]
pub(crate) struct Object(BTreeMap<String, Value>);

impl Object {
    /// Only string and number fields are accepted in flat descriptions.
    pub(crate) fn parse(text: &str) -> Option<Self> {
        Self::document(text, Mode::Flat)
    }

    /// Also accept nested objects and arrays of exactly three numbers.
    pub(crate) fn parse_nested(text: &str) -> Option<Self> {
        Self::document(text, Mode::Nested)
    }

    /// Engine, transmission and tire maps also accept line comments, numeric lists and
    /// two-column tables. The two strict document modes do not allow comments.
    pub(crate) fn parse_tabulated(text: &str) -> Option<Self> {
        Self::document(text, Mode::Tabulated)
    }

    /// Suspension definitions mix hardpoint triples, scalar coefficients,
    /// boolean flags, line comments, force curves and rectangular shock maps.
    /// Generic suspensions also contain component lists and sided body references.
    pub(crate) fn parse_suspension(text: &str) -> Option<Self> {
        Self::document(text, Mode::Suspension)
    }

    /// Chassis and vehicle manifests contain homogeneous arrays of objects
    /// or numbers, including hardpoint triples and WXYZ quaternions.
    pub(crate) fn parse_vehicle(text: &str) -> Option<Self> {
        Self::document(text, Mode::Vehicle)
    }

    /// Strict object archives have no comments, nulls or mixed arrays.
    /// An empty array can be read as either a numeric or object slice.
    pub(crate) fn parse_archive(text: &str) -> Option<Self> {
        Self::document(text, Mode::Archive)
    }

    /// Build archive records from typed children or scalar components.
    /// The regular archive writer handles key escaping and finite real numbers.
    pub(crate) fn archive_record<const N: usize>(fields: [(&str, Object); N]) -> Self {
        Self(
            fields
                .into_iter()
                .map(|(k, v)| (k.to_owned(), Value::Object(v)))
                .collect(),
        )
    }

    pub(crate) fn archive_components<const N: usize>(fields: [(&str, f64); N]) -> Self {
        Self(
            fields
                .into_iter()
                .map(|(k, v)| (k.to_owned(), Value::Number(v)))
                .collect(),
        )
    }

    /// Build standalone archive records using the same typed values as the reader.
    pub(crate) fn insert_object(&mut self, key: &str, object: Object) {
        self.0.insert(key.into(), Value::Object(object));
    }

    pub(crate) fn insert_text(&mut self, key: &str, text: &str) {
        self.0.insert(key.into(), Value::Text(text.into()));
    }

    pub(crate) fn insert_boolean(&mut self, key: &str, value: bool) {
        self.0.insert(key.into(), Value::Boolean(value));
    }

    pub(crate) fn insert_signed(&mut self, key: &str, value: i32) {
        self.0.insert(key.into(), Value::Integer(value.to_string()));
    }

    pub(crate) fn insert_integer(&mut self, key: &str, value: u32) {
        self.0.insert(key.into(), Value::Integer(value.to_string()));
    }

    pub(crate) fn insert_number(&mut self, key: &str, value: f64) {
        self.0.insert(key.into(), Value::Number(value));
    }

    pub(crate) fn keys(&self) -> impl Iterator<Item = &str> {
        self.0.keys().map(String::as_str)
    }

    pub(crate) fn object_mut(&mut self, key: &str) -> Option<&mut Object> {
        match self.0.get_mut(key)? {
            Value::Object(v) => Some(v),
            _ => None,
        }
    }

    pub(crate) fn objects_mut(&mut self, key: &str) -> Option<&mut [Object]> {
        match self.0.get_mut(key)? {
            Value::Objects(v) => Some(v),
            Value::EmptyArray => Some(&mut []),
            _ => None,
        }
    }

    /// Resize an existing nonempty array of archive objects.
    pub(crate) fn object_list_mut(&mut self, key: &str) -> Option<&mut Vec<Object>> {
        match self.0.get_mut(key)? {
            Value::Objects(nodes) => Some(nodes),
            _ => None,
        }
    }

    pub(crate) fn archive_reference(class: &str, id: u32) -> Self {
        Self(BTreeMap::from([
            ("_type".into(), Value::Text(class.to_owned())),
            ("_reference_ID".into(), Value::Integer(id.to_string())),
        ]))
    }

    /// Chrono writes version zero on the first use of each sequence type.
    pub(crate) fn archive_version_zero(&mut self, class: &str, first: bool) {
        let key = format!("_version_{class}");
        if first {
            self.0.insert(key, Value::Integer("0".into()));
        } else {
            self.0.remove(&key);
        }
    }

    pub(crate) fn set_boolean(&mut self, key: &str, value: bool) -> Option<()> {
        let Value::Boolean(v) = self.0.get_mut(key)? else {
            return None;
        };
        *v = value;
        Some(())
    }

    pub(crate) fn set_number(&mut self, key: &str, value: f64) -> Option<()> {
        if !value.is_finite() {
            return None;
        }
        let field = self.0.get_mut(key)?;
        *field = match field {
            Value::Integer(_) if value.fract() == 0. => Value::Integer(value.to_string()),
            Value::Integer(_) | Value::Number(_) => Value::Number(value),
            _ => return None,
        };
        Some(())
    }

    pub(crate) fn insert_archive_numbers(&mut self, key: &str, values: &[f64]) {
        self.0
            .insert(key.to_owned(), Value::VehicleNumbers(values.to_vec()));
    }

    pub(crate) fn add_archive_objects(&mut self, key: &str, objects: Vec<Self>) {
        self.0.insert(key.to_owned(), Value::Objects(objects));
    }

    pub(crate) fn add_archive_integer(&mut self, key: &str, value: u32) {
        self.0
            .insert(key.to_owned(), Value::Integer(value.to_string()));
    }

    /// Add a missing version-zero class tag without rewriting an existing tag.
    pub(crate) fn ensure_archive_version(&mut self, key: &str) -> Option<()> {
        if !self.contains(key) {
            self.add_archive_integer(key, 0);
        }
        (self.id(key)? == 0).then_some(())
    }

    /// Replace a populated numeric array in a staged archive.
    pub(crate) fn set_archive_numbers(&mut self, key: &str, values: &[f64]) -> Option<()> {
        let Value::VehicleNumbers(current) = self.0.get_mut(key)? else {
            return None;
        };
        if values.is_empty() || !values.iter().all(|v| v.is_finite()) {
            return None;
        }
        *current = values.to_vec();
        Some(())
    }

    pub(crate) fn empty_array(&self, key: &str) -> bool {
        matches!(self.0.get(key), Some(Value::EmptyArray))
    }

    /// Require an integer token, as in RapidJSON. A fractional token can
    /// round to a valid ID when converted to f64.
    pub(crate) fn id(&self, key: &str) -> Option<u32> {
        match self.0.get(key)? {
            Value::Integer(text) => text.parse().ok(),
            _ => None,
        }
    }

    pub(crate) fn signed(&self, key: &str) -> Option<i32> {
        match self.0.get(key)? {
            Value::Integer(text) => text.parse().ok(),
            _ => None,
        }
    }

    /// Serialize the archive subset deterministically, sorting keys at every level.
    pub(crate) fn to_archive(&self) -> Option<String> {
        let mut out = String::new();
        self.write_archive(&mut out)?;
        Some(out)
    }

    fn write_archive(&self, out: &mut String) -> Option<()> {
        out.push('{');
        for (i, (key, value)) in self.0.iter().enumerate() {
            if i != 0 {
                out.push(',');
            }
            archive_string(out, key)?;
            out.push(':');
            match value {
                Value::Text(text) => archive_string(out, text)?,
                Value::Boolean(v) => out.push_str(if *v { "true" } else { "false" }),
                Value::Integer(text) => out.push_str(text),
                Value::Number(v) => archive_number(out, *v)?,
                Value::Object(object) => object.write_archive(out)?,
                Value::Objects(objects) => {
                    out.push('[');
                    for (j, child) in objects.iter().enumerate() {
                        if j != 0 {
                            out.push(',');
                        }
                        child.write_archive(out)?;
                    }
                    out.push(']');
                }
                Value::VehicleNumbers(values) => {
                    out.push('[');
                    for (j, value) in values.iter().enumerate() {
                        if j != 0 {
                            out.push(',');
                        }
                        archive_number(out, *value)?;
                    }
                    out.push(']');
                }
                Value::EmptyArray => out.push_str("[]"),
                _ => return None,
            }
        }
        out.push('}');
        Some(())
    }

    pub(crate) fn objects(&self, key: &str) -> Option<&[Object]> {
        match self.0.get(key)? {
            Value::Objects(v) => Some(v),
            Value::EmptyArray => Some(&[]),
            _ => None,
        }
    }

    pub(crate) fn boolean(&self, key: &str) -> Option<bool> {
        match self.0.get(key)? {
            Value::Boolean(v) => Some(*v),
            _ => None,
        }
    }

    fn document(text: &str, mode: Mode) -> Option<Self> {
        let mut input = Input { rest: text, mode };
        input.space();
        let object = input.object(1)?;
        input.space();
        input.rest.is_empty().then_some(object)
    }

    /// Restrict a manifest section to supported fields so extra mechanisms
    /// cannot be silently dropped when the vehicle is assembled.
    pub(crate) fn only_keys(&self, allowed: &[&str]) -> bool {
        self.0.keys().all(|key| allowed.contains(&key.as_str()))
    }

    pub(crate) fn contains(&self, key: &str) -> bool {
        self.0.contains_key(key)
    }

    pub(crate) fn numbers(&self, key: &str) -> Option<&[f64]> {
        match self.0.get(key)? {
            Value::Numbers(v) | Value::VehicleNumbers(v) => Some(v),
            Value::EmptyArray => Some(&[]),
            _ => None,
        }
    }

    pub(crate) fn table(&self, key: &str) -> Option<&[Vec<f64>]> {
        match self.0.get(key)? {
            Value::Table(v) => Some(v),
            _ => None,
        }
    }

    pub(crate) fn pairs(&self, key: &str) -> Option<&[[f64; 2]]> {
        match self.0.get(key)? {
            Value::Pairs(v) => Some(v),
            _ => None,
        }
    }

    pub(crate) fn object(&self, key: &str) -> Option<&Object> {
        match self.0.get(key)? {
            Value::Object(object) => Some(object),
            _ => None,
        }
    }

    pub(crate) fn vector(&self, key: &str) -> Option<Vec3> {
        match self.0.get(key)? {
            Value::Vector(v) => Some(*v),
            Value::VehicleNumbers(v) => {
                let &[x, y, z] = v.as_slice() else {
                    return None;
                };
                Some(Vec3::new(x, y, z))
            }
            _ => None,
        }
    }

    /// Read common ChPart fields. A name, when present, must be a string.
    pub(crate) fn part(&self) -> Option<(&str, &str)> {
        if self.contains("Name") {
            self.string("Name")?;
        }
        Some((self.string("Type")?, self.string("Template")?))
    }

    pub(crate) fn string(&self, key: &str) -> Option<&str> {
        match self.0.get(key)? {
            Value::Text(text) => Some(text),
            _ => None,
        }
    }

    pub(crate) fn strings(&self, key: &str) -> Option<&[String]> {
        match self.0.get(key)? {
            Value::Strings(pair) => Some(pair),
            _ => None,
        }
    }

    pub(crate) fn number(&self, key: &str) -> Option<f64> {
        match self.0.get(key)? {
            Value::Number(v) => Some(*v),
            Value::Integer(text) => text.parse().ok(),
            _ => None,
        }
    }

    /// Use the default only when the key is absent.
    pub(crate) fn number_or(&self, key: &str, default: f64) -> Option<f64> {
        if self.contains(key) {
            self.number(key)
        } else {
            Some(default)
        }
    }
}

pub(crate) fn archive_string(out: &mut String, text: &str) -> Option<()> {
    out.push('"');
    for ch in text.chars() {
        match ch {
            '\0' => return None,
            '"' | '\\' => {
                out.push('\\');
                out.push(ch);
            }
            '\u{1}'..='\u{1f}' => write!(out, "\\u{:04x}", ch as u32).ok()?,
            _ => out.push(ch),
        }
    }
    out.push('"');
    Some(())
}

fn archive_number(out: &mut String, value: f64) -> Option<()> {
    if !value.is_finite() {
        return None;
    }
    // Compact round-trip float output keeps the decimal point or exponent,
    // so a real token cannot become an integer ID on a later read.
    write!(out, "{value:?}").ok()
}

struct Input<'a> {
    rest: &'a str,
    mode: Mode,
}

impl Input<'_> {
    fn object(&mut self, depth: usize) -> Option<Object> {
        if depth > MAX_OBJECT_DEPTH {
            return None;
        }
        self.take('{')?;
        self.space();
        let mut fields = BTreeMap::new();
        if self.take('}').is_some() {
            return Some(Object(fields));
        }
        loop {
            let key = self.string()?;
            self.space();
            self.take(':')?;
            self.space();
            let value = match self.rest.as_bytes().first()? {
                b'"' => Value::Text(self.string()?),
                b'{' if self.mode != Mode::Flat => Value::Object(self.object(depth + 1)?),
                b'[' if self.mode == Mode::Nested => {
                    let [x, y, z] = self.fixed_array()?;
                    Value::Vector(Vec3::new(x, y, z))
                }
                b'[' if matches!(self.mode, Mode::Tabulated | Mode::Suspension) => {
                    self.array(&key, depth + 1)?
                }
                b'[' if matches!(self.mode, Mode::Vehicle | Mode::Archive) => {
                    self.vehicle_array(depth + 1)?
                }
                b't' if matches!(self.mode, Mode::Suspension | Mode::Vehicle | Mode::Archive) => {
                    self.rest = self.rest.strip_prefix("true")?;
                    Value::Boolean(true)
                }
                b'f' if matches!(self.mode, Mode::Suspension | Mode::Vehicle | Mode::Archive) => {
                    self.rest = self.rest.strip_prefix("false")?;
                    Value::Boolean(false)
                }
                _ if self.mode == Mode::Archive => {
                    let start = self.rest;
                    let value = self.number()?;
                    let token = &start[..start.len() - self.rest.len()];
                    if token.contains(['.', 'E', 'e']) {
                        Value::Number(value)
                    } else {
                        Value::Integer(token.to_owned())
                    }
                }
                _ => Value::Number(self.number()?),
            };
            if fields.insert(key, value).is_some() {
                return None;
            }
            self.space();
            if self.take('}').is_some() {
                return Some(Object(fields));
            }
            self.take(',')?;
            self.space();
        }
    }

    fn fixed_array<const N: usize>(&mut self) -> Option<[f64; N]> {
        self.take('[')?;
        self.components()
    }

    fn components<const N: usize>(&mut self) -> Option<[f64; N]> {
        let mut values = [0.; N];
        for (i, component) in values.iter_mut().enumerate() {
            if i > 0 {
                self.take(',')?;
            }
            self.space();
            *component = self.number()?;
            self.space();
        }
        self.take(']')?;
        Some(values)
    }

    fn vehicle_array(&mut self, depth: usize) -> Option<Value> {
        // Count the array itself as a container. Each object inside also
        // consumes a level, even if all of its fields are scalar.
        if depth > MAX_OBJECT_DEPTH {
            return None;
        }
        self.take('[')?;
        self.space();
        if self.mode == Mode::Archive && self.take(']').is_some() {
            return Some(Value::EmptyArray);
        }
        if self.rest.starts_with('{') {
            Some(Value::Objects(self.items(|input| input.object(depth + 1))?))
        } else {
            Some(Value::VehicleNumbers(self.items(Self::number)?))
        }
    }

    // Choose one element type per array. Only named component lists can
    // recurse through the object reader, with the same limit as a manifest.
    fn array(&mut self, key: &str, depth: usize) -> Option<Value> {
        self.take('[')?;
        self.space();
        if self.mode == Mode::Suspension {
            match key {
                "Bodies" | "Joints" | "TSDAs" | "RSDAs" | "Distance Constraints" | "Primitives" => {
                    if depth > MAX_OBJECT_DEPTH {
                        return None;
                    }
                    if self.take(']').is_some() {
                        return Some(Value::Objects(Vec::new()));
                    }
                    return Some(Value::Objects(self.items(|input| input.object(depth + 1))?));
                }
                "Rotation" => return Some(Value::Numbers(self.components::<4>()?.to_vec())),
                "Body1" | "Body2" | "Attachment Body" | "Antiroll Body" => {
                    let name = self.string()?;
                    self.space();
                    self.take(',')?;
                    self.space();
                    let side = self.string()?;
                    self.space();
                    self.take(']')?;
                    return Some(Value::Strings([name, side]));
                }
                "Deformation" => return Some(Value::Numbers(self.items(Self::number)?)),
                "Map Data" => {
                    let rows = self.items(|input| {
                        input.take('[')?;
                        input.space();
                        input.items(Self::number)
                    })?;
                    let width = rows.first()?.len();
                    return rows
                        .iter()
                        .all(|row| row.len() == width)
                        .then_some(Value::Table(rows));
                }
                _ => {}
            }
        }
        if self.rest.starts_with('[') {
            Some(Value::Pairs(self.items(Self::fixed_array)?))
        } else if self.mode == Mode::Suspension {
            let [x, y, z] = self.components()?;
            Some(Value::Vector(Vec3::new(x, y, z)))
        } else {
            Some(Value::Numbers(self.items(Self::number)?))
        }
    }

    fn items<T>(&mut self, read: impl Fn(&mut Self) -> Option<T>) -> Option<Vec<T>> {
        let mut values = Vec::new();
        loop {
            let item = read(self)?;
            values.try_reserve(1).ok()?;
            values.push(item);
            self.space();
            if self.take(']').is_some() {
                return Some(values);
            }
            self.take(',')?;
            self.space();
        }
    }

    // ReadFileJSON parses every vehicle file with kParseCommentsFlag: line
    // and block comments may stand wherever whitespace may. ChArchiveInJSON
    // uses the default flags. An unterminated block or a lone slash stays
    // in place, so the next token check rejects the document.
    fn space(&mut self) {
        loop {
            self.rest = self.rest.trim_start_matches([' ', '\t', '\n', '\r']);
            if self.mode == Mode::Archive {
                break;
            }
            if let Some(line) = self.rest.strip_prefix("//") {
                self.rest = line.find('\n').map_or("", |end| &line[end..]);
            } else if let Some(block) = self.rest.strip_prefix("/*") {
                let Some(end) = block.find("*/") else {
                    break;
                };
                self.rest = &block[end + 2..];
            } else {
                break;
            }
        }
    }

    fn take(&mut self, ch: char) -> Option<()> {
        self.rest = self.rest.strip_prefix(ch)?;
        Some(())
    }

    fn next(&mut self) -> Option<char> {
        let mut chars = self.rest.chars();
        let ch = chars.next()?;
        self.rest = chars.as_str();
        Some(ch)
    }

    fn hex4(&mut self) -> Option<u32> {
        let mut code = 0;
        for _ in 0..4 {
            code = code * 16 + self.next()?.to_digit(16)?;
        }
        Some(code)
    }

    fn unicode_escape(&mut self) -> Option<char> {
        let high = self.hex4()?;
        if !(0xd800..=0xdbff).contains(&high) {
            return char::from_u32(high);
        }
        self.take('\\')?;
        self.take('u')?;
        let low = self.hex4()?;
        if !(0xdc00..=0xdfff).contains(&low) {
            return None;
        }
        char::from_u32(0x10000 + ((high - 0xd800) << 10) + low - 0xdc00)
    }

    fn string(&mut self) -> Option<String> {
        self.take('"')?;
        let mut value = String::new();
        loop {
            value.push(match self.next()? {
                '"' => {
                    // ChArchiveInJSON consumes NUL-terminated RapidJSON strings.
                    if self.mode == Mode::Archive && value.contains('\0') {
                        return None;
                    }
                    return Some(value);
                }
                '\\' => match self.next()? {
                    ch @ ('"' | '\\' | '/') => ch,
                    'b' => '\u{8}',
                    'f' => '\u{c}',
                    'n' => '\n',
                    'r' => '\r',
                    't' => '\t',
                    'u' => self.unicode_escape()?,
                    _ => return None,
                },
                '\0'..='\u{1f}' => return None,
                ch => ch,
            });
        }
    }

    fn digits(&mut self) -> Option<()> {
        let before = self.rest.len();
        self.rest = self.rest.trim_start_matches(|ch: char| ch.is_ascii_digit());
        (self.rest.len() < before).then_some(())
    }

    fn number(&mut self) -> Option<f64> {
        // Validate JSON grammar first, since f64 also accepts e.g. +1 or 1.
        let start = self.rest;
        self.take('-');
        if self.take('0').is_none() {
            self.digits()?;
        }
        if self.take('.').is_some() {
            self.digits()?;
        }
        if self.take('e').is_some() || self.take('E').is_some() {
            if self.take('-').is_none() {
                self.take('+');
            }
            self.digits()?;
        }
        let value = start[..start.len() - self.rest.len()].parse::<f64>().ok()?;
        value.is_finite().then_some(value)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn archive_roundtrip_and_mutation() {
        let input = r#"{"z":[],"a":{"bodies":[{"id":1000000001,"mass":2,"fixed":false},
            {"id":4294967295,"mass":3.5,"fixed":true}],"values":[1,2e-30,-0.0]},
            "name\"":"\ud83d\ude80\\\n\t\u001f"}"#;
        let original = Object::parse_archive(input).unwrap();
        assert_eq!(original.keys().collect::<Vec<_>>(), ["a", "name\"", "z"]);
        assert_eq!(original.string("name\""), Some("🚀\\\n\t\u{1f}"));
        assert!(original.empty_array("z"));
        assert!(!original.empty_array("a") && !original.empty_array("missing"));
        assert!(original.objects("z").unwrap().is_empty());
        assert!(original.numbers("z").unwrap().is_empty());
        let mut copy = original.clone();
        assert!(copy.objects_mut("z").unwrap().is_empty());
        let bodies = copy.object_mut("a").unwrap().objects_mut("bodies").unwrap();
        assert_eq!(bodies[0].id("id"), Some(1000000001));
        assert_eq!(bodies[1].id("id"), Some(u32::MAX));
        assert!(bodies[0].set_number("fixed", 1.).is_none());
        assert!(bodies[0].set_number("absent", 1.).is_none());
        assert!(bodies[0].set_number("mass", f64::INFINITY).is_none());
        assert_eq!(bodies[0].number("mass"), Some(2.));
        bodies[0].set_number("mass", 1.25).unwrap();
        bodies[1].set_number("mass", f64::MIN_POSITIVE).unwrap();
        let exported = copy.to_archive().unwrap();
        assert_ne!(original.to_archive().unwrap(), exported);
        let parsed = Object::parse_archive(&exported).unwrap();
        assert_eq!(parsed.to_archive().unwrap(), exported);
        assert_eq!(parsed.string("name\""), original.string("name\""));
        let a = parsed.object("a").unwrap();
        assert_eq!(a.numbers("values").unwrap(), [1., 2e-30, -0.]);
        let bodies = a.objects("bodies").unwrap();
        assert_eq!(bodies[0].number("mass"), Some(1.25));
        assert_eq!(bodies[1].number("mass"), Some(f64::MIN_POSITIVE));
        assert_eq!(bodies[1].boolean("fixed"), Some(true));
        assert_eq!(bodies[1].id("id"), Some(u32::MAX));
    }

    #[test]
    fn archive_integer_identifiers_require_exact_tokens() {
        for token in [
            "-1",
            "4294967296",
            "1.0",
            "1e0",
            "1.00000000000000001",
            "1e-400",
            "true",
            "[]",
        ] {
            let root = Object::parse_archive(&format!(r#"{{"id":{token}}}"#)).unwrap();
            assert_eq!(root.id("id"), None);
            assert_eq!(
                Object::parse_archive(&root.to_archive().unwrap())
                    .unwrap()
                    .id("id"),
                None
            );
        }
        let tags =
            Object::parse_archive(r#"{"tag":-1,"n":-2147483648,"overflow":2147483648,"real":3.0}"#)
                .unwrap();
        assert_eq!(tags.signed("tag"), Some(-1));
        assert_eq!(tags.signed("n"), Some(i32::MIN));
        assert_eq!(tags.signed("overflow"), None);
        assert_eq!(tags.signed("real"), None);
        let wide = r#"{"id":18446744073709551615,"version":0}"#;
        let root = Object::parse_archive(wide).unwrap();
        assert_eq!(root.id("version"), Some(0));
        assert_eq!(root.to_archive().unwrap(), wide);
    }

    #[test]
    fn archives_are_strict_and_depth_limited() {
        assert!(Object::parse_vehicle(r#"{"x":[]}"#).is_none());
        for input in [
            "{}// comment",
            r#"{"x":/* comment */0}"#,
            r#"{"x":"\ud800"}"#,
            r#"{"x":"\udc00"}"#,
            r#"{"x\u0000":true}"#,
            r#"{"x":"\u0000"}"#,
            r#"{"x":[{"🚀":0,"\ud83d\ude80":1}]}"#,
            r#"{"x":null}"#,
            r#"{"x":01}"#,
            r#"{"x":1e400}"#,
            r#"{"x":[1e400]}"#,
            r#"{"x":[1,{}]}"#,
            r#"{"x":[{},1]}"#,
            r#"{"x":[{} ,]}"#,
            r#"{"x":[true]}"#,
            r#"{"x":[[]]}"#,
            r#"{"x":["text"]}"#,
        ] {
            assert!(Object::parse_archive(input).is_none(), "{input}");
        }
        let deep = format!(
            "{}{{}}{}",
            r#"{"a":["#.repeat(MAX_OBJECT_DEPTH / 2),
            "]}".repeat(MAX_OBJECT_DEPTH / 2)
        );
        assert!(Object::parse_archive(&deep).is_none());
    }

    #[test]
    fn vehicle_components_and_mounts() {
        let chassis = Object::parse_vehicle(include_str!(
            "../../data/vehicle/Polaris/Polaris_Chassis.json"
        ))
        .unwrap();
        let components = chassis.objects("Components").unwrap();
        assert_eq!(components.len(), 1);
        let body = &components[0];
        assert_eq!(body.boolean("Void"), Some(false));
        let frame = body.object("Centroidal Frame").unwrap();
        assert_eq!(
            frame.vector("Location"),
            Some(Vec3::new(-1.6399537, 0., 0.7667115704))
        );
        assert_eq!(frame.numbers("Orientation").unwrap(), &[1., 0., 0., 0.]);
        assert!(frame.vector("Orientation").is_none());
        assert!(frame.objects("Location").is_none());

        let vehicle = Object::parse_vehicle(include_str!(
            "../../data/vehicle/hmmwv/vehicle/HMMWV_Vehicle_4WD.json"
        ))
        .unwrap();
        let axles = vehicle.objects("Axles").unwrap();
        assert_eq!(axles.len(), 2);
        assert_eq!(
            axles[0].vector("Suspension Location"),
            Some(Vec3::X * 1.688965)
        );
        assert_eq!(
            axles[1].numbers("Suspension Location").unwrap(),
            &[-1.688965, 0., 0.]
        );
        let drive = vehicle.object("Driveline").unwrap();
        assert_eq!(drive.numbers("Suspension Indexes").unwrap(), &[0., 1.]);
        assert!(drive.vector("Suspension Indexes").is_none());
    }

    #[test]
    fn vehicle_arrays_are_homogeneous_and_count_toward_depth() {
        let text = r#"{"a":[{"v":[{"key":true}, // pair
            {"key":false}]}]}"#;
        let root = Object::parse_vehicle(text).unwrap();
        let objects = root.objects("a").unwrap()[0].objects("v").unwrap();
        assert_eq!(objects[0].boolean("key"), Some(true));
        assert_eq!(objects[1].boolean("key"), Some(false));
        for other in [
            Object::parse,
            Object::parse_nested,
            Object::parse_tabulated,
            Object::parse_suspension,
        ] {
            assert!(other(r#"{"x":[{}]}"#).is_none());
        }
        for bad in [
            r#"{"a":[{"k":true,"\u006b":false}]}"#,
            r#"{"a":[{}],"a":[1]}"#,
            r#"{"a":[{},1]}"#,
            r#"{"a":[1,{}]}"#,
            r#"{"a":[[1,2]]}"#,
            r#"{"a":[1,2,1e500]}"#,
            r#"{"a":[{},]}"#,
            r#"{"a":[false]}"#,
        ] {
            assert!(Object::parse_vehicle(bad).is_none(), "{bad}");
        }
        let nested = |n| format!("{}{{}}{}", r#"{"a":["#.repeat(n), "]}".repeat(n));
        assert!(Object::parse_vehicle(&nested((MAX_OBJECT_DEPTH - 1) / 2)).is_some());
        assert!(Object::parse_vehicle(&nested(MAX_OBJECT_DEPTH / 2)).is_none());
    }

    #[test]
    fn rectangular_shock_maps_are_specific_to_suspensions() {
        let text = r#"{"Deformation":[0,1,2],"Map Data":[[0,2,3,4],[1,5,6,7]],
                       "curve":[[0,0],[1,1]],"point":[0,1,2]}"#;
        let part = Object::parse_suspension(text).unwrap();
        assert_eq!(part.numbers("Deformation").unwrap(), &[0., 1., 2.]);
        assert_eq!(part.table("Map Data").unwrap()[1], [1., 5., 6., 7.]);
        assert_eq!(part.pairs("curve").unwrap()[1], [1., 1.]);
        assert_eq!(part.vector("point"), Some(Vec3::new(0., 1., 2.)));
        assert!(Object::parse_tabulated(text).is_none());
        assert!(Object::parse_nested(text).is_none());
        for invalid in [
            r#"{"Map Data":[[0,1],[1,2,3]]}"#,
            r#"{"Map Data":[[],[]]}"#,
            r#"{"Map Data":[1,2,3]}"#,
            r#"{"Map Data":[[1,2],[2,1e999]]}"#,
            r#"{"Deformation":[[1,2]]}"#,
            r#"{"curve":[[1,2,3]]}"#,
        ] {
            assert!(Object::parse_suspension(invalid).is_none(), "{invalid}");
        }
    }

    #[test]
    fn suspension_flags_hardpoints_and_curves() {
        let root = Object::parse_suspension(
            r#"{"flag":false, // mount
            "link":{"fixed":true,"com":[1,2,3],"mass":1.5,"curve":[[-1,0],[2,4]]}}"#,
        )
        .unwrap();
        let link = root.object("link").unwrap();
        assert_eq!(root.boolean("flag"), Some(false));
        assert_eq!(link.boolean("fixed"), Some(true));
        assert_eq!(link.boolean("mass"), None);
        assert_eq!(link.number("mass"), Some(1.5));
        assert_eq!(link.vector("com"), Some(Vec3::new(1., 2., 3.)));
        assert_eq!(link.pairs("curve"), Some([[-1., 0.], [2., 4.]].as_slice()));
        for old in [Object::parse, Object::parse_nested, Object::parse_tabulated] {
            assert!(old(r#"{"flag":false}"#).is_none());
        }
        for item in [
            "True",
            "false0",
            "t",
            "null",
            "[true,1,0]",
            "[0,1]",
            "[[0,1,2]]",
            "[[1,2],3]",
        ] {
            assert!(Object::parse_suspension(&format!(r#"{{"v":{item}}}"#)).is_none());
        }
    }

    #[test]
    fn powertrain_maps_and_commented_gears() {
        let engine = Object::parse_tabulated(include_str!(
            "../../data/vehicle/hmmwv/powertrain/HMMWV_EngineSimpleMap.json"
        ))
        .unwrap();
        assert_eq!(engine.pairs("Map Full Throttle").unwrap()[0], [-100., 300.]);
        assert_eq!(engine.pairs("Map Zero Throttle").unwrap().len(), 6);
        assert_eq!(engine.numbers("Map Full Throttle"), None);
        let text =
            include_str!("../../data/vehicle/audi/json/audi_AutomaticTransmissionSimpleMap.json");
        let transmission = Object::parse_tabulated(text).unwrap();
        let gears = transmission.object("Gear Box").unwrap();
        assert_eq!(
            gears.numbers("Forward Gear Ratios").unwrap(),
            &[0.294, 0.364, 0.565, 1.075, 1.429, 1.516]
        );
        assert_eq!(
            gears.pairs("Shift Points Map RPM").unwrap()[5],
            [2000., 6500.]
        );
        assert_eq!(gears.pairs("Forward Gear Ratios"), None);
    }

    #[test]
    fn powertrain_comments_apply_between_tokens_only() {
        let text =
            "// header\r\n{\"Name\":\"a//b\", // info\r\n \"map\": [[1, // y\n -3e2]]} // end";
        let root = Object::parse_tabulated(text).unwrap();
        // As in RapidJSON, only a line feed ends a line comment.
        assert!(Object::parse_tabulated(&text.replace("\r\n \"map", "\r \"map")).is_none());
        assert_eq!(root.string("Name"), Some("a//b"));
        assert_eq!(root.pairs("map").unwrap(), &[[1., -300.]]);
        for strict in [Object::parse, Object::parse_nested] {
            assert!(strict("{} // comment").is_some());
            assert!(strict("{/* a */\"n\":/**/1} /* b */").is_some());
            assert!(strict("{} /* open").is_none());
            assert!(strict("{} / ").is_none());
            assert!(strict(r#"{"x":[[1,2]]}"#).is_none());
            assert!(strict(r#"{"x":[1,2]}"#).is_none());
        }
        assert_eq!(
            Object::parse_tabulated("{\"n\":/* a // b */ 2 /***/}")
                .unwrap()
                .number("n"),
            Some(2.)
        );
        assert!(Object::parse_tabulated("{\"n\":1e// comment\n2}").is_none());
        assert!(Object::parse_tabulated(r#"{"a":1,"\u0061":[2]}"#).is_none());
    }

    #[test]
    fn powertrain_arrays_are_homogeneous_and_nonrecursive() {
        for invalid in [
            "[]",
            "[1,]",
            "[1,1e400]",
            "[1,[2,3]]",
            "[[1,2],3]",
            "[[1,2,3]]",
            "[[1]]",
            "[[1,2],]",
            "[[[1,2]]]",
            "[{}]",
            r#"["1","2"]"#,
        ] {
            let text = format!(r#"{{"v":{invalid}}}"#);
            assert!(Object::parse_tabulated(&text).is_none(), "{text}");
        }
        let deep = format!(
            "{}[1]{}",
            r#"{"x":"#.repeat(MAX_OBJECT_DEPTH + 1),
            "}".repeat(MAX_OBJECT_DEPTH + 1)
        );
        assert!(Object::parse_tabulated(&deep).is_none());
    }

    #[test]
    fn wheeled_driveline_fields_require_nested_mode() {
        for text in [
            include_str!("../../data/vehicle/generic/driveline/Driveline2WD.json"),
            include_str!("../../data/vehicle/generic/driveline/Driveline4WD.json"),
        ] {
            assert!(Object::parse(text).is_none());
            let root = Object::parse_nested(text).unwrap();
            let axes = root.object("Shaft Direction").unwrap();
            assert_eq!(axes.vector("Motor Block"), Some(Vec3::X));
            assert_eq!(axes.vector("Axle"), Some(Vec3::Y));
            assert_eq!(
                root.object("Shaft Inertia").unwrap().number("Driveshaft"),
                Some(0.5)
            );
            assert_eq!(root.vector("Shaft Direction"), None);
            assert!(axes.object("Axle").is_none());
            assert_eq!(axes.number_or("Axle", 1.), None);
        }
    }

    #[test]
    fn triples_are_finite_numbers_with_exact_arity() {
        let text = r#"{"v": [ -1.25e-2 , 2E+1, 0 ]}"#;
        assert!(Object::parse(text).is_none());
        assert_eq!(
            Object::parse_nested(text).unwrap().vector("v"),
            Some(Vec3::new(-0.0125, 20., 0.))
        );
        for values in [
            "",
            "1,2",
            "1,2,3,4",
            "0,1,2,",
            "1,,2",
            "1,2,3e400",
            "1,2,01",
            "1,2,true",
            "1,2,{}",
            "1,2,[1,2,3]",
            r#"1,"2",3"#,
        ] {
            let text = format!(r#"{{"v":[{values}]}}"#);
            assert!(Object::parse_nested(&text).is_none(), "{text}");
        }
    }

    #[test]
    fn suspension_component_arrays_are_typed_and_bounded() {
        let text = r#"{"Joints":[{"Body1":"Chassis","Body2":["Knuckle", "Left"],"Rotation":[1,0,0,0]}],"Distance Constraints":[]}"#;
        let root = Object::parse_suspension(text).unwrap();
        assert!(root.objects("Distance Constraints").unwrap().is_empty());
        let joint = &root.objects("Joints").unwrap()[0];
        assert_eq!(joint.string("Body1"), Some("Chassis"));
        assert_eq!(joint.strings("Body2").unwrap(), ["Knuckle", "Left"]);
        assert_eq!(joint.numbers("Rotation").unwrap(), [1., 0., 0., 0.]);
        assert!(Object::parse_vehicle(text).is_none());
        for invalid in [
            r#"{"Bodies":[{}, 0]}"#,
            r#"{"TSDAs":[{},]}"#,
            r#"{"RSDAs":[{"name":1,"name":2}]}"#,
            r#"{"Primitives":[[1,2]]}"#,
            r#"{"Rotation":[1,0,0]}"#,
            r#"{"Body1":["A"]}"#,
            r#"{"Body2":["A", 1]}"#,
            r#"{"Body2":["A", "Left", "Right"]}"#,
            r#"{"Other":[{}]}"#,
        ] {
            assert!(Object::parse_suspension(invalid).is_none(), "{invalid}");
        }
        let nested = |n| format!("{}{{}}{}", r#"{"Bodies":["#.repeat(n), "]}".repeat(n));
        assert!(Object::parse_suspension(&nested((MAX_OBJECT_DEPTH - 1) / 2)).is_some());
        assert!(Object::parse_suspension(&nested(MAX_OBJECT_DEPTH / 2)).is_none());
    }

    #[test]
    fn nested_keys_and_depth_are_checked() {
        for text in [
            r#"{"v":{"x":1,"\u0078":2}}"#,
            r#"{"v":{},"v":[1,2,3]}"#,
            r#"{"v":{"x":1,}}"#,
            r#"{"v":{}"#,
            r#"{"v":{}}{}"#,
        ] {
            assert!(Object::parse_nested(text).is_none(), "{text}");
        }
        let nested = |levels| format!("{}0{}", r#"{"x":"#.repeat(levels), "}".repeat(levels));
        assert!(Object::parse_nested(&nested(MAX_OBJECT_DEPTH)).is_some());
        assert!(Object::parse_nested(&nested(MAX_OBJECT_DEPTH + 1)).is_none());
        assert!(Object::parse(r#"{"x":{}}"#).is_none());
    }
}
