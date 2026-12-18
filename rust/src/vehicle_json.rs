//! Strict JSON subset for Chrono vehicle descriptions. Both modes reject
//! repeated decoded keys and nonfinite numbers.
use crate::math::Vec3;
use std::collections::BTreeMap;

const MAX_OBJECT_DEPTH: usize = 16;

enum Value {
    Text(String),
    Number(f64),
    Object(Object),
    Vector(Vec3),
}

pub(crate) struct Object(BTreeMap<String, Value>);

impl Object {
    /// Only string and number fields are accepted in flat descriptions.
    pub(crate) fn parse(text: &str) -> Option<Self> {
        Self::document(text, false)
    }

    /// Also accept nested objects and arrays of exactly three numbers.
    pub(crate) fn parse_nested(text: &str) -> Option<Self> {
        Self::document(text, true)
    }

    fn document(text: &str, nested: bool) -> Option<Self> {
        let mut input = Input(text);
        input.space();
        let object = input.object(nested, 1)?;
        input.space();
        input.0.is_empty().then_some(object)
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
            _ => None,
        }
    }

    /// Read common ChPart fields. A name, when present, must be a string.
    pub(crate) fn part(&self) -> Option<(&str, &str)> {
        if self.0.contains_key("Name") {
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

    pub(crate) fn number(&self, key: &str) -> Option<f64> {
        match self.0.get(key)? {
            Value::Number(v) => Some(*v),
            _ => None,
        }
    }

    /// Use the default only when the key is absent.
    pub(crate) fn number_or(&self, key: &str, default: f64) -> Option<f64> {
        if self.0.contains_key(key) {
            self.number(key)
        } else {
            Some(default)
        }
    }
}

struct Input<'a>(&'a str);

impl Input<'_> {
    fn object(&mut self, nested: bool, depth: usize) -> Option<Object> {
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
            let value = match self.0.as_bytes().first()? {
                b'"' => Value::Text(self.string()?),
                b'{' if nested => Value::Object(self.object(nested, depth + 1)?),
                b'[' if nested => Value::Vector(self.vector()?),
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

    fn vector(&mut self) -> Option<Vec3> {
        self.take('[')?;
        let mut values = [0.; 3];
        for (i, component) in values.iter_mut().enumerate() {
            if i > 0 {
                self.take(',')?;
            }
            self.space();
            *component = self.number()?;
            self.space();
        }
        self.take(']')?;
        let [x, y, z] = values;
        Some(Vec3::new(x, y, z))
    }

    fn space(&mut self) {
        self.0 = self.0.trim_start_matches([' ', '\t', '\n', '\r']);
    }

    fn take(&mut self, ch: char) -> Option<()> {
        self.0 = self.0.strip_prefix(ch)?;
        Some(())
    }

    fn next(&mut self) -> Option<char> {
        let mut chars = self.0.chars();
        let ch = chars.next()?;
        self.0 = chars.as_str();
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
                '"' => return Some(value),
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
        let before = self.0.len();
        self.0 = self.0.trim_start_matches(|ch: char| ch.is_ascii_digit());
        (self.0.len() < before).then_some(())
    }

    fn number(&mut self) -> Option<f64> {
        // Validate JSON grammar first, since f64 also accepts e.g. +1 or 1.
        let start = self.0;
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
        let value = start[..start.len() - self.0.len()].parse::<f64>().ok()?;
        value.is_finite().then_some(value)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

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
