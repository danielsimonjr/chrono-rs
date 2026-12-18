//! Strict, nonrecursive JSON reader for flat Chrono vehicle descriptions.
//! Accept only string and finite number values. Reject repeated decoded keys.
use std::collections::BTreeMap;

enum Value {
    Text(String),
    Number(f64),
}

pub(crate) struct Object(BTreeMap<String, Value>);

impl Object {
    pub(crate) fn parse(text: &str) -> Option<Self> {
        let mut input = Input(text);
        let mut fields = BTreeMap::new();
        input.space();
        input.take('{')?;
        input.space();
        if !input.0.starts_with('}') {
            loop {
                let key = input.string()?;
                input.space();
                input.take(':')?;
                input.space();
                let value = if input.0.starts_with('"') {
                    Value::Text(input.string()?)
                } else {
                    Value::Number(input.number()?)
                };
                if fields.insert(key, value).is_some() {
                    return None;
                }
                input.space();
                if input.take(',').is_none() {
                    break;
                }
                input.space();
            }
        }
        input.take('}')?;
        input.space();
        input.0.is_empty().then_some(Self(fields))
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
