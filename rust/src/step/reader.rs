//! Bounded ISO 10303-21 reader for a single ASCII DATA section.
use std::collections::BTreeMap;

pub(super) enum Value<'a> {
    Ref(u32),
    Text(&'a str),
    Number(f64),
    Token(&'a str),
    List(Vec<Value<'a>>),
    Typed(&'a str, Vec<Value<'a>>),
}
impl<'a> Value<'a> {
    pub fn id(&self) -> Option<u32> {
        if let Self::Ref(i) = self {
            Some(*i)
        } else {
            None
        }
    }
    pub fn text(&self) -> Option<&'a str> {
        if let Self::Text(v) = self {
            Some(v)
        } else {
            None
        }
    }
    pub fn number(&self) -> Option<f64> {
        if let Self::Number(n) = self {
            Some(*n)
        } else {
            None
        }
    }
    pub fn flag(&self) -> Option<bool> {
        match self {
            Self::Token(".T.") => Some(true),
            Self::Token(".F.") => Some(false),
            _ => None,
        }
    }
}

pub(super) struct Call<'a> {
    pub name: &'a str,
    pub args: Vec<Value<'a>>,
}
pub(super) struct Document<'a>(pub BTreeMap<u32, Vec<Call<'a>>>);

impl<'a> Document<'a> {
    pub fn call(&self, id: u32) -> Option<&Call<'a>> {
        let [c] = self.0.get(&id)?.as_slice() else {
            return None;
        };
        Some(c)
    }
    pub fn entity(&self, id: u32, name: &str) -> Option<&[Value<'a>]> {
        let c = self.call(id)?;
        (c.name == name).then_some(&c.args)
    }
    pub fn component(&self, id: u32, name: &str) -> Option<&[Value<'a>]> {
        self.0
            .get(&id)?
            .iter()
            .find(|c| c.name == name)
            .map(|c| c.args.as_slice())
    }
}

struct Reader<'a> {
    rest: &'a str,
    references: Vec<u32>,
    budget: usize,
}
impl<'a> Reader<'a> {
    fn skip(&mut self) -> Option<()> {
        loop {
            self.rest = self.rest.trim_start_matches(char::is_whitespace);
            if let Some(s) = self.rest.strip_prefix("/*") {
                self.rest = s.split_once("*/")?.1;
            } else {
                return Some(());
            }
        }
    }
    fn take(&mut self, text: &str) -> Option<bool> {
        self.skip()?;
        if let Some(s) = self.rest.strip_prefix(text) {
            self.rest = s;
            Some(true)
        } else {
            Some(false)
        }
    }
    fn require(&mut self, text: &str) -> Option<()> {
        self.take(text)?.then_some(())
    }
    fn word(&mut self, accept: impl Fn(u8) -> bool) -> Option<&'a str> {
        self.skip()?;
        let len = self.rest.bytes().take_while(|&b| accept(b)).count();
        if len == 0 || len > 128 {
            return None;
        }
        let (s, rest) = self.rest.split_at(len);
        self.rest = rest;
        Some(s)
    }
    fn name(&mut self) -> Option<&'a str> {
        let s = self.word(|b| b.is_ascii_uppercase() || b.is_ascii_digit() || b == b'_')?;
        s.as_bytes()[0].is_ascii_uppercase().then_some(s)
    }
    fn id(&mut self) -> Option<u32> {
        self.require("#")?;
        let id = self.word(|b| b.is_ascii_digit())?.parse().ok()?;
        (id != 0).then_some(id)
    }
    fn arguments(&mut self, depth: usize) -> Option<Vec<Value<'a>>> {
        if depth > 16 {
            return None;
        }
        self.require("(")?;
        let mut values = Vec::new();
        if self.take(")")? {
            return Some(values);
        }
        loop {
            self.budget = self.budget.checked_sub(1)?;
            self.skip()?;
            let v = match self.rest.as_bytes().first()? {
                b'#' => {
                    let id = self.id()?;
                    self.references.push(id);
                    Value::Ref(id)
                }
                b'\'' => {
                    let s = &self.rest[1..];
                    let mut end = 0;
                    loop {
                        end += s[end..].find('\'')?;
                        if !s[end + 1..].starts_with('\'') {
                            break;
                        }
                        end += 2;
                    }
                    self.rest = &s[end + 1..];
                    Value::Text(&s[..end])
                }
                b'$' | b'*' => {
                    let (s, rest) = self.rest.split_at(1);
                    self.rest = rest;
                    Value::Token(s)
                }
                b'.' => {
                    let s = self.rest;
                    self.rest = &s[1..];
                    self.name()?;
                    self.rest = self.rest.strip_prefix(".")?;
                    Value::Token(&s[..s.len() - self.rest.len()])
                }
                b'(' => Value::List(self.arguments(depth + 1)?),
                b'A'..=b'Z' => Value::Typed(self.name()?, self.arguments(depth + 1)?),
                _ => {
                    let x: f64 = self
                        .word(|b| b.is_ascii_digit() || matches!(b, b'.' | b'+' | b'-' | b'E'))?
                        .parse()
                        .ok()?;
                    if !x.is_finite() {
                        return None;
                    }
                    Value::Number(x)
                }
            };
            values.push(v);
            if self.take(")")? {
                return Some(values);
            }
            self.require(",")?;
        }
    }
    fn call(&mut self) -> Option<Call<'a>> {
        Some(Call {
            name: self.name()?,
            args: self.arguments(0)?,
        })
    }
}

/// Largest accepted file, in bytes.
pub const MAX_TEXT: usize = 16 << 20;
/// Largest entity count. The robot of demo_CAS_robot has 101,347.
const MAX_ENTITIES: usize = 200_000;
/// Largest count of parsed values, list items included. The robot has
/// about 620,000. A value takes 24 bytes in Wasm, so one list of this
/// length peaks at 36 MiB while its vector grows, and one call stays
/// below 96 MiB with a text of MAX_TEXT bytes.
const MAX_VALUES: usize = 1_000_000;

pub(super) fn read(text: &str) -> Option<Document<'_>> {
    if text.len() > MAX_TEXT || !text.is_ascii() || text.as_bytes().contains(&0) {
        return None;
    }
    let mut r = Reader {
        rest: text,
        references: Vec::new(),
        budget: MAX_VALUES,
    };
    r.require("ISO-10303-21;")?;
    r.require("HEADER;")?;
    for name in ["FILE_DESCRIPTION", "FILE_NAME", "FILE_SCHEMA"] {
        if r.call()?.name != name {
            return None;
        }
        r.require(";")?;
    }
    r.require("ENDSEC;")?;
    r.require("DATA;")?;
    let mut objects = BTreeMap::new();
    while !r.take("ENDSEC;")? {
        if objects.len() >= MAX_ENTITIES {
            return None;
        }
        let id = r.id()?;
        r.require("=")?;
        let mut calls = Vec::new();
        if r.take("(")? {
            loop {
                let call = r.call()?;
                if calls.len() >= 16 || calls.iter().any(|c: &Call| c.name == call.name) {
                    return None;
                }
                calls.push(call);
                if r.take(")")? {
                    break;
                }
            }
        } else {
            calls.push(r.call()?);
        }
        r.require(";")?;
        if objects.insert(id, calls).is_some() {
            return None;
        }
    }
    r.require("END-ISO-10303-21;")?;
    r.skip()?;
    if !r.rest.is_empty() || !r.references.iter().all(|id| objects.contains_key(id)) {
        return None;
    }
    Some(Document(objects))
}
