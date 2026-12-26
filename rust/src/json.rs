//! A small RFC 8259 JSON reader and writer for message bodies (rosbridge
//! operations and the Wasm bridge of SynChrono). Integers that fit in
//! 64 bits keep their exact value: [Value::Int] up to `i64::MAX`,
//! [Value::UInt] from there to `u64::MAX`, as RapidJSON keeps them for
//! ChArchiveInJSON. A number with a fraction or an exponent, or an integer
//! beyond `u64`, becomes a double. Objects keep their key
//! order and reject duplicate keys. Nesting is limited to 64 levels.
//!
//! JSON has no text for NaN or infinity. [Value::write] writes `null`
//! for a non-finite double, and a reader that expects a number can map
//! `null` back to NaN.

const MAX_DEPTH: usize = 64;

#[derive(Clone, Debug, PartialEq)]
pub enum Value {
    Null,
    Bool(bool),
    Int(i64),
    /// An integer above `i64::MAX` that fits in 64 bits.
    UInt(u64),
    Float(f64),
    Str(String),
    Array(Vec<Value>),
    Object(Vec<(String, Value)>),
}

impl Value {
    /// Parse one complete document. `None` for any syntax error, trailing
    /// text, a duplicate key or a document nested deeper than 64 levels.
    pub fn parse(text: &str) -> Option<Self> {
        Self::document(text, false, false)
    }

    /// [`Value::parse`] that keeps a repeated key, as RapidJSON parses with
    /// `kParseDefaultFlags`: every member stays in the object and [`Value::get`] finds the
    /// first, as the linear `FindMember` of RapidJSON does (`ChArchiveInJSON`).
    pub fn parse_keep_duplicates(text: &str) -> Option<Self> {
        Self::document(text, false, true)
    }

    /// [`Value::parse`] with `//` line and `/* */` block comments wherever whitespace may stand, as rapidjson
    /// parses with `kParseCommentsFlag` (Chrono's `ReadFileJSON`). An unterminated block comment is an error.
    pub fn parse_with_comments(text: &str) -> Option<Self> {
        Self::document(text, true, false)
    }

    fn document(text: &str, comments: bool, duplicates: bool) -> Option<Self> {
        let mut p = Parser {
            bytes: text.as_bytes(),
            at: 0,
            comments,
            duplicates,
        };
        let value = p.value(0)?;
        p.space();
        (p.at == p.bytes.len()).then_some(value)
    }

    pub fn get(&self, key: &str) -> Option<&Value> {
        match self {
            Value::Object(fields) => fields.iter().find(|(k, _)| k == key).map(|(_, v)| v),
            _ => None,
        }
    }

    pub fn as_f64(&self) -> Option<f64> {
        match self {
            Value::Int(i) => Some(*i as f64),
            Value::UInt(u) => Some(*u as f64),
            Value::Float(f) => Some(*f),
            _ => None,
        }
    }

    pub fn as_i64(&self) -> Option<i64> {
        match self {
            Value::Int(i) => Some(*i),
            Value::Float(f) if f.fract() == 0. && f.abs() < 9.0e15 => Some(*f as i64),
            _ => None,
        }
    }

    pub fn as_str(&self) -> Option<&str> {
        match self {
            Value::Str(s) => Some(s),
            _ => None,
        }
    }

    pub fn as_bool(&self) -> Option<bool> {
        match self {
            Value::Bool(b) => Some(*b),
            _ => None,
        }
    }

    pub fn as_array(&self) -> Option<&[Value]> {
        match self {
            Value::Array(items) => Some(items),
            _ => None,
        }
    }

    pub fn object(fields: Vec<(&str, Value)>) -> Value {
        Value::Object(fields.into_iter().map(|(k, v)| (k.to_owned(), v)).collect())
    }

    /// Append the document text. A non-finite double is written as `null`.
    pub fn write(&self, out: &mut String) {
        match self {
            Value::Null => out.push_str("null"),
            Value::Bool(b) => out.push_str(if *b { "true" } else { "false" }),
            Value::Int(i) => out.push_str(&i.to_string()),
            Value::UInt(u) => out.push_str(&u.to_string()),
            Value::Float(f) if f.is_finite() => out.push_str(&f.to_string()),
            Value::Float(_) => out.push_str("null"),
            Value::Str(s) => write_string(s, out),
            Value::Array(items) => {
                out.push('[');
                for (i, item) in items.iter().enumerate() {
                    if i > 0 {
                        out.push(',');
                    }
                    item.write(out);
                }
                out.push(']');
            }
            Value::Object(fields) => {
                out.push('{');
                for (i, (key, value)) in fields.iter().enumerate() {
                    if i > 0 {
                        out.push(',');
                    }
                    write_string(key, out);
                    out.push(':');
                    value.write(out);
                }
                out.push('}');
            }
        }
    }

    pub fn to_text(&self) -> String {
        let mut out = String::new();
        self.write(&mut out);
        out
    }
}

pub(crate) fn write_string(text: &str, out: &mut String) {
    out.push('"');
    for c in text.chars() {
        match c {
            '"' => out.push_str("\\\""),
            '\\' => out.push_str("\\\\"),
            '\n' => out.push_str("\\n"),
            '\r' => out.push_str("\\r"),
            '\t' => out.push_str("\\t"),
            c if u32::from(c) < 0x20 => out.push_str(&format!("\\u{:04x}", u32::from(c))),
            c => out.push(c),
        }
    }
    out.push('"');
}

/// Read the JSON string token at the start of `text`. Returns the decoded
/// string and the number of bytes consumed. Shared with the typed reader
/// of vehicle descriptions.
pub(crate) fn lex_string(text: &str) -> Option<(String, usize)> {
    let mut p = Parser {
        bytes: text.as_bytes(),
        at: 0,
        comments: false,
        duplicates: false,
    };
    let value = p.string()?;
    Some((value, p.at))
}

/// Length in bytes of the JSON number token at the start of `text`, and
/// whether it is an integer token (no fraction or exponent).
pub(crate) fn lex_number(text: &str) -> Option<(usize, bool)> {
    let mut p = Parser {
        bytes: text.as_bytes(),
        at: 0,
        comments: false,
        duplicates: false,
    };
    let integer = p.number_token()?;
    Some((p.at, integer))
}

/// Length in bytes of the whitespace at the start of `text` and, with `comments`, of the `//` line and `/* */` block
/// comments between it, as rapidjson's `SkipWhitespaceAndComments` with `kParseCommentsFlag`. An unterminated block
/// comment or a lone slash stays in place, so the next token check rejects the document. Shared with the typed reader
/// of vehicle descriptions.
pub(crate) fn space_len(text: &[u8], comments: bool) -> usize {
    let mut at = 0;
    loop {
        while matches!(text.get(at), Some(b' ' | b'\t' | b'\n' | b'\r')) {
            at += 1;
        }
        if !comments || text.get(at) != Some(&b'/') {
            return at;
        }
        match text.get(at + 1) {
            Some(b'/') => {
                at = text[at..]
                    .iter()
                    .position(|&b| b == b'\n')
                    .map_or(text.len(), |end| at + end);
            }
            Some(b'*') => match text[at + 2..].windows(2).position(|w| w == b"*/") {
                Some(end) => at += 2 + end + 2,
                None => return at,
            },
            _ => return at,
        }
    }
}

/// Whether two fields share a key, and the number of key comparisons made. The keys are sorted by reference, so the
/// check is O(n log n) in the field count and leaves the field order unchanged.
fn has_duplicate_key(fields: &[(String, Value)]) -> (bool, usize) {
    let mut comparisons = 0;
    if fields.len() < 2 {
        return (false, comparisons);
    }
    let mut keys: Vec<&str> = fields.iter().map(|(k, _)| k.as_str()).collect();
    keys.sort_unstable_by(|a, b| {
        comparisons += 1;
        a.cmp(b)
    });
    comparisons += keys.len() - 1;
    (keys.windows(2).any(|w| w[0] == w[1]), comparisons)
}

struct Parser<'a> {
    bytes: &'a [u8],
    at: usize,
    comments: bool,
    /// Keep a repeated key instead of refusing the document.
    duplicates: bool,
}

impl Parser<'_> {
    fn space(&mut self) {
        self.at += space_len(&self.bytes[self.at..], self.comments);
    }

    fn eat(&mut self, byte: u8) -> Option<()> {
        (self.bytes.get(self.at) == Some(&byte)).then(|| self.at += 1)
    }

    fn word(&mut self, word: &str, value: Value) -> Option<Value> {
        let end = self.at + word.len();
        (self.bytes.get(self.at..end)? == word.as_bytes()).then(|| {
            self.at = end;
            value
        })
    }

    fn value(&mut self, depth: usize) -> Option<Value> {
        if depth > MAX_DEPTH {
            return None;
        }
        self.space();
        match *self.bytes.get(self.at)? {
            b'n' => self.word("null", Value::Null),
            b't' => self.word("true", Value::Bool(true)),
            b'f' => self.word("false", Value::Bool(false)),
            b'"' => self.string().map(Value::Str),
            b'[' => {
                self.at += 1;
                let mut items = Vec::new();
                self.space();
                if self.eat(b']').is_some() {
                    return Some(Value::Array(items));
                }
                loop {
                    items.push(self.value(depth + 1)?);
                    self.space();
                    if self.eat(b',').is_none() {
                        self.eat(b']')?;
                        return Some(Value::Array(items));
                    }
                }
            }
            b'{' => {
                self.at += 1;
                let mut fields: Vec<(String, Value)> = Vec::new();
                self.space();
                if self.eat(b'}').is_some() {
                    return Some(Value::Object(fields));
                }
                loop {
                    self.space();
                    let key = self.string()?;
                    self.space();
                    self.eat(b':')?;
                    fields.push((key, self.value(depth + 1)?));
                    self.space();
                    if self.eat(b',').is_none() {
                        self.eat(b'}')?;
                        return (self.duplicates || !has_duplicate_key(&fields).0)
                            .then_some(Value::Object(fields));
                    }
                }
            }
            b'-' | b'0'..=b'9' => self.number(),
            _ => None,
        }
    }

    fn digits(&mut self) -> usize {
        let start = self.at;
        while self.bytes.get(self.at).is_some_and(u8::is_ascii_digit) {
            self.at += 1;
        }
        self.at - start
    }

    fn number(&mut self) -> Option<Value> {
        let start = self.at;
        let integer = self.number_token()?;
        let text = std::str::from_utf8(&self.bytes[start..self.at]).ok()?;
        if integer {
            if let Ok(i) = text.parse::<i64>() {
                return Some(Value::Int(i));
            }
            if let Ok(u) = text.parse::<u64>() {
                return Some(Value::UInt(u));
            }
        }
        let f: f64 = text.parse().ok()?;
        f.is_finite().then_some(Value::Float(f))
    }

    // Consume one RFC 8259 number. True when it has no fraction or exponent.
    fn number_token(&mut self) -> Option<bool> {
        self.eat(b'-');
        let first = *self.bytes.get(self.at)?;
        let count = self.digits();
        if count == 0 || (first == b'0' && count > 1) {
            return None;
        }
        let mut integer = true;
        if self.eat(b'.').is_some() {
            integer = false;
            if self.digits() == 0 {
                return None;
            }
        }
        if matches!(self.bytes.get(self.at), Some(b'e' | b'E')) {
            integer = false;
            self.at += 1;
            if matches!(self.bytes.get(self.at), Some(b'+' | b'-')) {
                self.at += 1;
            }
            if self.digits() == 0 {
                return None;
            }
        }
        Some(integer)
    }

    fn hex4(&mut self) -> Option<u32> {
        let text = std::str::from_utf8(self.bytes.get(self.at..self.at + 4)?).ok()?;
        if !text.bytes().all(|b| b.is_ascii_hexdigit()) {
            return None;
        }
        self.at += 4;
        u32::from_str_radix(text, 16).ok()
    }

    fn string(&mut self) -> Option<String> {
        self.eat(b'"')?;
        // One allocation: a large text full of escapes must not grow by doubling.
        let (mut end, mut size) = (self.at, 0);
        while *self.bytes.get(end)? != b'"' {
            end += if self.bytes[end] == b'\\' { 2 } else { 1 };
            size += 1;
        }
        let mut out = String::with_capacity(size);
        loop {
            let run = self.at;
            while !matches!(self.bytes.get(self.at)?, b'"' | b'\\' | 0..=0x1f) {
                self.at += 1;
            }
            out.push_str(std::str::from_utf8(&self.bytes[run..self.at]).ok()?);
            match self.bytes[self.at] {
                b'"' => {
                    self.at += 1;
                    return Some(out);
                }
                b'\\' => {
                    self.at += 1;
                    let escape = *self.bytes.get(self.at)?;
                    self.at += 1;
                    out.push(match escape {
                        b'"' => '"',
                        b'\\' => '\\',
                        b'/' => '/',
                        b'b' => '\u{8}',
                        b'f' => '\u{c}',
                        b'n' => '\n',
                        b'r' => '\r',
                        b't' => '\t',
                        b'u' => {
                            let mut code = self.hex4()?;
                            if (0xd800..0xdc00).contains(&code) {
                                self.eat(b'\\')?;
                                self.eat(b'u')?;
                                let low = self.hex4()?;
                                if !(0xdc00..0xe000).contains(&low) {
                                    return None;
                                }
                                code = 0x10000 + ((code - 0xd800) << 10) + (low - 0xdc00);
                            }
                            char::from_u32(code)?
                        }
                        _ => return None,
                    });
                }
                _ => return None,
            }
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn a_string_of_escapes_takes_its_length_once() {
        let text = format!("\"{}\\u20ac\"", "\\\"".repeat(5000));
        let Some(Value::Str(s)) = Value::parse(&text) else {
            panic!()
        };
        assert_eq!(s, "\"".repeat(5000) + "\u{20ac}");
        assert!(s.capacity() < 5010, "{}", s.capacity());
        for cut in ["\"", "\"a", "\"\\", "\"\\\"", "\"\\u20"] {
            assert_eq!(Value::parse(cut), None);
        }
    }

    #[test]
    fn repeated_keys_are_kept_on_request_and_the_first_is_found() {
        let text = r#"{"a":1,"b":{"c":2,"c":3},"a":4}"#;
        assert_eq!(Value::parse(text), None);
        let v = Value::parse_keep_duplicates(text).unwrap();
        assert_eq!(v.get("a"), Some(&Value::Int(1)));
        assert_eq!(v.get("b").and_then(|b| b.get("c")), Some(&Value::Int(2)));
        let Value::Object(fields) = &v else { panic!() };
        assert_eq!(fields.len(), 3);
    }

    #[test]
    fn duplicate_keys_are_found_in_n_log_n_comparisons() {
        // 50,000 keys: a scan for each key needs about 1.25e9 comparisons, sorting needs below n (log2 n + 1).
        let n = 50_000usize;
        let mut text = String::from("{");
        for i in 0..n {
            if i > 0 {
                text.push(',');
            }
            text.push_str(&format!("\"k{i}\":{i}"));
        }
        text.push('}');
        let v = Value::parse(&text).unwrap();
        let Value::Object(fields) = &v else { panic!() };
        assert_eq!(fields.len(), n);
        // The key order of the document is kept.
        assert!(fields
            .iter()
            .enumerate()
            .all(|(i, (k, val))| *k == format!("k{i}") && *val == Value::Int(i as i64)));
        let (duplicate, comparisons) = has_duplicate_key(fields);
        assert!(!duplicate);
        let bound = n * (n.ilog2() as usize + 2);
        assert!(comparisons <= bound, "{comparisons} > {bound}");
        // A duplicate anywhere is still rejected, also the first and the last key, and in a nested object.
        let last = text.replacen("}", ",\"k0\":1}", 1);
        assert!(Value::parse(&last).is_none());
        for bad in [
            r#"{"a":1,"a":2}"#,
            r#"{"a":1,"b":2,"a":3}"#,
            r#"{"x":{"a":1,"a":1}}"#,
            r#"[{"b":{},"b":[]}]"#,
        ] {
            assert!(Value::parse(bad).is_none(), "{bad}");
        }
        assert_eq!(has_duplicate_key(&[]), (false, 0));
        let ok = Value::parse(r#"{"b":1,"a":{"b":2},"c":[{"a":1}]}"#).unwrap();
        let Value::Object(fields) = &ok else { panic!() };
        assert_eq!(
            fields.iter().map(|(k, _)| k.as_str()).collect::<Vec<_>>(),
            ["b", "a", "c"]
        );
    }

    #[test]
    fn comments_stand_where_whitespace_may() {
        let text = "// head\n{ /* a */ \"k\" : /* b */ \"x//y/*z*/\" // tail\n, \"n\": [1, /**/ 2] } // end";
        assert!(Value::parse(text).is_none());
        let v = Value::parse_with_comments(text).unwrap();
        assert_eq!(v.get("k").and_then(Value::as_str), Some("x//y/*z*/"));
        assert_eq!(
            v.get("n"),
            Some(&Value::Array(vec![Value::Int(1), Value::Int(2)]))
        );
        // rapidjson rejects an unterminated block comment and a lone slash, also after the document.
        for bad in ["{} /* open", "{\"k\": /* open 1}", "{} /", "{\"k\": / 1}"] {
            assert!(Value::parse_with_comments(bad).is_none(), "{bad}");
        }
        assert_eq!(space_len(b"  // x\n /* y */ z", true), 16);
        assert_eq!(space_len(b"  // x\n /* y */ z", false), 2);
    }

    #[test]
    fn integers_keep_every_64_bit_value() {
        let v = Value::parse("[9223372036854775807,9223372036854775808,18446744073709551615,18446744073709551616,-9223372036854775808]").unwrap();
        let items = v.as_array().unwrap();
        assert_eq!(items[0], Value::Int(i64::MAX));
        assert_eq!(items[1], Value::UInt(1 << 63));
        assert_eq!(items[2], Value::UInt(u64::MAX));
        assert_eq!(items[3], Value::Float(18446744073709551616.0));
        assert_eq!(items[4], Value::Int(i64::MIN));
        assert_eq!(items[2].as_i64(), None);
        assert_eq!(items[2].as_f64(), Some(u64::MAX as f64));
        assert_eq!(items[2].to_text(), "18446744073709551615");
    }
}
