//! Restricted block mappings, block sequences and flow sequences.
//!
//! One reader builds a [`Node`] tree, and [`At`] reads the tree with the conversion
//! rules of yaml-cpp (`as<double>`, `as<int>`, `as<bool>`, `as<std::string>`).
//! This is deliberately not a general YAML loader: no tags, anchors, aliases,
//! flow mappings, multiline scalars, escape sequences or multiple documents.
use std::cell::RefCell;
use std::collections::BTreeSet;

struct Line {
    indent: usize,
    value: String,
}

fn lines(text: &str) -> Option<Vec<Line>> {
    // yaml-cpp reads a leading UTF-8 byte order mark as part of the encoding.
    let text = text.strip_prefix('\u{feff}').unwrap_or(text);
    if text.len() > 1024 * 1024 {
        return None;
    }
    let mut lines = Vec::<Line>::new();
    let mut nesting = 0;
    for raw in text.lines() {
        let body = match raw.split_once('#') {
            Some((left, _)) if left.is_empty() || left.ends_with(' ') => left,
            Some(_) => return None,
            None => raw,
        };
        if !body.bytes().all(|b| b.is_ascii_graphic() || b == b' ') {
            return None;
        }
        let value = body.trim();
        if value.is_empty() {
            continue;
        }
        let indent = body.len() - body.trim_start().len();
        if nesting > 0 {
            let last = lines.last_mut()?;
            if indent < last.indent || (indent == last.indent && value != "]") {
                return None;
            }
            last.value.push(' ');
            last.value.push_str(value);
        } else {
            if lines.len() >= 32768 {
                return None;
            }
            let (indent, value) = if let Some(item) = value.strip_prefix("- ") {
                lines.push(Line {
                    indent,
                    value: "-".into(),
                });
                let item = item.trim_start();
                (indent + value.len() - item.len(), item)
            } else {
                (indent, value)
            };
            lines.push(Line {
                indent,
                value: value.into(),
            });
        }
        for byte in value.bytes() {
            match byte {
                b'[' => nesting += 1,
                b']' => nesting -= 1,
                _ => continue,
            }
            if !(0..=2).contains(&nesting) {
                return None;
            }
        }
    }
    (nesting == 0).then_some(lines)
}

/// One node of a parsed document. Mappings keep the order of the file and
/// their duplicate keys. A key without a value is `Null`.
#[derive(Clone, Debug, PartialEq)]
pub(crate) enum Node {
    Null,
    /// A plain or quoted scalar. `quote` is the quote character, if any.
    Scalar {
        text: String,
        quote: Option<char>,
    },
    /// A flow sequence (`[a, b]`) or a block sequence (`- a`).
    Seq {
        items: Vec<Node>,
        flow: bool,
    },
    Map(Vec<(String, Node)>),
}

const MAX_DEPTH: usize = 16;

fn key_char(c: u8) -> bool {
    c.is_ascii_alphanumeric() || b"_-".contains(&c)
}

// `key: rest` or `key:` with a bare key. Anything else is a scalar line.
fn entry(value: &str) -> Option<(&str, &str)> {
    let (key, rest) = value.split_once(':')?;
    (!key.is_empty() && key.bytes().all(key_char) && (rest.is_empty() || rest.starts_with(' ')))
        .then_some((key, rest))
}

fn plain(text: &str) -> Option<Node> {
    let text = text.trim();
    let first = *text.as_bytes().first()?;
    if b"{&*!|>%@`?,]}".contains(&first) || text.ends_with(':') || text.contains(": ") {
        return None;
    }
    if matches!(text, "~" | "null" | "Null" | "NULL") {
        return Some(Node::Null);
    }
    Some(Node::Scalar {
        text: text.into(),
        quote: None,
    })
}

fn quoted(text: &str) -> Option<Node> {
    let quote = text.chars().next()?;
    let inner = text.strip_prefix(quote)?.strip_suffix(quote)?;
    (!inner.contains([quote, '\\'])).then(|| Node::Scalar {
        text: inner.into(),
        quote: Some(quote),
    })
}

fn flow_seq(b: &[u8], i: &mut usize, depth: usize) -> Option<Node> {
    if depth > 2 {
        return None;
    }
    *i += 1;
    let mut items = Vec::new();
    loop {
        while b.get(*i) == Some(&b' ') {
            *i += 1;
        }
        match *b.get(*i)? {
            b']' => {
                *i += 1;
                break;
            }
            b'[' => items.push(flow_seq(b, i, depth + 1)?),
            q @ (b'"' | b'\'') => {
                let end = *i + 1 + b[*i + 1..].iter().position(|&c| c == q)?;
                items.push(quoted(std::str::from_utf8(&b[*i..=end]).ok()?)?);
                *i = end + 1;
            }
            _ => {
                let len = b[*i..].iter().position(|c| matches!(c, b',' | b']'))?;
                items.push(plain(std::str::from_utf8(&b[*i..*i + len]).ok()?)?);
                *i += len;
            }
        }
        while b.get(*i) == Some(&b' ') {
            *i += 1;
        }
        match *b.get(*i)? {
            b',' => *i += 1,
            b']' => {
                *i += 1;
                break;
            }
            _ => return None,
        }
    }
    Some(Node::Seq { items, flow: true })
}

fn value(text: &str) -> Option<Node> {
    match text.as_bytes().first()? {
        b'[' => {
            let mut i = 0;
            let node = flow_seq(text.as_bytes(), &mut i, 0)?;
            (i == text.len()).then_some(node)
        }
        b'"' | b'\'' => quoted(text),
        _ => plain(text),
    }
}

fn node(lines: &mut &[Line], depth: usize, item: bool) -> Option<Node> {
    let first = lines.first()?;
    let indent = first.indent;
    if depth > MAX_DEPTH || (depth == 0 && indent != 0) {
        return None;
    }
    if first.value == "-" {
        let mut items = Vec::new();
        while let Some((line, rest)) = lines.split_first() {
            if line.indent < indent || (line.indent == indent && line.value != "-") {
                break;
            }
            if line.indent != indent {
                return None;
            }
            *lines = rest;
            if lines.first()?.indent <= indent {
                return None;
            }
            items.push(node(lines, depth + 1, true)?);
        }
        return Some(Node::Seq { items, flow: false });
    }
    if entry(&first.value).is_none() {
        // A scalar line is only valid as a block sequence item.
        if !item {
            return None;
        }
        let item = value(&first.value)?;
        *lines = &lines[1..];
        return Some(item);
    }
    let mut entries = Vec::new();
    while let Some((line, rest)) = lines.split_first() {
        if line.indent < indent {
            break;
        }
        if line.indent != indent || line.value == "-" {
            return None;
        }
        let (key, tail) = entry(&line.value)?;
        *lines = rest;
        let child = if tail.is_empty() {
            // A block sequence may share the indent of its owning mapping key.
            match lines.first() {
                Some(c) if c.indent > indent || (c.indent == indent && c.value == "-") => {
                    node(lines, depth + 1, false)?
                }
                _ => Node::Null,
            }
        } else {
            value(tail.trim_start())?
        };
        entries.push((key.to_owned(), child));
    }
    Some(Node::Map(entries))
}

/// Parse a document whose root is a mapping.
pub(crate) fn tree(text: &str) -> Option<Node> {
    let lines = lines(text)?;
    let mut input = lines.as_slice();
    let root = node(&mut input, 0, false)?;
    (input.is_empty() && matches!(root, Node::Map(_))).then_some(root)
}

// ---------------------------------------------------------------------------
// Typed reading with the conversion rules of yaml-cpp.

/// A failed read: the path of the node and what was wrong with it.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct YamlError {
    pub path: String,
    pub message: String,
}

impl std::fmt::Display for YamlError {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        write!(f, "{}: {}", self.path, self.message)
    }
}

impl std::error::Error for YamlError {}

/// What a reader consumed and what it noticed while reading one document set.
/// `notes` lists values that the C++ parser accepts but silently replaces or drops.
pub struct Context {
    used: RefCell<BTreeSet<String>>,
    notes: RefCell<Vec<String>>,
}

impl Context {
    pub fn new() -> Self {
        Self {
            used: RefCell::default(),
            notes: RefCell::default(),
        }
    }

    pub fn into_notes(self) -> Vec<String> {
        self.notes.into_inner()
    }

    /// Paths of the mapping keys of `root` that no `At` call has read.
    pub(crate) fn unread(&self, name: &str, root: &Node) -> Vec<String> {
        fn walk(node: &Node, path: &str, used: &BTreeSet<String>, out: &mut Vec<String>) {
            match node {
                Node::Map(entries) => {
                    for (key, child) in entries {
                        let p = format!("{path}.{key}");
                        if used.contains(&p) {
                            walk(child, &p, used, out);
                        } else {
                            out.push(p);
                        }
                    }
                }
                Node::Seq { items, .. } => {
                    for (i, child) in items.iter().enumerate() {
                        walk(child, &format!("{path}[{i}]"), used, out);
                    }
                }
                _ => {}
            }
        }
        let mut out = Vec::new();
        walk(root, name, &self.used.borrow(), &mut out);
        out
    }

    pub(crate) fn note(&self, text: String) {
        self.notes.borrow_mut().push(text);
    }
}

/// A position in a document: read-only access that records which keys were read.
#[derive(Clone)]
pub struct At<'a> {
    node: &'a Node,
    path: String,
    ctx: &'a Context,
}

/// The scalar as `stream >> std::noskipws >> value` and `(stream >> std::ws).eof()` of yaml-cpp see it
/// (convert.h:148 and :162): leading white space fails, trailing white space is allowed.
fn stream_text(text: &str) -> &str {
    text.trim_end_matches(crate::driver::C_SPACE)
}

/// The accepted form of `std::stringstream >> double` of yaml-cpp: the whole scalar, up to trailing white space, is
/// one token of [crate::driver::istream_number_len]. No hex, inf or nan.
fn stream_float(text: &str) -> Option<&str> {
    let text = stream_text(text);
    (crate::driver::istream_number_len(text)? == text.len()).then_some(text)
}

/// The scalars that `convert<double>` and `convert<float>` of yaml-cpp accept after the stream fails
/// (`IsInfinity`, `IsNegativeInfinity` and `IsNaN` of convert.h), matched on the whole scalar.
fn special_float(text: &str) -> Option<f64> {
    match text {
        ".inf" | ".Inf" | ".INF" | "+.inf" | "+.Inf" | "+.INF" => Some(f64::INFINITY),
        "-.inf" | "-.Inf" | "-.INF" => Some(f64::NEG_INFINITY),
        ".nan" | ".NaN" | ".NAN" => Some(f64::NAN),
        _ => None,
    }
}

impl<'a> At<'a> {
    pub(crate) fn root(node: &'a Node, name: &str, ctx: &'a Context) -> Self {
        ctx.used.borrow_mut().insert(name.to_owned());
        Self {
            node,
            path: name.to_owned(),
            ctx,
        }
    }

    pub(crate) fn error(&self, message: impl Into<String>) -> YamlError {
        YamlError {
            path: self.path.clone(),
            message: message.into(),
        }
    }

    pub(crate) fn note(&self, text: &str) {
        self.ctx.note(format!("{}: {text}", self.path));
    }

    /// `node[key]` as a defined node: `None` when the key is absent.
    pub(crate) fn opt(&self, key: &str) -> Option<At<'a>> {
        let Node::Map(entries) = self.node else {
            return None;
        };
        let (_, child) = entries.iter().find(|(k, _)| k == key)?;
        let path = format!("{}.{key}", self.path);
        self.ctx.used.borrow_mut().insert(path.clone());
        Some(At {
            node: child,
            path,
            ctx: self.ctx,
        })
    }

    /// `ChAssertAlways(node[key])`.
    pub(crate) fn must(&self, key: &str) -> Result<At<'a>, YamlError> {
        self.opt(key)
            .ok_or_else(|| self.error(format!("missing key '{key}'")))
    }

    pub(crate) fn is_seq(&self) -> bool {
        matches!(self.node, Node::Seq { .. })
    }

    pub(crate) fn is_scalar(&self) -> bool {
        matches!(self.node, Node::Scalar { .. })
    }

    /// `node.size()`: items of a sequence, entries of a mapping, 0 otherwise.
    pub(crate) fn len(&self) -> usize {
        match self.node {
            Node::Seq { items, .. } => items.len(),
            Node::Map(entries) => entries.len(),
            _ => 0,
        }
    }

    /// `node[i]` of a sequence.
    pub(crate) fn at(&self, index: usize) -> Option<At<'a>> {
        let Node::Seq { items, .. } = self.node else {
            return None;
        };
        Some(At {
            node: items.get(index)?,
            path: format!("{}[{index}]", self.path),
            ctx: self.ctx,
        })
    }

    /// The entries of a mapping in file order; every key counts as read.
    pub(crate) fn entries(&self) -> Vec<(String, At<'a>)> {
        let Node::Map(entries) = self.node else {
            return Vec::new();
        };
        entries
            .iter()
            .map(|(key, child)| {
                let path = format!("{}.{key}", self.path);
                self.ctx.used.borrow_mut().insert(path.clone());
                (
                    key.clone(),
                    At {
                        node: child,
                        path,
                        ctx: self.ctx,
                    },
                )
            })
            .collect()
    }

    /// All items of a sequence (`ChAssertAlways(node.IsSequence())`).
    pub(crate) fn items(&self) -> Result<Vec<At<'a>>, YamlError> {
        if !self.is_seq() {
            return Err(self.error("expected a sequence"));
        }
        Ok((0..self.len()).filter_map(|i| self.at(i)).collect())
    }

    fn text(&self) -> Result<&'a str, YamlError> {
        match self.node {
            Node::Scalar { text, .. } => Ok(text),
            _ => Err(self.error("expected a scalar")),
        }
    }

    pub(crate) fn f64(&self) -> Result<f64, YamlError> {
        let text = self.text()?;
        if let Some(v) = special_float(text) {
            return Ok(v);
        }
        stream_float(text)
            .and_then(|t| t.parse::<f64>().ok())
            .filter(|v| v.is_finite())
            .ok_or_else(|| self.error(format!("'{text}' is not a double")))
    }

    /// `as<float>()`: the special scalars of [special_float], else the stream read as a float (as `std::strtof`).
    pub(crate) fn f32(&self) -> Result<f32, YamlError> {
        let text = self.text()?;
        if let Some(v) = special_float(text) {
            return Ok(v as f32);
        }
        stream_float(text)
            .and_then(|t| t.parse::<f32>().ok())
            .filter(|v| v.is_finite())
            .ok_or_else(|| self.error(format!("'{text}' is not a float")))
    }

    /// `as<int>()`: yaml-cpp lets the stream pick the base, so `0x1F` and `017` convert.
    pub(crate) fn i32(&self) -> Result<i32, YamlError> {
        let full = self.text()?;
        let text = stream_text(full);
        let (negative, body) = match text.as_bytes().first() {
            Some(b'-') => (true, &text[1..]),
            Some(b'+') => (false, &text[1..]),
            _ => (false, text),
        };
        let (radix, digits) = match body.as_bytes() {
            [b'0', b'x' | b'X', ..] => (16, &body[2..]),
            [b'0', _, ..] => (8, &body[1..]),
            _ => (10, body),
        };
        i64::from_str_radix(digits, radix)
            .ok()
            .filter(|_| !digits.starts_with(['+', '-']))
            .map(|v| if negative { -v } else { v })
            .and_then(|v| i32::try_from(v).ok())
            .ok_or_else(|| self.error(format!("'{full}' is not an int")))
    }

    pub(crate) fn bool(&self) -> Result<bool, YamlError> {
        match self.text()? {
            "y" | "Y" | "yes" | "Yes" | "YES" | "true" | "True" | "TRUE" | "on" | "On" | "ON" => {
                Ok(true)
            }
            "n" | "N" | "no" | "No" | "NO" | "false" | "False" | "FALSE" | "off" | "Off"
            | "OFF" => Ok(false),
            other => Err(self.error(format!("'{other}' is not a bool"))),
        }
    }

    /// `as<std::string>()`; a null node reads as "null".
    pub(crate) fn string(&self) -> Result<String, YamlError> {
        match self.node {
            Node::Null => Ok("null".into()),
            Node::Scalar { text, .. } => Ok(text.clone()),
            _ => Err(self.error("expected a scalar")),
        }
    }

    /// `ChToUpper(as<std::string>())`.
    pub(crate) fn upper(&self) -> Result<String, YamlError> {
        Ok(self.string()?.to_ascii_uppercase())
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn read<T>(text: &str, key: &str, f: impl Fn(&At) -> Result<T, YamlError>) -> Option<T> {
        let root = tree(text)?;
        let ctx = Context::new();
        let at = At::root(&root, "doc", &ctx);
        f(&at.opt(key)?).ok()
    }

    #[test]
    fn numbers_convert_as_yaml_cpp_streams_do() {
        let int = |v: &str| read(&format!("k: {v}"), "k", |a| a.i32());
        assert_eq!(int("42"), Some(42));
        assert_eq!(int("-7"), Some(-7));
        assert_eq!(int("+7"), Some(7));
        assert_eq!(int("0x1F"), Some(31));
        assert_eq!(int("017"), Some(15));
        assert_eq!(int("0"), Some(0));
        for bad in ["5.0", "1e3", "08", "--5", "+-5", "2147483648", "0x", "five"] {
            assert_eq!(int(bad), None, "{bad}");
        }
        let float = |v: &str| read(&format!("k: {v}"), "k", |a| a.f64());
        assert_eq!(float(".5"), Some(0.5));
        assert_eq!(float("5."), Some(5.));
        assert_eq!(float("+1e-3"), Some(1e-3));
        assert_eq!(float("-.inf"), Some(f64::NEG_INFINITY));
        assert!(float(".nan").is_some_and(f64::is_nan));
        assert_eq!(float("1e-400"), Some(0.));
        for bad in ["0x10", "1e999", "1 2", "e5", "inf", "1e", "--1"] {
            assert_eq!(float(bad), None, "{bad}");
        }
        // `>> std::noskipws` refuses leading white space, `(stream >> std::ws).eof()` accepts trailing white space
        // (yaml-cpp convert.h:148 and :162), which a quoted scalar keeps.
        assert_eq!(float("'1.5 '"), Some(1.5));
        assert_eq!(float("\"-2e1  \""), Some(-20.));
        assert_eq!(int("'42 '"), Some(42));
        assert_eq!(int("'0x1F  '"), Some(31));
        let single = |v: &str| read(&format!("k: {v}"), "k", |a| a.f32());
        assert_eq!(single("'0.1 '"), Some(0.1f32));
        for bad in ["' 1.5'", "'1.5 x'", "' 42'", "'4 2'"] {
            assert_eq!(float(bad), None, "{bad}");
            assert_eq!(int(bad), None, "{bad}");
            assert_eq!(single(bad), None, "{bad}");
        }
        // `as<float>` takes the same special scalars as `as<double>` (convert.h:190-205) and reads the stream as a
        // float, as std::strtof: these results are those of yaml-cpp ConvertStreamTo compiled with libstdc++.
        assert_eq!(single(".inf"), Some(f32::INFINITY));
        assert_eq!(single("+.INF"), Some(f32::INFINITY));
        assert_eq!(single("-.Inf"), Some(f32::NEG_INFINITY));
        assert!(single(".NaN").is_some_and(f32::is_nan));
        assert_eq!(single("1e-50"), Some(0.));
        assert_eq!(single("3.4028235e38"), Some(f32::MAX));
        assert_eq!(float("4.9e-324"), Some(f64::from_bits(1)));
        assert_eq!(float("1e-999"), Some(0.));
        assert_eq!(float("+.5"), Some(0.5));
        for bad in [
            "3.40282357e38",
            "1e39",
            "inf",
            "nan",
            "'.inf '",
            "0x1F",
            "1,5",
            "1.5e+",
            ".",
            "+",
        ] {
            assert_eq!(single(bad), None, "{bad}");
        }
        for bad in ["'.inf '", "1,5", "1.5e+", ".", "+", "0x", "1e5x"] {
            assert_eq!(float(bad), None, "{bad}");
        }
        let flag = |v: &str| read(&format!("k: {v}"), "k", |a| a.bool());
        assert_eq!(flag("yes"), Some(true));
        assert_eq!(flag("OFF"), Some(false));
        assert_eq!(flag("1"), None);
        assert_eq!(flag("tRue"), None);
    }

    #[test]
    fn the_tree_keeps_order_duplicates_and_nulls() {
        let text = "a: 1\nb:\n  - x: [1, [2, 3]]\n    y: \"q r\"\n  - plain text\nc:\nd: ~\na: 2\n";
        let Some(Node::Map(entries)) = tree(text) else {
            panic!("no tree");
        };
        let keys: Vec<_> = entries.iter().map(|(k, _)| k.as_str()).collect();
        assert_eq!(keys, ["a", "b", "c", "d", "a"]);
        assert_eq!(entries[2].1, Node::Null);
        assert_eq!(entries[3].1, Node::Null);
        let Node::Seq { items, flow: false } = &entries[1].1 else {
            panic!("no sequence");
        };
        assert!(matches!(&items[1], Node::Scalar { text, quote: None } if text == "plain text"));
        // The first of two equal keys answers.
        assert_eq!(read(text, "a", |a| a.i32()), Some(1));
    }

    #[test]
    fn unsupported_and_oversized_input_is_refused() {
        for bad in [
            "a: {b: 1}\n",
            "a: &x 1\n",
            "a: |\n  text\n",
            "a: [1, 2\n",
            "a: [1,, 2]\n",
            "a: \"open\n",
            "a: 'it\\'s'\n",
            "  a: 1\n",
            "a: 1\n b: 2\n",
            "a: 1: 2\n",
            "a: [[[1]]]\n",
        ] {
            assert!(tree(bad).is_none(), "{bad:?}");
        }
        let mut deep = String::new();
        for i in 0..=MAX_DEPTH {
            deep.push_str(&format!("{}k:\n", " ".repeat(i)));
        }
        deep.push_str(&format!("{}v: 1\n", " ".repeat(MAX_DEPTH + 1)));
        assert!(tree(&deep).is_none());
        assert!(tree(&format!("a: {}\n", "1".repeat(2 << 20))).is_none());
    }

    #[test]
    fn keys_that_are_never_read_are_listed() {
        let root = tree("a: 1\nb:\n  c: 2\n  d: 3\ne: [1, 2]\n").unwrap();
        let ctx = Context::new();
        let at = At::root(&root, "doc", &ctx);
        at.opt("a").unwrap();
        at.opt("b").unwrap().opt("c").unwrap();
        assert_eq!(ctx.unread("doc", &root), ["doc.b.d", "doc.e"]);
    }
}
