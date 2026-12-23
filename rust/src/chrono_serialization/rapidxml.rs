// Copyright (c) 2014 projectchrono.org. BSD license, see LICENSE.
//! `rapidxml::xml_document::parse<0>` (chrono_thirdparty/rapidxml/rapidxml.hpp), the
//! document tree of `ChArchiveInXML`.
//!
//! The parser works in place, as rapidxml does: the character references of a text are
//! expanded over the text itself, so the position of an error and the rest of its line
//! are those of the changed buffer. Names, values and links are offsets, so a node takes
//! 32 bytes and an attribute 20, and the depth of the elements takes no stack.
//!
//! As compiled: a closing tag closes the open element whatever its name; the value of an
//! element is its first text that does not start with a NUL; blanks around a text are
//! kept, a text of only blanks is dropped; comments, declarations, the document type and
//! processing instructions leave no node; a CDATA section is a node without a name that
//! gives its element no value; a digit of a reference may be any hexadecimal digit, also
//! in a decimal reference; an unknown reference stays as it is written; a NUL ends the
//! text of the document.

const NONE: u32 = u32::MAX;

/// Offsets in the buffer: start and end.
type Span = (u32, u32);

#[derive(Clone, Copy, Debug)]
struct Node {
    name: Span,
    value: Span,
    first_attribute: u32,
    first_child: u32,
    children: u32,
    next: u32,
}

#[derive(Clone, Copy, Debug)]
struct Attribute {
    name: Span,
    value: Span,
    next: u32,
}

/// A parsed document. Node 0 is the document itself; its children are the elements at
/// the top.
#[derive(Clone, Debug)]
pub struct Document {
    buffer: Vec<u8>,
    nodes: Vec<Node>,
    attributes: Vec<Attribute>,
}

/// `parse_error`: what went wrong and the text of the line from there on.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct ParseError {
    pub what: &'static str,
    pub line: String,
}

fn blank(c: u8) -> bool {
    matches!(c, b' ' | b'\n' | b'\r' | b'\t')
}

fn node_name(c: u8) -> bool {
    !blank(c) && !matches!(c, b'/' | b'>' | b'?' | 0)
}

fn attribute_name(c: u8) -> bool {
    !blank(c) && !matches!(c, b'/' | b'<' | b'>' | b'=' | b'?' | b'!' | 0)
}

/// The place and the reason of an error.
type Failure = (&'static str, usize);

struct Parser {
    buffer: Vec<u8>,
    at: usize,
    nodes: Vec<Node>,
    attributes: Vec<Attribute>,
    /// The open elements (the document first), each with its last child.
    open: Vec<(u32, u32)>,
}

impl Parser {
    /// The byte `k` places on, 0 after the end.
    fn peek(&self, k: usize) -> u8 {
        self.buffer.get(self.at + k).copied().unwrap_or(0)
    }

    fn skip(&mut self, test: impl Fn(u8) -> bool) {
        while test(self.peek(0)) {
            self.at += 1;
        }
    }

    fn starts_with(&self, text: &[u8]) -> bool {
        self.buffer[self.at.min(self.buffer.len())..].starts_with(text)
    }

    /// Go behind `end`, which starts at the current byte or later.
    fn skip_behind(&mut self, end: &[u8]) -> Result<usize, Failure> {
        while !self.starts_with(end) {
            if self.peek(0) == 0 {
                return Err(("unexpected end of data", self.at));
            }
            self.at += 1;
        }
        let stop = self.at;
        self.at += end.len();
        Ok(stop)
    }

    /// Append a child to the innermost open element.
    fn append(&mut self, name: Span, value: Span) -> u32 {
        let k = self.nodes.len() as u32;
        self.nodes.push(Node {
            name,
            value,
            first_attribute: NONE,
            first_child: NONE,
            children: 0,
            next: NONE,
        });
        if let Some((parent, last)) = self.open.last_mut() {
            let parent = &mut self.nodes[*parent as usize];
            parent.children += 1;
            if *last == NONE {
                parent.first_child = k;
            } else {
                self.nodes[*last as usize].next = k;
            }
            *last = k;
        }
        k
    }

    /// `skip_and_expand_character_refs`: expand the text up to a byte that `test`
    /// refuses; the end of the expanded text.
    fn expand(&mut self, test: impl Fn(u8) -> bool) -> Result<usize, Failure> {
        let mut dest = self.at;
        while test(self.peek(0)) {
            let mut code = None;
            if self.peek(0) == b'&' {
                for (name, c) in [
                    (&b"&amp;"[..], b'&'),
                    (b"&apos;", b'\''),
                    (b"&quot;", b'"'),
                    (b"&gt;", b'>'),
                    (b"&lt;", b'<'),
                ] {
                    if self.starts_with(name) {
                        self.at += name.len();
                        code = Some(c);
                        break;
                    }
                }
                if code.is_none() && self.peek(1) == b'#' {
                    let base = if self.peek(2) == b'x' { 16 } else { 10 };
                    self.at += if base == 16 { 3 } else { 2 };
                    let mut c = 0u64;
                    while let Some(digit) = char::from(self.peek(0)).to_digit(16) {
                        c = c.wrapping_mul(base).wrapping_add(digit.into());
                        self.at += 1;
                    }
                    if c >= 0x11_0000 {
                        return Err(("invalid numeric character entity", dest));
                    }
                    dest = self.insert(dest, c as u32);
                    if self.peek(0) != b';' {
                        return Err(("expected ;", self.at));
                    }
                    self.at += 1;
                    continue;
                }
            }
            let c = match code {
                Some(c) => c,
                None => {
                    self.at += 1;
                    self.buffer[self.at - 1]
                }
            };
            self.buffer[dest] = c;
            dest += 1;
        }
        Ok(dest)
    }

    /// `insert_coded_character`: the UTF-8 bytes of a code below 0x110000. They are
    /// always fewer than those of its reference.
    fn insert(&mut self, dest: usize, code: u32) -> usize {
        let tail = |shift: u32| (code >> shift & 0x3f | 0x80) as u8;
        let (bytes, n) = match code {
            0..=0x7f => ([code as u8, 0, 0, 0], 1),
            0x80..=0x7ff => ([(code >> 6 | 0xc0) as u8, tail(0), 0, 0], 2),
            0x800..=0xffff => ([(code >> 12 | 0xe0) as u8, tail(6), tail(0), 0], 3),
            _ => ([(code >> 18 | 0xf0) as u8, tail(12), tail(6), tail(0)], 4),
        };
        self.buffer[dest..dest + n].copy_from_slice(&bytes[..n]);
        dest + n
    }

    fn attributes(&mut self, node: u32) -> Result<(), Failure> {
        let mut last = NONE;
        while attribute_name(self.peek(0)) {
            let start = self.at;
            self.skip(attribute_name);
            let name = (start as u32, self.at as u32);
            self.skip(blank);
            if self.peek(0) != b'=' {
                return Err(("expected =", self.at));
            }
            self.at += 1;
            self.skip(blank);
            let quote = self.peek(0);
            if quote != b'\'' && quote != b'"' {
                return Err(("expected ' or \"", self.at));
            }
            self.at += 1;
            let start = self.at;
            let end = self.expand(|c| c != quote && c != 0)?;
            if self.peek(0) != quote {
                return Err(("expected ' or \"", self.at));
            }
            self.at += 1;
            let k = self.attributes.len() as u32;
            self.attributes.push(Attribute {
                name,
                value: (start as u32, end as u32),
                next: NONE,
            });
            if last == NONE {
                self.nodes[node as usize].first_attribute = k;
            } else {
                self.attributes[last as usize].next = k;
            }
            last = k;
            self.skip(blank);
        }
        Ok(())
    }

    /// `parse_node`, after the `<`. An element with contents stays open.
    fn node(&mut self) -> Result<(), Failure> {
        match self.peek(0) {
            b'?' => {
                self.at += 1;
                let xml = b"xml"
                    .iter()
                    .enumerate()
                    .all(|(k, c)| self.peek(k).eq_ignore_ascii_case(c));
                if xml && blank(self.peek(3)) {
                    self.at += 4;
                }
                self.skip_behind(b"?>")?;
            }
            b'!' if self.starts_with(b"!--") => {
                self.at += 3;
                self.skip_behind(b"-->")?;
            }
            b'!' if self.starts_with(b"![CDATA[") => {
                self.at += 8;
                let start = self.at as u32;
                let end = self.skip_behind(b"]]>")? as u32;
                self.append((start, start), (start, end));
            }
            b'!' if self.starts_with(b"!DOCTYPE") && blank(self.peek(8)) => {
                self.at += 9;
                self.doctype()?;
            }
            b'!' => {
                self.at += 1;
                self.skip_behind(b">")?;
            }
            _ => {
                let start = self.at;
                self.skip(node_name);
                if self.at == start {
                    return Err(("expected element name", self.at));
                }
                let end = self.at as u32;
                let node = self.append((start as u32, end), (end, end));
                self.skip(blank);
                self.attributes(node)?;
                match self.peek(0) {
                    b'>' => self.open.push((node, NONE)),
                    b'/' => {
                        self.at += 1;
                        if self.peek(0) != b'>' {
                            return Err(("expected >", self.at));
                        }
                    }
                    _ => return Err(("expected >", self.at)),
                }
                self.at += 1;
            }
        }
        Ok(())
    }

    fn doctype(&mut self) -> Result<(), Failure> {
        let mut depth = 0usize;
        loop {
            match self.peek(0) {
                0 => return Err(("unexpected end of data", self.at)),
                b'[' => depth += 1,
                b']' if depth > 0 => depth -= 1,
                b'>' if depth == 0 => break,
                _ => {}
            }
            self.at += 1;
        }
        self.at += 1;
        Ok(())
    }

    fn document(&mut self) -> Result<(), Failure> {
        if self.starts_with(b"\xef\xbb\xbf") {
            self.at = 3;
        }
        loop {
            let start = self.at;
            self.skip(blank);
            let element = self.open.last().map_or(0, |o| o.0);
            match self.peek(0) {
                b'<' if element != 0 && self.peek(1) == b'/' => {
                    self.at += 2;
                    self.skip(node_name);
                    self.skip(blank);
                    if self.peek(0) != b'>' {
                        return Err(("expected >", self.at));
                    }
                    self.at += 1;
                    self.open.pop();
                }
                b'<' => {
                    self.at += 1;
                    self.node()?;
                }
                0 if element == 0 => return Ok(()),
                0 => return Err(("unexpected end of data", self.at)),
                _ if element == 0 => return Err(("expected <", self.at)),
                _ => {
                    self.at = start;
                    let end = self.expand(|c| c != b'<' && c != 0)?;
                    let value = (start as u32, end as u32);
                    let old = self.nodes[element as usize].value;
                    if old.0 == old.1 || self.buffer[old.0 as usize] == 0 {
                        self.nodes[element as usize].value = value;
                    }
                    self.append((value.0, value.0), value);
                }
            }
        }
    }
}

impl Document {
    /// Parse a text of less than 4 GiB.
    pub fn parse(text: &[u8]) -> Result<Self, ParseError> {
        let end = text.iter().position(|c| *c == 0).unwrap_or(text.len());
        if u32::try_from(end).map_or(true, |n| n == NONE) {
            return Err(ParseError {
                what: "the text is over 4 GiB",
                line: String::new(),
            });
        }
        let mut p = Parser {
            buffer: text[..end].to_vec(),
            at: 0,
            nodes: Vec::new(),
            attributes: Vec::new(),
            open: Vec::new(),
        };
        let root = p.append((0, 0), (0, 0));
        p.open.push((root, NONE));
        match p.document() {
            Ok(()) => Ok(Self {
                buffer: p.buffer,
                nodes: p.nodes,
                attributes: p.attributes,
            }),
            Err((what, at)) => {
                let rest = &p.buffer[at.min(p.buffer.len())..];
                let end = rest.iter().position(|c| matches!(c, b'\n' | 0));
                Err(ParseError {
                    what,
                    line: String::from_utf8_lossy(&rest[..end.unwrap_or(rest.len())]).into_owned(),
                })
            }
        }
    }

    fn bytes(&self, span: Span) -> &[u8] {
        &self.buffer[span.0 as usize..span.1 as usize]
    }

    /// The name of a node: empty for a text and a CDATA section.
    pub fn name(&self, node: u32) -> &[u8] {
        self.bytes(self.nodes[node as usize].name)
    }

    /// `value()` with `value_size()`: it may hold a NUL.
    pub fn value(&self, node: u32) -> &[u8] {
        self.bytes(self.nodes[node as usize].value)
    }

    /// The count of children, texts and CDATA sections included.
    pub fn child_count(&self, node: u32) -> usize {
        self.nodes[node as usize].children as usize
    }

    /// The children in document order.
    pub fn children(&self, node: u32) -> impl Iterator<Item = u32> + '_ {
        let link = |k: u32| (k != NONE).then_some(k);
        std::iter::successors(link(self.nodes[node as usize].first_child), move |k| {
            link(self.nodes[*k as usize].next)
        })
    }

    /// `first_node(name)`.
    pub fn first_node(&self, node: u32, name: &[u8]) -> Option<u32> {
        self.children(node).find(|k| self.name(*k) == name)
    }

    /// `first_attribute(name)`: its value.
    pub fn first_attribute(&self, node: u32, name: &[u8]) -> Option<&[u8]> {
        let mut k = self.nodes[node as usize].first_attribute;
        while k != NONE {
            let a = &self.attributes[k as usize];
            if self.bytes(a.name) == name {
                return Some(self.bytes(a.value));
            }
            k = a.next;
        }
        None
    }
}
