//! Restricted XML for URDF and COLLADA. Names use ASCII, values use UTF-8.
//! No DTDs, entity declarations, processing instructions or resource loading.

use std::collections::BTreeMap;

pub(crate) mod document;
use document::Event;

type Result<T> = std::result::Result<T, String>;

const MAX_DEPTH: usize = 64;
const MAX_NODES: usize = 100_000;
const MAX_BYTES: usize = 8 * 1024 * 1024;

#[derive(Debug)]
pub(crate) struct Node {
    pub name: String,
    pub attrs: BTreeMap<String, String>,
    pub children: Vec<Node>,
    /// Concatenated direct character data, excluding text of child elements.
    pub text: String,
}

impl Node {
    pub fn attr(&self, key: &str) -> Option<&str> {
        self.attrs.get(key).map(String::as_str)
    }
}

fn xml_char(c: char) -> bool {
    matches!(c, '\t' | '\n' | '\r' | ' '..='\u{d7ff}' | '\u{e000}'..='\u{fffd}' | '\u{10000}'..)
}

fn reference(s: &str) -> Option<char> {
    match s {
        "lt" => Some('<'),
        "gt" => Some('>'),
        "amp" => Some('&'),
        "apos" => Some('\''),
        "quot" => Some('"'),
        _ => {
            let number = s.strip_prefix('#')?;
            let (digits, radix) = match number.strip_prefix('x') {
                Some(hex) => (hex, 16),
                None => (number, 10),
            };
            if digits.starts_with('+') {
                return None;
            }
            char::from_u32(u32::from_str_radix(digits, radix).ok()?).filter(|&c| xml_char(c))
        }
    }
}

fn decode(mut raw: &str) -> Result<String> {
    let mut value = String::with_capacity(raw.len());
    while let Some((literal, tail)) = raw.split_once('&') {
        let (entity, rest) = tail.split_once(';').ok_or("unterminated XML reference")?;
        value.push_str(literal);
        value.push(reference(entity).ok_or("invalid XML reference")?);
        raw = rest;
    }
    value.push_str(raw);
    Ok(value)
}

struct Parser<'a> {
    rest: &'a str,
    nodes: usize,
    allow_text: bool,
    /// Everything in the order of the text, for [document::parse].
    events: Option<Vec<Event>>,
}

impl<'a> Parser<'a> {
    fn record(&mut self, event: impl FnOnce() -> Event) -> Result<()> {
        if let Some(events) = &mut self.events {
            if events.len() >= document::MAX_EVENTS {
                return Err("XML tree size limit exceeded".into());
            }
            events.push(event());
        }
        Ok(())
    }

    fn take(&mut self, prefix: &str) -> bool {
        if let Some(tail) = self.rest.strip_prefix(prefix) {
            self.rest = tail;
            true
        } else {
            false
        }
    }

    fn space(&mut self) -> bool {
        let len = self.rest.len();
        self.rest = self.rest.trim_start_matches([' ', '\t', '\n', '\r']);
        self.rest.len() < len
    }

    fn comment(&mut self) -> Result<bool> {
        if !self.take("<!--") {
            return Ok(false);
        }
        let (comment, tail) = self
            .rest
            .split_once("-->")
            .ok_or("unterminated XML comment")?;
        // XML forbids two hyphens inside; tinyxml2 reads them, and hand-written data files have them.
        if !self.allow_text && (comment.contains("--") || comment.ends_with('-')) {
            return Err("invalid XML comment".into());
        }
        self.rest = tail;
        self.record(|| Event::Comment(comment.to_owned()))?;
        Ok(true)
    }

    fn skip_comments(&mut self) -> Result<()> {
        self.space();
        while self.comment()? {
            self.space();
        }
        Ok(())
    }

    fn name(&mut self) -> Result<&'a str> {
        let mut bytes = self.rest.bytes();
        if !matches!(bytes.next(), Some(b'a'..=b'z' | b'A'..=b'Z' | b'_' | b':')) {
            return Err("expected XML name".into());
        }
        let len = 1 + bytes
            .take_while(|c| c.is_ascii_alphanumeric() || b"_.:-".contains(c))
            .count();
        let (name, tail) = self.rest.split_at(len);
        self.rest = tail;
        Ok(name)
    }

    fn attribute(&mut self) -> Result<(&'a str, &'a str)> {
        let key = self.name()?;
        self.space();
        if !self.take("=") {
            return Err("expected '=' after XML attribute name".into());
        }
        self.space();
        let quote = if self.take("\"") {
            '"'
        } else if self.take("'") {
            '\''
        } else {
            return Err("expected quoted XML value".into());
        };
        let (value, tail) = self
            .rest
            .split_once(quote)
            .ok_or("unterminated XML attribute")?;
        if value.contains('<') {
            return Err("unescaped '<' in XML attribute".into());
        }
        self.rest = tail;
        Ok((key, value))
    }

    fn declaration(&mut self) -> Result<()> {
        let start = self.rest;
        if !self.take("<?xml") {
            return Ok(());
        }
        if !self.space() || self.attribute()? != ("version", "1.0") {
            return Err("expected XML version 1.0".into());
        }
        let mut encoding_allowed = true;
        let mut standalone_allowed = true;
        loop {
            let spaced = self.space();
            if self.take("?>") {
                let value = &start[2..start.len() - self.rest.len() - 2];
                self.record(|| Event::Declaration(value.to_owned()))?;
                return Ok(());
            }
            if !spaced {
                return Err("missing space in XML declaration".into());
            }
            match self.attribute()? {
                ("encoding", enc) if encoding_allowed && enc.eq_ignore_ascii_case("UTF-8") => {}
                ("standalone", "yes" | "no") if standalone_allowed => standalone_allowed = false,
                _ => return Err("unsupported XML declaration".into()),
            }
            encoding_allowed = false;
        }
    }

    fn element(&mut self, depth: usize) -> Result<Node> {
        if depth > MAX_DEPTH || self.nodes >= MAX_NODES {
            return Err("XML tree size limit exceeded".into());
        }
        self.nodes += 1;
        if !self.take("<") {
            return Err("expected XML element".into());
        }
        let mut node = Node {
            name: self.name()?.to_owned(),
            attrs: BTreeMap::new(),
            children: Vec::new(),
            text: String::new(),
        };
        self.record(|| Event::Open(node.name.clone()))?;
        loop {
            let spaced = self.space();
            if self.take("/>") {
                self.record(|| Event::Close)?;
                return Ok(node);
            }
            if self.take(">") {
                break;
            }
            if !spaced {
                return Err("missing space before XML attribute".into());
            }
            let (key, value) = self.attribute()?;
            let decoded = decode(value)?;
            self.record(|| Event::Attribute(key.to_owned(), decoded.clone()))?;
            if node.attrs.insert(key.to_owned(), decoded).is_some() {
                return Err(format!("duplicate XML attribute {key}"));
            }
        }
        loop {
            if self.allow_text {
                if !self.rest.starts_with('<') {
                    let end = self.rest.find('<').ok_or("unterminated XML element")?;
                    let (raw, tail) = self.rest.split_at(end);
                    if raw.contains("]]>") {
                        return Err("forbidden ']]>' in XML text".into());
                    }
                    let from = node.text.len();
                    if raw.contains('&') {
                        node.text.push_str(&decode(raw)?);
                    } else {
                        node.text.push_str(raw);
                    }
                    if !raw.trim_matches([' ', '\t', '\n', '\r']).is_empty() {
                        self.record(|| Event::Text(node.text[from..].to_owned()))?;
                    }
                    self.rest = tail;
                }
            } else {
                self.space();
            }
            if self.comment()? {
                continue;
            }
            if self.take("</") {
                if self.name()? != node.name {
                    return Err(format!("mismatched end tag for {}", node.name));
                }
                self.space();
                if !self.take(">") {
                    return Err("expected '>' after XML end tag".into());
                }
                self.record(|| Event::Close)?;
                return Ok(node);
            }
            node.children.push(self.element(depth + 1)?);
        }
    }
}

/// URDF uses element-only content with optional whitespace and comments.
pub(crate) fn parse(text: &str) -> Result<Node> {
    document(text, false)
}

/// Read character data such as COLLADA float arrays and triangle indices.
pub(crate) fn parse_data(text: &str) -> Result<Node> {
    document(text, true)
}

fn document(text: &str, allow_text: bool) -> Result<Node> {
    read(text, allow_text, None).map(|(root, _)| root)
}

fn read(
    text: &str,
    allow_text: bool,
    events: Option<Vec<Event>>,
) -> Result<(Node, Option<Vec<Event>>)> {
    if text.len() > MAX_BYTES || !text.chars().all(xml_char) {
        return Err("oversized XML input or invalid XML character".into());
    }
    let mut parser = Parser {
        rest: text.strip_prefix('\u{feff}').unwrap_or(text),
        nodes: 0,
        allow_text,
        events,
    };
    parser.declaration()?;
    parser.skip_comments()?;
    let root = parser.element(1)?;
    parser.skip_comments()?;
    if !parser.rest.is_empty() {
        return Err("unexpected data after XML root".into());
    }
    Ok((root, parser.events))
}

#[cfg(test)]
mod tests {
    use super::*;

    macro_rules! fixture {
        ($path:literal) => {
            include_str!(concat!(env!("CARGO_MANIFEST_DIR"), "/../data/", $path))
        };
    }

    #[test]
    fn bundled_robot_trees() {
        for (text, name, links, joints) in [
            (fixture!("urdf/box.urdf"), "box", 4, 3),
            (fixture!("robot/r2d2/r2d2.urdf"), "physics", 16, 15),
            (fixture!("robot/robosimian/rs.urdf"), "robosim", 47, 46),
        ] {
            let root = parse(text).unwrap();
            assert_eq!(root.name, "robot");
            assert_eq!(root.attr("name"), Some(name));
            let count = |tag: &str| root.children.iter().filter(|n| n.name == tag).count();
            assert_eq!(count("link"), links);
            assert_eq!(count("joint"), joints);
        }
    }

    #[test]
    fn collada_position_arrays() {
        for (text, count) in [
            (fixture!("robot/r2d2/meshes/l_finger.dae"), 3006),
            (fixture!("robot/r2d2/meshes/l_finger_tip.dae"), 1506),
        ] {
            assert!(parse(text).is_err());
            let root = parse_data(text).unwrap();
            assert_eq!(root.name, "COLLADA");
            let mut node = &root;
            for tag in [
                "library_geometries",
                "geometry",
                "mesh",
                "source",
                "float_array",
            ] {
                node = node
                    .children
                    .iter()
                    .find(|child| child.name == tag)
                    .unwrap();
            }
            let numbers: Vec<_> = node
                .text
                .split_whitespace()
                .map(|x| x.parse::<f64>().unwrap())
                .collect();
            assert_eq!(numbers.len(), count);
            assert!(numbers.iter().all(|x| x.is_finite()));
        }
    }

    #[test]
    fn text_is_opt_in_and_decoded_once() {
        let input = "<a> 1<!--comment--> 2 <b>&amp;lt;</b>&#x33; &gt; β </a>";
        assert!(parse(input).is_err());
        let root = parse_data(input).unwrap();
        assert_eq!(root.text, " 1 2 3 > β ");
        assert_eq!(root.children[0].text, "&lt;");
        assert!(parse("<a> &#32; </a>").is_err());
        assert!(parse("<a> <!--comment--> </a>").unwrap().text.is_empty());
        for bad in [
            "<a>&bad;</a>",
            "<a>&#0;</a>",
            "<a>]]></a>",
            "<a>abc",
            "<a/>tail",
            "<!DOCTYPE a><a/>",
        ] {
            assert!(parse_data(bad).is_err(), "{bad}");
        }
    }

    #[test]
    fn comments_quotes_and_references() {
        let root = parse(concat!(
            "\u{feff}<?xml version='1.0' encoding=\"utf-8\" standalone='yes'?>",
            "<!--test--><robot name = 'A &amp; B &lt;&gt;&quot;&apos;&#49;&#x3b1;'>",
            "<!-- <skipped/> --><link name=\"&amp;lt; > β\"/>",
            "</robot ><!--done-->"
        ))
        .unwrap();
        assert_eq!(root.attr("name"), Some("A & B <>\"'1α"));
        assert_eq!(root.children.len(), 1);
        assert_eq!(root.children[0].attr("name"), Some("&lt; > β"));
    }

    #[test]
    fn rejects_malformed_or_unsupported_xml() {
        for input in [
            "",
            "<x/> <y/>",
            "<x></y>",
            "<x>",
            "<x><a></x>",
            "<1/>",
            "<β/>",
            "<a x='1' x='2'/>",
            "<a x='1'y='2'/>",
            "<a x=1/>",
            "<a x='<'/>",
            "<a x='&amp'/>",
            "<a x='&unknown;'/>",
            "<a x='&#xD800;'/>",
            "<a x='&#0;'/>",
            "<a x='&#x+41;'/>",
            "<a x='\0'/>",
            "<a>text</a>",
            "<x><!-- a--b --></x>",
            "<x/><!--",
            "<x></x/>",
            "<x/ >",
            "<?xml?><x/>",
            "<?xml version='1.0' encoding='utf-16'?><x/>",
            "<x><?xml version='1.0'?></x>",
            "<?other ?><x/>",
            "<!DOCTYPE x><x/>",
            "<!DOCTYPE x SYSTEM 'https://invalid.example/x'><x/>",
            "<!DOCTYPE x [<!ENTITY e SYSTEM 'file:///etc/passwd'>]><x name='&e;'/>",
        ] {
            assert!(parse(input).is_err(), "{input:?}");
        }
    }

    #[test]
    fn bounds_recursion_and_tree_size() {
        let nested = "<x>".repeat(MAX_DEPTH) + &"</x>".repeat(MAX_DEPTH);
        assert!(parse(&nested).is_ok());
        assert!(parse(&format!("<x>{nested}</x>")).is_err());
        assert!(parse(&("<x>".to_owned() + &"<a/>".repeat(MAX_NODES) + "</x>")).is_err());
    }
}
