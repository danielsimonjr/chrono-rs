//! Element-only XML subset for URDF. Names use ASCII, values use UTF-8.
//! No DTDs, entity declarations, processing instructions or resource loading.

use super::Result;
use std::collections::BTreeMap;

const MAX_DEPTH: usize = 64;
const MAX_NODES: usize = 100_000;
const MAX_BYTES: usize = 8 * 1024 * 1024;

#[derive(Debug)]
pub(super) struct Node {
    pub name: String,
    pub attrs: BTreeMap<String, String>,
    pub children: Vec<Node>,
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
}

impl<'a> Parser<'a> {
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

    fn skip_comments(&mut self) -> Result<()> {
        loop {
            self.space();
            if !self.take("<!--") {
                return Ok(());
            }
            let (_, tail) = self
                .rest
                .split_once("--")
                .ok_or("unterminated XML comment")?;
            self.rest = tail.strip_prefix('>').ok_or("invalid XML comment")?;
        }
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
        };
        loop {
            let spaced = self.space();
            if self.take("/>") {
                return Ok(node);
            }
            if self.take(">") {
                break;
            }
            if !spaced {
                return Err("missing space before XML attribute".into());
            }
            let (key, value) = self.attribute()?;
            if node.attrs.insert(key.to_owned(), decode(value)?).is_some() {
                return Err(format!("duplicate XML attribute {key}"));
            }
        }
        loop {
            self.skip_comments()?;
            if self.take("</") {
                if self.name()? != node.name {
                    return Err(format!("mismatched end tag for {}", node.name));
                }
                self.space();
                if !self.take(">") {
                    return Err("expected '>' after XML end tag".into());
                }
                return Ok(node);
            }
            node.children.push(self.element(depth + 1)?);
        }
    }
}

pub(super) fn parse(text: &str) -> Result<Node> {
    if text.len() > MAX_BYTES || !text.chars().all(xml_char) {
        return Err("oversized XML input or invalid XML character".into());
    }
    let mut parser = Parser {
        rest: text.strip_prefix('\u{feff}').unwrap_or(text),
        nodes: 0,
    };
    parser.declaration()?;
    parser.skip_comments()?;
    let root = parser.element(1)?;
    parser.skip_comments()?;
    if !parser.rest.is_empty() {
        return Err("unexpected data after XML root".into());
    }
    Ok(root)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn bundled_robot_trees() {
        for (text, name, links, joints) in [
            (include_str!("../../../data/urdf/box.urdf"), "box", 4, 3),
            (
                include_str!("../../../data/robot/r2d2/r2d2.urdf"),
                "physics",
                16,
                15,
            ),
            (
                include_str!("../../../data/robot/robosimian/rs.urdf"),
                "robosim",
                47,
                46,
            ),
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
