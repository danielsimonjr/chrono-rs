//! An XML document that keeps the order of attributes, text and comments, and its text as tinyxml2 prints it.
#[cfg(any(test, target_arch = "wasm32"))]
use crate::json::Value;

use super::{read, xml_char, Result, MAX_BYTES, MAX_DEPTH, MAX_NODES};

/// Number of items after which one more attribute is refused. An element has two items.
pub(super) const MAX_EVENTS: usize = 220_000;

/// One item of the text, in order.
#[derive(Debug)]
pub(crate) enum Event {
    Declaration(String),
    Comment(String),
    Open(String),
    Attribute(String, String),
    Text(String),
    Close,
}

/// `tinyxml2::XMLElement`. Text and values are decoded.
#[derive(Clone, Debug, Default, PartialEq, Eq)]
pub struct XmlElement {
    pub name: String,
    /// Names and values in the order of the text.
    pub attributes: Vec<(String, String)>,
    pub content: Vec<XmlContent>,
}

/// A child of an [XmlElement].
#[derive(Clone, Debug, PartialEq, Eq)]
pub enum XmlContent {
    Element(XmlElement),
    /// Text with a character other than white space, with the white space around it.
    Text(String),
    Comment(String),
}

/// `tinyxml2::XMLDocument`: one root element with the comments around it.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct XmlDocument {
    /// The text between `<?` and `?>` of the XML declaration.
    pub declaration: Option<String>,
    /// Comments before the root.
    pub before: Vec<String>,
    pub root: XmlElement,
    /// Comments after the root.
    pub after: Vec<String>,
}

/// tinyxml2 reads every line end as one newline.
fn newlines(text: String) -> String {
    if !text.contains('\r') {
        return text;
    }
    text.replace("\r\n", "\n")
        .replace("\n\r", "\n")
        .replace('\r', "\n")
}

/// Read a document. The accepted text is that of [super::parse_data].
pub(crate) fn parse(text: &str) -> Result<XmlDocument> {
    let (_, events) = read(text, true, Some(Vec::new()))?;
    let mut document = XmlDocument {
        declaration: None,
        before: Vec::new(),
        root: XmlElement::default(),
        after: Vec::new(),
    };
    let mut open: Vec<XmlElement> = Vec::new();
    let mut closed = false;
    for event in events.unwrap_or_default() {
        match (event, open.last_mut()) {
            (Event::Declaration(value), _) => document.declaration = Some(newlines(value)),
            (Event::Open(name), _) => open.push(XmlElement {
                name,
                ..XmlElement::default()
            }),
            (Event::Attribute(name, value), Some(element)) => {
                element.attributes.push((name, newlines(value)));
            }
            (Event::Text(text), Some(element)) => {
                element.content.push(XmlContent::Text(newlines(text)));
            }
            (Event::Comment(text), Some(element)) => {
                element.content.push(XmlContent::Comment(newlines(text)));
            }
            (Event::Comment(text), None) if closed => document.after.push(newlines(text)),
            (Event::Comment(text), None) => document.before.push(newlines(text)),
            (Event::Close, Some(_)) => {
                let element = open.pop().unwrap_or_default();
                if let Some(parent) = open.last_mut() {
                    parent.content.push(XmlContent::Element(element));
                } else {
                    document.root = element;
                    closed = true;
                }
            }
            _ => return Err("text outside of the XML root".into()),
        }
    }
    Ok(document)
}

fn is_name(name: &str) -> bool {
    let mut bytes = name.bytes();
    matches!(bytes.next(), Some(b'a'..=b'z' | b'A'..=b'Z' | b'_' | b':'))
        && bytes.all(|c| c.is_ascii_alphanumeric() || b"_.:-".contains(&c))
}

/// `tinyxml2::XMLPrinter`: four spaces for each level. Nothing is put on a new line after a text until an element that
/// holds a text ends.
#[derive(Default)]
struct Printer {
    out: String,
    depth: usize,
    text_depth: Option<usize>,
}

impl Printer {
    fn line(&mut self) {
        if self.text_depth.is_none() && !self.out.is_empty() {
            self.out.push('\n');
            let indent = std::iter::repeat_n("    ", self.depth);
            self.out.extend(indent);
        }
    }

    /// The quotes become references only in a value.
    fn escape(&mut self, text: &str, value: bool) {
        for c in text.chars() {
            match c {
                '&' => self.out.push_str("&amp;"),
                '<' => self.out.push_str("&lt;"),
                '>' => self.out.push_str("&gt;"),
                '"' if value => self.out.push_str("&quot;"),
                '\'' if value => self.out.push_str("&apos;"),
                _ => self.out.push(c),
            }
        }
    }

    fn comment(&mut self, text: &str) {
        self.line();
        self.out.push_str("<!--");
        self.out.push_str(text);
        self.out.push_str("-->");
    }

    fn element(&mut self, element: &XmlElement) {
        self.line();
        self.out.push('<');
        self.out.push_str(&element.name);
        for (name, value) in &element.attributes {
            self.out.push(' ');
            self.out.push_str(name);
            self.out.push_str("=\"");
            self.escape(value, true);
            self.out.push('"');
        }
        if element.content.is_empty() {
            self.out.push_str("/>");
        } else {
            self.out.push('>');
            self.depth += 1;
            for item in &element.content {
                match item {
                    XmlContent::Element(child) => self.element(child),
                    XmlContent::Comment(text) => self.comment(text),
                    XmlContent::Text(text) => {
                        self.text_depth = Some(self.depth - 1);
                        self.escape(text, false);
                    }
                }
            }
            self.depth -= 1;
            self.line();
            self.out.push_str("</");
            self.out.push_str(&element.name);
            self.out.push('>');
        }
        if self.text_depth == Some(self.depth) {
            self.text_depth = None;
        }
        if self.depth == 0 {
            self.out.push('\n');
        }
    }
}

impl XmlElement {
    /// The value of an attribute.
    pub fn attribute(&self, name: &str) -> Option<&str> {
        let found = self.attributes.iter().find(|(key, _)| key == name);
        found.map(|(_, value)| value.as_str())
    }

    /// `SetAttribute`: change an attribute, or add it as the last one.
    pub fn set_attribute(&mut self, name: &str, value: &str) {
        match self.attributes.iter_mut().find(|(key, _)| key == name) {
            Some((_, old)) => value.clone_into(old),
            None => self.attributes.push((name.to_owned(), value.to_owned())),
        }
    }

    /// The text of the element as `Accept` of an XMLPrinter gives it.
    pub fn print(&self) -> String {
        let mut printer = Printer::default();
        printer.element(self);
        printer.out
    }

    /// Whether the element can be written and read back. `left` counts the elements and `bytes` the text that the
    /// document may still hold.
    fn check(&self, depth: usize, left: &mut usize, bytes: &mut usize) -> Option<()> {
        *left = left.checked_sub(1)?;
        let mut text = |t: &str| {
            *bytes = bytes.checked_sub(t.len())?;
            t.chars().all(xml_char).then_some(())
        };
        if depth > MAX_DEPTH || !is_name(&self.name) {
            return None;
        }
        text(&self.name)?;
        let mut names = std::collections::BTreeSet::new();
        for (name, value) in &self.attributes {
            if !names.insert(name) || !is_name(name) {
                return None;
            }
            text(name)?;
            text(value)?;
        }
        for item in &self.content {
            match item {
                XmlContent::Text(t) => text(t)?,
                XmlContent::Comment(t) if t.contains("--") || t.ends_with('-') => return None,
                XmlContent::Comment(t) => text(t)?,
                XmlContent::Element(_) => {}
            }
        }
        for item in &self.content {
            if let XmlContent::Element(element) = item {
                element.check(depth + 1, left, bytes)?;
            }
        }
        Some(())
    }
}

/// The exchange with JavaScript.
#[cfg(any(test, target_arch = "wasm32"))]
impl XmlElement {
    /// The element as one flat JSON array: `"o", name` opens an element, `"a", name, value` is an attribute, `"t", text`
    /// a text, `"c", text` a comment and `"x"` the end of the element.
    pub(crate) fn to_json(&self) -> String {
        fn write(element: &XmlElement, out: &mut Vec<Value>) {
            let mut put = |items: &[&str]| {
                out.extend(items.iter().map(|&s| Value::Str(s.to_owned())));
            };
            put(&["o", &element.name]);
            for (name, value) in &element.attributes {
                put(&["a", name, value]);
            }
            for item in &element.content {
                match item {
                    XmlContent::Element(child) => write(child, out),
                    XmlContent::Text(text) => {
                        out.extend(["t", text].map(|s| Value::Str(s.to_owned())))
                    }
                    XmlContent::Comment(text) => {
                        out.extend(["c", text].map(|s| Value::Str(s.to_owned())));
                    }
                }
            }
            out.push(Value::Str("x".to_owned()));
        }
        let mut out = Vec::new();
        write(self, &mut out);
        Value::Array(out).to_text()
    }

    /// The inverse of [Self::to_json]. The nesting is limited as in the reader; [XmlDocument::check] tests the rest.
    pub(crate) fn from_json(text: &str) -> Result<Self> {
        let bad = || "invalid XML element".to_owned();
        let Some(Value::Array(items)) = Value::parse(text) else {
            return Err(bad());
        };
        let mut items = items.into_iter().map(|v| match v {
            Value::Str(s) => Ok(s),
            _ => Err(bad()),
        });
        let mut open: Vec<Self> = Vec::new();
        while let Some(code) = items.next() {
            let code = code?;
            if code == "x" {
                let element = open.pop().ok_or_else(bad)?;
                match open.last_mut() {
                    Some(parent) => parent.content.push(XmlContent::Element(element)),
                    None if items.next().is_none() => return Ok(element),
                    None => return Err(bad()),
                }
                continue;
            }
            let value = items.next().ok_or_else(bad)??;
            let room = open.len() < MAX_DEPTH;
            match (code.as_str(), open.last_mut()) {
                ("o", _) if room => open.push(Self {
                    name: value,
                    ..Self::default()
                }),
                ("a", Some(element)) => {
                    let name = value;
                    let value = items.next().ok_or_else(bad)??;
                    element.attributes.push((name, value));
                }
                ("t", Some(element)) => element.content.push(XmlContent::Text(value)),
                ("c", Some(element)) => element.content.push(XmlContent::Comment(value)),
                _ => return Err(bad()),
            }
        }
        Err(bad())
    }
}

impl XmlDocument {
    /// The document as `Print` of an XMLPrinter gives it.
    pub fn print(&self) -> String {
        let mut printer = Printer::default();
        if let Some(value) = &self.declaration {
            printer.out.push_str("<?");
            printer.out.push_str(value);
            printer.out.push_str("?>");
        }
        for comment in &self.before {
            printer.comment(comment);
        }
        printer.element(&self.root);
        for comment in &self.after {
            printer.comment(comment);
        }
        printer.out
    }

    /// Refuse a tree that has changed to one that the reader does not take back.
    pub(crate) fn check(&self) -> Result<()> {
        let (mut left, mut bytes) = (MAX_NODES, MAX_BYTES);
        self.root
            .check(1, &mut left, &mut bytes)
            .ok_or_else(|| "invalid or oversized XML element".into())
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    // The right sides are the output of tinyxml2 10.0.0 for the left ones.
    #[test]
    fn prints_as_tinyxml2() {
        for (text, printed) in [
            (
                "<a> x <b/> y <c> <d/> </c><!--k--></a>",
                "<a> x <b/> y <c><d/></c><!--k--></a>\n",
            ),
            (
                "<?xml version='1.0'?>\r\n<!--p--><a k='&quot;&apos;>' j=\"a\r\nb\">\n<b>t\r\nu</b> <c></c></a><!--q-->\n<!--r-->",
                "<?xml version='1.0'?>\n<!--p-->\n<a k=\"&quot;&apos;&gt;\" j=\"a\nb\">\n    <b>t\nu</b>\n    <c/>\n</a>\n\n<!--q-->\n<!--r-->",
            ),
            ("<a><b/>text</a>", "<a>\n    <b/>text</a>\n"),
            (
                "<a><b/>text<c><d/></c><e><f/>z</e></a>",
                "<a>\n    <b/>text<c><d/></c><e><f/>z</e>\n</a>\n",
            ),
        ] {
            assert_eq!(parse(text).unwrap().print(), printed);
        }
    }

    #[test]
    fn json_keeps_an_element() {
        let text = "<a k='1' j='\"'>x<b/><!--c--><d><e l=''/>y</d></a>";
        let root = parse(text).unwrap().root;
        assert_eq!(XmlElement::from_json(&root.to_json()), Ok(root));
        for bad in [
            "[]",
            "{}",
            r#"["o"]"#,
            r#"["o","a"]"#,
            r#"["x"]"#,
            r#"["t","a","x"]"#,
            r#"["o","a","a","k","x"]"#,
            r#"["o","a","x","x"]"#,
            r#"["o",1,"x"]"#,
            r#"["o","a","z","b","x"]"#,
        ] {
            assert!(XmlElement::from_json(bad).is_err(), "{bad}");
        }
        let deep = |n: usize| {
            let (open, close) = (vec![r#""o","a""#; n], vec![r#""x""#; n]);
            XmlElement::from_json(&format!("[{},{}]", open.join(","), close.join(",")))
        };
        assert!(deep(MAX_DEPTH).is_ok() && deep(MAX_DEPTH + 1).is_err());
    }

    #[test]
    fn refuses_a_tree_that_is_no_xml() {
        let good = parse("<a k='1'><!--c-->t</a>").unwrap();
        assert_eq!(good.check(), Ok(()));
        let changes: [fn(&mut XmlElement); 7] = [
            |e| e.name = "1".into(),
            |e| e.name.clear(),
            |e| e.attributes.push(("k".into(), String::new())),
            |e| e.attributes.push(("a b".into(), String::new())),
            |e| e.content.push(XmlContent::Text("\0".into())),
            |e| e.content.push(XmlContent::Comment("a--b".into())),
            |e| e.content.push(XmlContent::Text("x".repeat(MAX_BYTES))),
        ];
        for change in changes {
            let mut bad = good.clone();
            change(&mut bad.root);
            assert!(bad.check().is_err());
        }
        let mut deep = XmlElement::default();
        for _ in 0..=MAX_DEPTH {
            deep = XmlElement {
                name: "a".into(),
                attributes: vec![],
                content: vec![XmlContent::Element(deep)],
            };
        }
        let bad = XmlDocument { root: deep, ..good };
        assert!(bad.check().is_err());
    }
}
