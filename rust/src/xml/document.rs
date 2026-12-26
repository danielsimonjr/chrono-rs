//! An XML document that keeps the order of attributes, text and comments, and its text as tinyxml2 prints it.
#[cfg(any(test, target_arch = "wasm32"))]
use crate::json::Value;

use super::{read, xml_char, Result, MAX_BYTES, MAX_DEPTH, MAX_NODES};

/// Largest number of items of a document: attributes, texts, comments, the declaration and the two ends of every element.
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

    /// The number of items of the element without those of its child elements.
    fn items(&self) -> usize {
        let nested = |c: &&XmlContent| matches!(c, XmlContent::Element(_));
        let children = self.content.iter().filter(nested).count();
        2 + self.attributes.len() + self.content.len() - children
    }

    /// Whether the element can be written and read back. `left` counts the elements and the items and `bytes` the text
    /// that the document may still hold.
    fn check(&self, depth: usize, left: &mut [usize; 2], bytes: &mut usize) -> Option<()> {
        *left = [left[0].checked_sub(1)?, left[1].checked_sub(self.items())?];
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
                XmlContent::Comment(t) if t.contains("-->") => return None,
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

/// The number of values in a JSON text: one more than the commas outside of its strings.
#[cfg(any(test, target_arch = "wasm32"))]
fn json_values(text: &str) -> usize {
    let (mut count, mut quoted, mut escaped) = (1, false, false);
    for c in text.bytes() {
        match c {
            _ if escaped => escaped = false,
            b'\\' => escaped = quoted,
            b'"' => quoted = !quoted,
            b',' if !quoted => count += 1,
            _ => {}
        }
    }
    count
}

/// The exchange with JavaScript.
#[cfg(any(test, target_arch = "wasm32"))]
impl XmlElement {
    /// The element as one flat JSON array: `"o", name` opens an element, `"a", name, value` is an attribute, `"t", text`
    /// a text, `"c", text` a comment and `"x"` the end of the element.
    pub(crate) fn to_json(&self) -> String {
        fn put(out: &mut String, items: &[&str]) {
            for &item in items {
                out.push(if out.is_empty() { '[' } else { ',' });
                Value::Str(item.to_owned()).write(out);
            }
        }
        fn write(element: &XmlElement, out: &mut String) {
            put(out, &["o", &element.name]);
            for (name, value) in &element.attributes {
                put(out, &["a", name, value]);
            }
            for item in &element.content {
                match item {
                    XmlContent::Element(child) => write(child, out),
                    XmlContent::Text(text) => put(out, &["t", text]),
                    XmlContent::Comment(text) => put(out, &["c", text]),
                }
            }
            put(out, &["x"]);
        }
        let mut out = String::new();
        write(self, &mut out);
        out.push(']');
        out
    }

    /// The inverse of [Self::to_json]. The nesting is limited as in the reader; [XmlDocument::check] tests the rest.
    /// `room` is the rest of [XmlDocument::room]; a `text` with more is refused before it is read.
    pub(crate) fn from_json(text: &str, room: &mut [usize; 2]) -> Result<Self> {
        let bad = || "invalid XML element".to_owned();
        let rest = |i: usize, more: usize| {
            let rest = room[i].checked_sub(more);
            rest.ok_or("XML tree size limit exceeded")
        };
        *room = [rest(0, text.len())?, rest(1, json_values(text))?];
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
    /// The bytes and the values that the JSON of new elements at the places `found` of the root can have, when the
    /// changed document keeps to its limits: an escape doubles a byte, and an item has at most three values with ten
    /// bytes around them.
    #[cfg(any(test, target_arch = "wasm32"))]
    pub(crate) fn room(&self, found: &[usize]) -> [usize; 2] {
        fn add(element: &XmlElement, size: &mut [usize; 2]) {
            size[0] += element.name.len();
            size[1] += element.items();
            for (name, value) in &element.attributes {
                size[0] += name.len() + value.len();
            }
            for item in &element.content {
                match item {
                    XmlContent::Element(child) => add(child, size),
                    XmlContent::Text(text) | XmlContent::Comment(text) => size[0] += text.len(),
                }
            }
        }
        let (mut all, mut changed) = ([0; 2], [0; 2]);
        add(&self.root, &mut all);
        for &i in found {
            if let Some(XmlContent::Element(element)) = self.root.content.get(i) {
                add(element, &mut changed);
            }
        }
        let left = |i: usize, most: usize| most.saturating_sub(all[i] - changed[i]);
        let [bytes, items] = [left(0, MAX_BYTES), left(1, MAX_EVENTS)];
        [2 * bytes + 10 * items, 3 * items]
    }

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
        let around = self.before.len() + self.after.len() + usize::from(self.declaration.is_some());
        let mut left = [MAX_NODES, MAX_EVENTS.saturating_sub(around)];
        let mut bytes = MAX_BYTES;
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
                "<!-- -- --><a><!--k---><!-->--></a>",
                "<!-- -- -->\n<a>\n    <!--k--->\n    <!-->-->\n</a>\n",
            ),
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
        let read = |text: &str| XmlElement::from_json(text, &mut [usize::MAX; 2]);
        let text = "<a k='1' j='\"'>x<b/><!--c--><d><e l=''/>y</d></a>";
        let root = parse(text).unwrap().root;
        assert_eq!(read(&root.to_json()), Ok(root));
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
            assert!(read(bad).is_err(), "{bad}");
        }
        let deep = |n: usize| {
            let (open, close) = (vec![r#""o","a""#; n], vec![r#""x""#; n]);
            read(&format!("[{},{}]", open.join(","), close.join(",")))
        };
        assert!(deep(MAX_DEPTH).is_ok() && deep(MAX_DEPTH + 1).is_err());
    }

    #[test]
    fn every_kind_of_item_counts() {
        // The root and the element around the items take four.
        let items = MAX_EVENTS - 4;
        let elements = MAX_NODES - 2;
        for (item, most) in [
            ("<!---->", items),
            ("x<!---->", items / 2),
            ("<b/>", elements),
        ] {
            let text = |n: usize| format!("<r><a>{}</a></r>", item.repeat(n));
            let document = parse(&text(most)).unwrap();
            assert_eq!(document.check(), Ok(()));
            assert!(parse(&text(most + 1)).is_err(), "{item}");
        }
        let attributes = |n: usize| (0..n).map(|i| format!(" a{i}=''")).collect::<String>();
        let text = |n: usize| format!("<r><a{}/></r>", attributes(n));
        let mut document = parse(&text(items)).unwrap();
        assert!(parse(&text(items + 1)).is_err());
        assert_eq!(document.check(), Ok(()));
        // The same limits hold for a change.
        document.root.set_attribute("one", "more");
        assert!(document.check().is_err());
    }

    #[test]
    fn a_change_has_the_room_that_the_document_leaves() {
        // Eight items with six bytes around the two changed elements.
        let document = parse("<r k='v'><b/><a>x</a><b>y</b><a j='z'/></r>").unwrap();
        let [bytes, values] = document.room(&[1, 3]);
        assert_eq!(values, 3 * (MAX_EVENTS - 8));
        assert_eq!(bytes, 2 * (MAX_BYTES - 6) + 10 * (MAX_EVENTS - 8));
        // Every element that keeps the document in its limits has this room: here only attributes.
        let element = XmlElement {
            name: "a".into(),
            attributes: (0..MAX_EVENTS - 10)
                .map(|i| (format!("a{i}"), "\"".into()))
                .collect(),
            content: vec![],
        };
        let (small, large) = ("[\"o\",\"a\",\"x\"]", element.to_json());
        let mut room = [bytes, values];
        XmlElement::from_json(small, &mut room).unwrap();
        XmlElement::from_json(&large, &mut room).unwrap();
        assert_eq!(room[1], 0);
        let left = room;
        assert!(XmlElement::from_json(small, &mut room).is_err());
        assert_eq!(room, left);
        // Commas and quotes inside of a string are no values.
        assert_eq!(json_values(r#"["a,\",\\",1,[2,"3"]]"#), 4);
        let error = |room: [usize; 2]| XmlElement::from_json(small, &mut room.clone()).err();
        assert_eq!(error([small.len(), 3]), None);
        for room in [[small.len() - 1, 3], [small.len(), 2]] {
            assert_eq!(error(room).as_deref(), Some("XML tree size limit exceeded"));
        }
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
            |e| e.content.push(XmlContent::Comment("a-->b".into())),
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
