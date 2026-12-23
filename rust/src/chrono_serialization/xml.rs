// Copyright (c) 2014 projectchrono.org. BSD license, see LICENSE.
//! ChArchiveOutXML and ChArchiveInXML as conversions of the JSON archive text.
//!
//! The reader follows ChArchiveInXML: it finds members by name, so the order of the
//! elements does not matter, and it takes `_type`, `_object_ID`, `_reference_ID` and
//! `_external_ID` from attributes. Array elements are named `0`, `1`, ... XML does not
//! store scalar types. A text that reads as a number or `true` or `false` becomes a
//! number or a boolean, unless its member name is in `string_keys`. A string member
//! such as `m_name` that can hold digits belongs in `string_keys`.
//!
//! Deviations from the C++ writer: the Rust writer escapes `&`, `<` and `>` in text,
//! because rapidxml decodes them on read. It rejects a member name that is not a valid
//! XML name (for example one with a space). Reals print with the shortest text that
//! reads back exactly, as ChArchiveOutXML does with `full_precision` on.
//!
//! The reader rejects malformed XML, repeated names, DTDs, CDATA, processing
//! instructions, input over 4 MiB, nesting over 15 levels and over 200000 elements.

pub use crate::vehicle_json::archive_xml::XmlOptions;
use crate::vehicle_json::{archive_xml, Object};

/// Convert a JSON archive document to ChArchiveXML text. The top-level members become
/// top-level elements, with no XML declaration.
pub fn json_to_xml(json: &str) -> Option<String> {
    archive_xml::write(&Object::parse_archive(json)?)
}

/// Convert ChArchiveXML text to a JSON archive document with sorted keys.
/// `options` lists the member names the text cannot type.
pub fn xml_to_json(xml: &str, options: &XmlOptions) -> Option<String> {
    archive_xml::read(xml, options)?.to_archive()
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::fs;

    fn fixtures() -> Vec<(String, String)> {
        let dir = concat!(env!("CARGO_MANIFEST_DIR"), "/tests");
        let mut found = Vec::new();
        for entry in fs::read_dir(dir).unwrap() {
            let path = entry.unwrap().path();
            if path.extension().is_some_and(|e| e == "json") {
                let text = fs::read_to_string(&path).unwrap();
                found.push((
                    path.file_name().unwrap().to_string_lossy().into_owned(),
                    text,
                ));
            }
        }
        found.sort();
        found
    }

    /// True when a member name of the JSON text holds a space. Such a name is
    /// not a valid XML name.
    fn has_spaced_name(json: &str) -> bool {
        let parts: Vec<&str> = json.split('"').collect();
        parts
            .windows(2)
            .skip(1)
            .step_by(2)
            .any(|pair| pair[0].contains(' ') && pair[1].trim_start().starts_with(':'))
    }

    #[test]
    fn every_json_archive_fixture_survives_xml() {
        let mut archives = 0;
        for (name, json) in fixtures() {
            let Some(object) = Object::parse_archive(&json) else {
                continue;
            };
            let Some(xml) = archive_xml::write(&object) else {
                assert!(has_spaced_name(&json), "{name} does not convert");
                continue;
            };
            let back = archive_xml::read(&xml, &XmlOptions::default())
                .unwrap_or_else(|| panic!("{name}: XML does not read back\n{xml}"));
            assert_eq!(archive_xml::difference(&object, &back), None, "{name}");
            // The second conversion is stable.
            assert_eq!(archive_xml::write(&back).unwrap(), xml, "{name}");
            archives += 1;
        }
        assert!(archives >= 200, "only {archives} archives converted");
    }

    #[test]
    fn cxx_text_shapes_are_read() {
        let xml = "<?xml version=\"1.0\"?>\n<body _object_ID=\"1\">\n\t<m_name>b&amp;1</m_name>\n\t<ok>true</ok>\n\t<x>1e-05</x>\n\t<n>-3</n>\n\t<list>\n\t\t<0>1</0>\n\t\t<1>2.5</1>\n\t</list>\n\t<none>\n\t</none>\n\t<ref _reference_ID=\"0\">\n\t</ref>\n</body>\n";
        let json = xml_to_json(xml, &XmlOptions::default()).unwrap();
        assert!(json.contains("\"m_name\":\"b&1\""));
        assert!(json.contains("\"ok\":true") && json.contains("\"n\":-3"));
        assert!(json.contains("\"list\":[1.0,2.5]") && json.contains("\"none\":[]"));
        assert!(json.contains("\"ref\":{\"_reference_ID\":0}"));
        assert!(json.contains("\"_object_ID\":1") && json.contains("\"x\":1e-5"));
    }

    #[test]
    fn malformed_or_hostile_xml_is_rejected() {
        let ok = "<a>\n\t<b>1</b>\n</a>\n";
        assert!(xml_to_json(ok, &XmlOptions::default()).is_some());
        for bad in [
            "<a><b>1</b>",
            "<a><b>1</c></a>",
            "<a><b>1</b><b>2</b></a>",
            "<a x=\"1\" x=\"2\"></a>",
            "<a>&bogus;</a>",
            "<a>& </a>",
            "<!DOCTYPE a><a>1</a>",
            "<a><![CDATA[1]]></a>",
            "<a><?pi?></a>",
            "<a>text<b>1</b></a>",
            "<a><0>1</0><2>2</2></a>",
            "<a><0>1</0><1>x</1></a>",
            "<a></a><a></a>",
            "<a _object_ID=\"x\"></a>",
            "<a>1</a>trailing",
            "<1>1</1>",
            "",
        ] {
            assert!(xml_to_json(bad, &XmlOptions::default()).is_none(), "{bad}");
        }
        // ChArchiveInXML asks only for the four attributes that it writes (ChArchiveXML.cpp:434-496), so any other
        // attribute is read past and ignored. Skipping costs nothing per earlier attribute: 300,000 of them in
        // 3.3 MiB are one pass.
        let all = "<a _type=\"T\" _object_ID=\"1\" _reference_ID=\"2\" _external_ID=\"3\"></a>";
        assert!(xml_to_json(all, &XmlOptions::default()).is_some());
        assert_eq!(
            xml_to_json("<a foo=\"1\"></a>", &XmlOptions::default()).as_deref(),
            Some("{\"a\":\"\"}")
        );
        let typed = xml_to_json(
            "<a other=\"1\" _type=\"T\" x='&lt;'><b>2</b></a>",
            &XmlOptions::default(),
        )
        .unwrap();
        assert_eq!(typed, "{\"a\":{\"_type\":\"T\",\"b\":2}}");
        let many: String = (0..300_000).map(|i| format!(" a{i}=\"\"")).collect();
        assert!(many.len() < 4 << 20);
        assert_eq!(
            xml_to_json(
                &format!("<a _type=\"T\"{many}></a>"),
                &XmlOptions::default()
            )
            .as_deref(),
            Some("{\"a\":{\"_type\":\"T\"}}")
        );
        // An ignored attribute must still be well formed.
        for bad in [
            "<a foo></a>",
            "<a foo=1></a>",
            "<a foo=\"<\"></a>",
            "<a foo=\"&bogus;\"></a>",
        ] {
            assert!(xml_to_json(bad, &XmlOptions::default()).is_none(), "{bad}");
        }
        let deep = "<a>".repeat(40) + &"</a>".repeat(40);
        assert!(xml_to_json(&deep, &XmlOptions::default()).is_none());
        let big = format!("<a>{}</a>", "x".repeat(5 * 1024 * 1024));
        assert!(xml_to_json(&big, &XmlOptions::default()).is_none());
        // A member name with a space cannot be written.
        assert!(json_to_xml("{\"tool frame\":{\"x\":1.5}}").is_none());
    }
}
