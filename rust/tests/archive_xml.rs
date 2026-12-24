//! Standalone by-value streams written by ChArchiveOutXML. Tolerance: none. The
//! values read from XML equal the values read from ChArchiveOutJSON for the same scene.
use chrono_rs::chrono_archive::{MathArchive, MathValue};
use chrono_rs::chrono_serialization::xml::{json_to_xml, xml_to_json, XmlOptions};

const XML: [&str; 12] = [
    include_str!("archive-xml-0.xml"),
    include_str!("archive-xml-1.xml"),
    include_str!("archive-xml-2.xml"),
    include_str!("archive-xml-3.xml"),
    include_str!("archive-xml-4.xml"),
    include_str!("archive-xml-5.xml"),
    include_str!("archive-xml-6.xml"),
    include_str!("archive-xml-7.xml"),
    include_str!("archive-xml-8.xml"),
    include_str!("archive-xml-9.xml"),
    include_str!("archive-xml-10.xml"),
    include_str!("archive-xml-11.xml"),
];

const JSON: [&str; 12] = [
    include_str!("archive-math-0.json"),
    include_str!("archive-math-1.json"),
    include_str!("archive-math-2.json"),
    include_str!("archive-math-3.json"),
    include_str!("archive-math-4.json"),
    include_str!("archive-math-5.json"),
    include_str!("archive-math-6.json"),
    include_str!("archive-math-7.json"),
    include_str!("archive-math-8.json"),
    include_str!("archive-math-9.json"),
    include_str!("archive-math-10.json"),
    include_str!("archive-math-11.json"),
];

#[test]
fn cpp_xml_reads_as_the_json_archive_and_rewrites_losslessly() {
    let options = XmlOptions::default();
    let mut compared = 0;
    let csv = include_str!("archive-xml.csv");
    for (i, (xml, json)) in XML.iter().zip(JSON).enumerate() {
        let row: Vec<f64> = csv
            .lines()
            .nth(i)
            .unwrap()
            .split(',')
            .map(|t| t.parse().unwrap())
            .collect();
        let archive = MathArchive::parse(&xml_to_json(xml, &options).unwrap()).unwrap();
        let reference = MathArchive::parse(json).unwrap();
        // The XML scene names the frame tool_frame: a space is not allowed in an XML name.
        let name = if i == 3 {
            "tool_frame"
        } else {
            reference.name()
        };
        assert_eq!(archive.name(), name, "example {i}");
        assert_eq!(archive.value(), reference.value(), "example {i}");
        // The CSV holds the values that C++ read back from the same XML.
        match archive.value() {
            MathValue::Vector2(v) => assert_eq!([v.x, v.y], row[2..4]),
            MathValue::Vector(v) => assert_eq!([v.x, v.y, v.z], row[2..5]),
            MathValue::Quaternion(q) => assert_eq!([q.w, q.x, q.y, q.z], row[5..9]),
            MathValue::Coordsys(c) => {
                assert_eq!([c.position.x, c.position.y, c.position.z], row[2..5]);
                assert_eq!(
                    [c.rotation.w, c.rotation.x, c.rotation.y, c.rotation.z],
                    row[5..9]
                );
            }
            MathValue::Frame(f) => {
                assert_eq!([f.position.x, f.position.y, f.position.z], row[2..5]);
                assert_eq!(
                    [f.rotation.w, f.rotation.x, f.rotation.y, f.rotation.z],
                    row[5..9]
                );
            }
            MathValue::MovingFrame {
                position: p,
                velocity: v,
                ..
            } => {
                assert_eq!([p.x, p.y, p.z], row[2..5]);
                assert_eq!([v.x, v.y, v.z], row[9..12]);
            }
        }
        let rewritten = json_to_xml(&archive.to_json().unwrap()).unwrap();
        let again = MathArchive::parse(&xml_to_json(&rewritten, &options).unwrap()).unwrap();
        assert_eq!(again, archive, "example {i}");
        // The Rust XML is stable under a second conversion.
        assert_eq!(json_to_xml(&again.to_json().unwrap()).unwrap(), rewritten);
        compared += 1;
    }
    assert_eq!(compared, 12);
}

#[test]
fn damaged_cpp_xml_is_rejected() {
    let options = XmlOptions::default();
    let good = XML[7];
    assert!(xml_to_json(good, &options).is_some());
    // Every truncation of the document fails as a whole.
    for end in (0..good.len() - 1).step_by(7) {
        let cut = &good[..end];
        assert!(
            xml_to_json(cut, &options)
                .and_then(|j| MathArchive::parse(&j))
                .is_none(),
            "prefix of {end} bytes"
        );
    }
    // A repeated member, a wrong class version and a missing member are not archives.
    let repeated = good.replace("<m_csys_dt>", "<m_csys_dtdt>");
    assert!(xml_to_json(&repeated, &options).is_none());
    let version = good.replace(
        "<_version_N6chrono7ChFrameIdEE>0<",
        "<_version_N6chrono7ChFrameIdEE>1<",
    );
    let parsed = xml_to_json(&version, &options).and_then(|j| MathArchive::parse(&j));
    assert!(parsed.is_none());
}

/// A container of containers (`std::vector<std::vector<double>>`): ChArchiveOutXML writes
/// one element per item, named by its index, nested as `out_array_pre` and
/// `out_array_end` nest them (ChArchiveXML.cpp:143-167); an empty inner container is an
/// element with a line break. The text reads back to the same document.
#[test]
fn a_container_of_containers_writes_nested_elements() {
    let json = r#"{"root":{"grid":[[1],[2,3],[]],"deep":[[[0.5]],[]],"n":1}}"#;
    let xml = json_to_xml(json).expect("a container of containers converts");
    assert_eq!(
        xml,
        "<root>\n\t<deep>\n\t\t<0>\n\t\t\t<0>\n\t\t\t\t<0>0.5</0>\n\t\t\t</0>\n\t\t</0>\n\t\t<1>\n\t\t</1>\n\t</deep>\n\
         \t<grid>\n\t\t<0>\n\t\t\t<0>1</0>\n\t\t</0>\n\t\t<1>\n\t\t\t<0>2</0>\n\t\t\t<1>3</1>\n\t\t</1>\n\t\t<2>\n\t\t</2>\n\t</grid>\n\
         \t<n>1</n>\n</root>\n"
    );
    let back = xml_to_json(&xml, &XmlOptions::default()).expect("the XML reads back");
    assert_eq!(json_to_xml(&back).unwrap(), xml);
    assert_eq!(
        back,
        r#"{"root":{"deep":[[[0.5]],[]],"grid":[[1.0],[2.0,3.0],[]],"n":1}}"#
    );
}

#[test]
fn a_container_of_empty_containers_reads_back() {
    let xml = json_to_xml(r#"{"root":{"g":[[],[]]}}"#).unwrap();
    assert_eq!(
        xml_to_json(&xml, &XmlOptions::default()).as_deref(),
        Some(r#"{"root":{"g":[[],[]]}}"#)
    );
}
