//! Visualization settings, visual shapes, body and joint lists and the
//! report text of ChParserAdams.
//!
//! [Settings] holds `VisType` and the verbose flag with the C++ defaults.
//! [visual_shapes] places the GRAPHICS shapes of a [Model] on its parts as
//! ChParserAdams.cpp:521 does. Lengths are in metres; frames are relative
//! to the part reference frame.
use super::{Attachment, Kind, Model, Part, Shape};
use crate::cxx_text;
use crate::math::{Frame, Quat, Vec3};

/// `ChParserAdams::VisType`: the shapes of the GRAPHICS records
/// (`Loaded`, the default) or none.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum VisType {
    Loaded,
    None,
}

/// The options of ChParserAdams.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Settings {
    /// `m_visType`, [VisType::Loaded].
    pub vis: VisType,
    /// `m_verbose`, false. ChParserAdams stores it and never reads it, so it
    /// changes nothing here either.
    pub verbose: bool,
}

impl Default for Settings {
    fn default() -> Self {
        Self {
            vis: VisType::Loaded,
            verbose: false,
        }
    }
}

impl Settings {
    /// `SetVisualizationType`.
    pub fn set_visualization_type(&mut self, vis: VisType) {
        self.vis = vis;
    }

    /// `SetVerbose`.
    pub fn set_verbose(&mut self, value: bool) {
        self.verbose = value;
    }
}

/// A visual shape on a part: the geometry and its frame in the part
/// reference frame. A cylinder axis and a box are along the frame axes; the
/// shape is centred on the frame, as ChVisualShapeCylinder, ChVisualShapeBox
/// and ChVisualShapeEllipsoid are.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct VisualShape {
    pub part: usize,
    pub shape: Shape,
    pub frame: Frame,
}

/// The visual shapes of the GRAPHICS records, in document order; none with
/// [VisType::None].
///
/// ADAMS places a CYLINDER with its `CM` marker at the center of one end,
/// the cylinder running along the marker Z axis, and a BOX with its `CORNER`
/// marker at one corner, the box running along the marker axes. By default
/// the shapes are centred accordingly. ChParserAdams.cpp:543 and :615 centre
/// both shapes on the marker instead; `compiled_quirks` reproduces that. An
/// ellipsoid is centred on its `CM` marker with the axes of the part
/// reference frame (QUNIT, ChParserAdams.cpp:573) either way. A box whose
/// corner field is the abbreviation `COR` is drawn by default and left out
/// with `compiled_quirks`, as the C++ never reads its marker.
pub fn visual_shapes(
    model: &Model,
    settings: &Settings,
    compiled_quirks: bool,
) -> Vec<VisualShape> {
    if settings.vis == VisType::None {
        return vec![];
    }
    model
        .graphics
        .iter()
        .filter(|g| !(compiled_quirks && g.abbreviated))
        .map(|g| {
            let m = g.marker;
            let offset = match g.shape {
                Shape::Cylinder { length, .. } => Vec3::new(0., 0., length / 2.),
                Shape::Box { size } => size / 2.,
                Shape::Ellipsoid { .. } => Vec3::ZERO,
            };
            let frame = match g.shape {
                Shape::Ellipsoid { .. } => Frame::new(m.position, Quat::IDENTITY),
                _ if compiled_quirks => m,
                _ => Frame::new(m.transform_point(offset), m.rotation),
            };
            VisualShape {
                part: g.part,
                shape: g.shape,
                frame,
            }
        })
        .collect()
}

/// The joint type of the deck, as `JointInfo::type`.
pub fn joint_type(kind: Kind) -> &'static str {
    match kind {
        Kind::Revolute => "REVOLUTE",
        Kind::Prismatic => "TRANSLATIONAL",
        Kind::Cylindrical => "CYLINDRICAL",
        Kind::Spherical => "SPHERICAL",
        Kind::Universal => "HOOKE",
    }
}

impl Model {
    /// `Report::GetBody`: the part with this identifier.
    pub fn get_body(&self, name: &str) -> Option<&Part> {
        self.parts.iter().find(|p| p.id == name)
    }

    /// `Report::GetJoint`: the joint with this identifier.
    pub fn get_joint(&self, name: &str) -> Option<&Attachment> {
        self.joints.iter().find(|j| j.id == name)
    }

    /// `GetBodyList`: the parts in system order. ChParserAdams declares
    /// `m_bodyList` but never fills it (ChParserAdams.h:117), so with
    /// `compiled_quirks` the list is empty.
    pub fn body_list(&self, compiled_quirks: bool) -> &[Part] {
        if compiled_quirks {
            &[]
        } else {
            &self.parts
        }
    }

    /// `GetJointList`: the joints in system order; empty with
    /// `compiled_quirks`, as the C++ never fills `m_jointList`.
    pub fn joint_list(&self, compiled_quirks: bool) -> &[Attachment] {
        if compiled_quirks {
            &[]
        } else {
            &self.joints
        }
    }
}

/// The text of `Report::Print`. The report maps are unordered in C++, so
/// the entry lines of each section are sorted here.
pub fn report(model: &Model) -> String {
    let mut out = String::new();
    let mut section = |title: &str, mut lines: Vec<String>| {
        lines.sort();
        out.push_str(&format!("Parsed {} {title}:\n", lines.len()));
        for l in lines {
            out.push_str(&l);
            out.push('\n');
        }
    };
    section(
        "bodies",
        model
            .parts
            .iter()
            .map(|p| format!("   name: \"{}\"", p.id))
            .collect(),
    );
    section(
        "joints",
        model
            .joints
            .iter()
            .map(|j| format!("   name: \"{}\", type: \"{}\"", j.id, joint_type(j.kind)))
            .collect(),
    );
    out
}

/// Bytes of the text that [run_program] returns at most.
pub const MAX_PROGRAM_OUTPUT: usize = 8 << 20;

/// Largest program before the `deck` line, in bytes (1 MiB).
pub const MAX_PROGRAM_LENGTH: usize = 1 << 20;

/// The console text of `Parse`. With `compiled_quirks` and
/// [VisType::Loaded], a BOX record with the abbreviation `COR` gives two
/// "Unexpected token" lines (ChParserAdams.cpp:107), one for the field name
/// (a LABEL, 1) and one for the marker identifier (a VALUE, 2) that the
/// loop then reads as a name. By default [visual_shapes] reads `COR` as
/// `CORNER` and draws the box, so there is nothing to report.
pub fn console(model: &Model, settings: &Settings, compiled_quirks: bool) -> String {
    let mut out = String::new();
    if settings.vis == VisType::None || !compiled_quirks {
        return out;
    }
    for g in model.graphics.iter().filter(|g| g.abbreviated) {
        out.push_str("Unexpected token occurred, token should have been: 1, got 1,COR\n");
        out.push_str(&format!(
            "Unexpected token occurred, token should have been: 1, got 2,{}\n",
            g.marker_id
        ));
    }
    out
}

fn g17(v: f64) -> String {
    cxx_text::general(v, 17)
}

/// Run a settings program on a deck: lines `visualization,loaded|none`,
/// `verbose,0|1` and `quirks,0|1`, then `shapes` (one row
/// `shape,part,kind,a,b,c,frame` per visual shape: kind 0 cylinder with
/// radius and height, 1 ellipsoid with its radii, 2 box with its half
/// lengths, then position XYZ and rotation WXYZ), `lists` (`lists,bodies,
/// joints`: the lengths of GetBodyList and GetJointList), `get,NAME`
/// (`getbody,NAME,index` and `getjoint,NAME,index`, -1 for none) or
/// `report`, and a line `deck` followed by the ADAMS deck. Returns the
/// printed text or an error for a malformed line, a refused deck or a
/// program longer than [MAX_PROGRAM_LENGTH].
pub fn run_program(text: &str) -> Result<String, String> {
    let (program, deck) = text.split_once("\ndeck\n").ok_or("missing deck line")?;
    if program.len() > MAX_PROGRAM_LENGTH {
        return Err("program too long".into());
    }
    let model = Model::parse(deck).ok_or("deck refused")?;
    let mut settings = Settings::default();
    let mut quirks = false;
    let mut out = String::new();
    let flag = |v: &str, line: &str| match v {
        "0" => Ok(false),
        "1" => Ok(true),
        _ => Err(format!("bad flag in {line}")),
    };
    for line in program.lines() {
        let (head, value) = line.split_once(',').unwrap_or((line, ""));
        match head {
            "visualization" => settings.set_visualization_type(match value {
                "loaded" => VisType::Loaded,
                "none" => VisType::None,
                _ => return Err(format!("bad type in {line}")),
            }),
            "verbose" => settings.set_verbose(flag(value, line)?),
            "quirks" => quirks = flag(value, line)?,
            "shapes" if value.is_empty() => {
                // Part by part, as the visual models of the bodies list them.
                let mut shapes = visual_shapes(&model, &settings, quirks);
                shapes.sort_by_key(|s| s.part);
                for s in shapes {
                    let (kind, a, b, c) = match s.shape {
                        Shape::Cylinder { radius, length } => (0, radius, length, 0.),
                        Shape::Ellipsoid { scale } => (1, scale.x, scale.y, scale.z),
                        Shape::Box { size } => (2, size.x / 2., size.y / 2., size.z / 2.),
                    };
                    let (p, q) = (s.frame.position, s.frame.rotation);
                    let numbers = [a, b, c, p.x, p.y, p.z, q.w, q.x, q.y, q.z]
                        .map(g17)
                        .join(",");
                    out.push_str(&format!("shape,{},{kind},{numbers}\n", s.part));
                }
            }
            "lists" if value.is_empty() => out.push_str(&format!(
                "lists,{},{}\n",
                model.body_list(quirks).len(),
                model.joint_list(quirks).len()
            )),
            "get" if !value.is_empty() && !value.contains(',') => {
                let body = model.parts.iter().position(|p| p.id == value);
                let joint = model.joints.iter().position(|j| j.id == value);
                debug_assert_eq!(body.is_some(), model.get_body(value).is_some());
                let index = |i: Option<usize>| i.map_or(-1, |i| i as i64);
                out.push_str(&format!(
                    "getbody,{value},{}\ngetjoint,{value},{}\n",
                    index(body),
                    index(joint)
                ));
            }
            "console" if value.is_empty() => {
                for l in console(&model, &settings, quirks).lines() {
                    out.push_str(&format!("console,{l}\n"));
                }
            }
            "report" if value.is_empty() => {
                for l in report(&model).lines() {
                    out.push_str(&format!("report,{l}\n"));
                }
            }
            _ => return Err(format!("unknown line {line}")),
        }
        if out.len() > MAX_PROGRAM_OUTPUT {
            return Err("output too long".into());
        }
    }
    Ok(out)
}
