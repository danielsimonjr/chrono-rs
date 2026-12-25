//! Standalone ChLinkDistance documents with explicitly external ChBody IDs.
//! Body state and link reactions belong to the surrounding simulation.
use super::{body, math_archive, Object, Vec3, MAX_BYTES, MAX_ID};
use crate::{joints::Mode, physics::System};

const VERSIONS: [&str; 5] = [
    "_version_ChLinkDistance",
    "_version_N6chrono6ChLinkE",
    "_version_N6chrono10ChLinkBaseE",
    "_version_ChPhysicsItem",
    "_version_N6chrono5ChObjE",
];

pub(super) fn mode(name: &str) -> Option<Mode> {
    match name {
        "BILATERAL" => Some(Mode::Rod),
        "UNILATERAL_MAXDISTANCE" => Some(Mode::MaxDistance),
        "UNILATERAL_MINDISTANCE" => Some(Mode::MinDistance),
        _ => None,
    }
}
pub(super) fn mode_name(mode: Mode) -> &'static str {
    match mode {
        Mode::Rod => "BILATERAL",
        Mode::MaxDistance => "UNILATERAL_MAXDISTANCE",
        Mode::MinDistance => "UNILATERAL_MINDISTANCE",
    }
}

/// One by-value or shared ChLinkDistance record with no attached visuals.
#[derive(Clone, Debug, PartialEq)]
pub struct DistanceArchive {
    pub object_id: Option<u32>,
    pub body_ids: [u32; 2],
    pub name: String,
    pub tag: i32,
    pub time: f64,
    pub disabled: bool,
    pub valid: bool,
    pub broken: bool,
    pub local: [Vec3; 2],
    pub length: f64,
    pub mode: Mode,
}

/// `ChLinkDistance()`: a rod of length zero between points that are not set, on no body (id 0). The
/// name is empty; the C++ constructor numbers its objects (`_obj_1`). [DistanceArchive::to_json]
/// refuses it until it has two bodies and a length.
impl Default for DistanceArchive {
    fn default() -> Self {
        Self {
            object_id: None,
            body_ids: [0; 2],
            name: String::new(),
            tag: -1,
            time: 0.,
            disabled: false,
            valid: true,
            broken: false,
            local: [Vec3::ZERO; 2],
            length: 0.,
            mode: Mode::Rod,
        }
    }
}

impl DistanceArchive {
    fn supported(&self) -> bool {
        self.object_id.is_none_or(|id| (1..=MAX_ID).contains(&id))
            && self.body_ids.iter().all(|id| (1..=MAX_ID).contains(id))
            && self.body_ids[0] != self.body_ids[1]
            && self.name.len() <= MAX_BYTES
            && !self.name.contains('\0')
            && self.time.is_finite()
            && self.length.is_finite()
            && self.length > 0.
            && self.local.iter().all(|v| v.is_finite())
    }

    pub fn from_json(text: &str) -> Option<Self> {
        if text.len() > MAX_BYTES {
            return None;
        }
        let root = Object::parse_archive(text)?;
        let o = root.object("link")?;
        let pointer = o.contains("_object_ID");
        let visual = o.object("visual_model")?;
        if !root.only_keys(&["link"])
            || o.keys().count() != 19 + 2 * usize::from(pointer)
            || !VERSIONS.iter().all(|key| o.id(key) == Some(0))
            || !visual.only_keys(&["_reference_ID"])
            || visual.id("_reference_ID")? != 0
            || !o.empty_array("cameras")
        {
            return None;
        }
        let object_id = if pointer {
            if o.string("_type")? != "ChLinkDistance" {
                return None;
            }
            Some(o.id("_object_ID")?)
        } else {
            None
        };
        let external = |key: &str| -> Option<u32> {
            let b = o.object(key)?;
            if !b.only_keys(&["_type", "_external_ID"]) || b.string("_type")? != "ChBody" {
                return None;
            }
            b.id("_external_ID")
        };
        let p = o.object("m_pos1")?;
        let q = o.object("m_pos2")?;
        if p.keys().count() != 4 || p.id(math_archive::VECTOR)? != 0 || q.keys().count() != 3 {
            return None;
        }
        let archive = Self {
            object_id,
            body_ids: [external("m_body1")?, external("m_body2")?],
            name: o.string("m_name")?.to_owned(),
            tag: o.signed("m_tag")?,
            time: o.number("ChTime")?,
            disabled: o.boolean("disabled")?,
            valid: o.boolean("valid")?,
            broken: o.boolean("broken")?,
            local: [body::vector(p)?, body::vector(q)?],
            length: o.number("distance")?,
            mode: mode(o.string("ChLinkDistance__Mode")?)?,
        };
        archive.supported().then_some(archive)
    }

    pub fn to_json(&self) -> Option<String> {
        if !self.supported() {
            return None;
        }
        let external = |id| {
            let mut b = Object::archive_record([]);
            b.insert_text("_type", "ChBody");
            b.insert_integer("_external_ID", id);
            b
        };
        let mut visual = Object::archive_record([]);
        visual.insert_integer("_reference_ID", 0);
        let mut link = Object::archive_record([
            ("visual_model", visual),
            ("m_body1", external(self.body_ids[0])),
            ("m_body2", external(self.body_ids[1])),
            ("m_pos1", math_archive::vector(self.local[0], true)?),
            ("m_pos2", math_archive::vector(self.local[1], false)?),
        ]);
        if let Some(id) = self.object_id {
            link.insert_text("_type", "ChLinkDistance");
            link.insert_integer("_object_ID", id);
        }
        for key in VERSIONS {
            link.insert_integer(key, 0);
        }
        link.insert_text("m_name", &self.name);
        link.insert_signed("m_tag", self.tag);
        link.insert_number("ChTime", self.time);
        link.add_archive_objects("cameras", vec![]);
        link.insert_boolean("disabled", self.disabled);
        link.insert_boolean("valid", self.valid);
        link.insert_boolean("broken", self.broken);
        link.insert_number("distance", self.length);
        link.insert_text("ChLinkDistance__Mode", mode_name(self.mode));
        let text = Object::archive_record([("link", link)]).to_archive()?;
        (text.len() <= MAX_BYTES).then_some(text)
    }

    /// Save active geometry by value using caller-assigned external body
    /// IDs in endpoint order. The name is empty, where a new C++ object is
    /// named `_obj_` and its identifier; the tag is ChObj's default -1.
    pub fn capture(system: &System, id: usize, body_ids: [u32; 2]) -> Option<Self> {
        let link = system.distance_link(id).ok()?;
        let archive = Self {
            object_id: None,
            body_ids,
            name: String::new(),
            tag: -1,
            time: system.time(),
            disabled: false,
            valid: true,
            broken: false,
            local: link.local(),
            length: link.imposed_distance,
            mode: link.mode,
        };
        archive.supported().then_some(archive)
    }

    /// Bind an active link to two current bodies. Each pair is (external ID,
    /// system body index). Metadata remains on the archive, and loading
    /// geometry does not change the system clock or body poses.
    pub fn bind(&self, system: &mut System, bindings: [(u32, usize); 2]) -> Option<usize> {
        if !self.supported() || self.disabled || self.broken || !self.valid {
            return None;
        }
        let find = |id| bindings.iter().find(|b| b.0 == id).map(|b| b.1);
        let bodies = [find(self.body_ids[0])?, find(self.body_ids[1])?];
        system
            .add_distance_link(bodies, self.local, true, Some(self.length), self.mode)
            .ok()
    }
}
