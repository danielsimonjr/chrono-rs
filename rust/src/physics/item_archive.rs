//! ChArchiveOutJSON documents of the contact materials, contact containers, feeders and indexed items of
//! `src/chrono/physics`, in the C++ field order with GCC class names.
//!
//! Every reader takes what the writer beside it or C++ wrote, with any name for the one field of the document, and
//! refuses malformed text, unknown fields and values that the class refuses, with nothing changed. Documents are at most
//! 2 MiB.
use super::{
    contact_material::{
        CompositeNsc, CompositeSmc, CompositionStrategy, ContactMaterial, ContactMaterialData,
        ContactMaterialNsc, ContactMaterialSmc, SurfaceFriction,
    },
    object::MAX_NAME,
    ContactContainer, Feeder, System,
};
use crate::geometry::archive::{Node, Reader, Writer};

pub(crate) const NSC: &str = "ChContactMaterialNSC";
pub(crate) const SMC: &str = "ChContactMaterialSMC";
const MATERIAL: &str = "ChContactMaterial";
const DATA: &str = "ChContactMaterialData";
const COMPOSITE: &str = "ChContactMaterialComposite";
const COMPOSITE_NSC: &str = "ChContactMaterialCompositeNSC";
const STRATEGY: &str = "ChContactMaterialCompositionStrategy";
const OBJECT: &str = "N6chrono5ChObjE";
const ITEM: &str = "ChPhysicsItem";
const CONTAINER: &str = "N6chrono18ChContactContainerE";
const CONTAINER_NSC: &str = "ChContactContainerNSC";
const CONTAINER_SMC: &str = "ChContactContainerSMC";
const FEEDER: &str = "ChFeeder";
const NODES: &str = "N6chrono14ChIndexedNodesE";
/// The key of `VersionWrite(int)`.
const PLAIN_VERSION: &str = "_version";
pub(super) const PARTICLES: &str = "N6chrono18ChIndexedParticlesE";

const SURFACE: [&str; 5] = [
    "static_friction",
    "sliding_friction",
    "rolling_friction",
    "spinning_friction",
    "restitution",
];
const NSC_FIELDS: [&str; 6] = [
    "cohesion",
    "dampingf",
    "compliance",
    "complianceT",
    "complianceRoll",
    "complianceSpin",
];
const SMC_FIELDS: [&str; 9] = [
    "young_modulus",
    "poisson_ratio",
    "constant_adhesion",
    "adhesionMultDMT",
    "adhesionSPerko",
    "kn",
    "kt",
    "gn",
    "gt",
];
const DATA_FIELDS: [&str; 8] = ["mu", "cr", "Y", "nu", "kn", "gn", "kt", "gt"];
const SCREW: [&str; 6] = ["v_x", "v_y", "v_z", "w_x", "w_y", "w_z"];

fn write_floats<const N: usize>(w: &mut Writer, keys: [&str; N], values: [f32; N]) -> Option<()> {
    for (key, value) in keys.into_iter().zip(values) {
        value.is_finite().then(|| w.raw(key, value))?;
    }
    Some(())
}

/// The fields as floats. A number beyond the single precision range is refused.
fn read_floats<const N: usize>(n: &Node, keys: [&str; N]) -> Option<[f32; N]> {
    let mut values = [0.; N];
    for (key, value) in keys.into_iter().zip(&mut values) {
        *value = n.number(key)? as f32;
        value.is_finite().then_some(())?;
    }
    Some(values)
}

/// `ArchiveOut` of ChContactMaterialNSC or ChContactMaterialSMC with that of ChContactMaterial. None for an invalid
/// material.
pub(crate) fn write_material(w: &mut Writer, material: &ContactMaterial) -> Option<()> {
    let (class, f) = match material {
        ContactMaterial::Nsc(m) => (NSC, m.valid().then_some(m.friction)?),
        ContactMaterial::Smc(m) => (SMC, m.valid().then_some(m.friction)?),
    };
    w.version(class, 0);
    w.version(MATERIAL, 0);
    let surface = [
        f.static_friction,
        f.sliding_friction,
        f.rolling_friction,
        f.spinning_friction,
        f.restitution,
    ];
    write_floats(w, SURFACE, surface)?;
    match material {
        ContactMaterial::Nsc(m) => write_floats(
            w,
            NSC_FIELDS,
            [
                m.cohesion,
                m.dampingf,
                m.compliance,
                m.compliance_t,
                m.compliance_rolling,
                m.compliance_spinning,
            ],
        ),
        ContactMaterial::Smc(m) => write_floats(
            w,
            SMC_FIELDS,
            [
                m.young_modulus,
                m.poisson_ratio,
                m.constant_adhesion,
                m.adhesion_mult_dmt,
                m.adhesion_s_perko,
                m.kn,
                m.kt,
                m.gn,
                m.gt,
            ],
        ),
    }
}

/// `ArchiveIn` of ChContactMaterialSMC with `smc`, else of ChContactMaterialNSC.
pub(crate) fn read_material(r: &mut Reader, n: &Node, smc: bool) -> Option<ContactMaterial> {
    r.version(n, if smc { SMC } else { NSC }, 0)?;
    r.version(n, MATERIAL, 0)?;
    let [fixed, slide, roll, spin, restitution] = read_floats(n, SURFACE)?;
    let friction = SurfaceFriction {
        static_friction: fixed,
        sliding_friction: slide,
        rolling_friction: roll,
        spinning_friction: spin,
        restitution,
    };
    if smc {
        let [young, poisson, adhesion, dmt, perko, kn, kt, gn, gt] = read_floats(n, SMC_FIELDS)?;
        let m = ContactMaterialSmc {
            friction,
            young_modulus: young,
            poisson_ratio: poisson,
            constant_adhesion: adhesion,
            adhesion_mult_dmt: dmt,
            adhesion_s_perko: perko,
            kn,
            kt,
            gn,
            gt,
        };
        m.valid().then_some(ContactMaterial::Smc(m))
    } else {
        let [cohesion, dampingf, c, ct, rolling, spinning] = read_floats(n, NSC_FIELDS)?;
        let m = ContactMaterialNsc {
            friction,
            cohesion,
            dampingf,
            compliance: c,
            compliance_t: ct,
            compliance_rolling: rolling,
            compliance_spinning: spinning,
        };
        m.valid().then_some(ContactMaterial::Nsc(m))
    }
}

impl ContactMaterial {
    /// `ArchiveOut` of the material class, as `{"material": {...}}`. None for an invalid material.
    pub fn to_archive(&self) -> Option<String> {
        Writer::document("material", |w| write_material(w, self))
    }

    /// `ArchiveIn`: the NSC or SMC material of the class version that the text holds.
    pub fn from_archive(text: &str) -> Option<Self> {
        Reader::document(text, |r, n| {
            let smc = n.has(&format!("_version_{SMC}"));
            read_material(r, n, smc)
        })
    }
}

impl ContactMaterialData {
    /// `ChContactMaterialData::ArchiveOut`, as `{"data": {...}}`. None for a value that is not finite.
    pub fn to_archive(&self) -> Option<String> {
        Writer::document("data", |w| {
            w.version(DATA, 0);
            let values = [
                self.mu,
                self.cr,
                self.young,
                self.poisson,
                self.kn,
                self.gn,
                self.kt,
                self.gt,
            ];
            write_floats(w, DATA_FIELDS, values)
        })
    }

    /// `ChContactMaterialData::ArchiveIn`. The values are checked when a material is made of them.
    pub fn from_archive(text: &str) -> Option<Self> {
        Reader::document(text, |r, n| {
            r.version(n, DATA, 0)?;
            let [mu, cr, young, poisson, kn, gn, kt, gt] = read_floats(n, DATA_FIELDS)?;
            Some(Self {
                mu,
                cr,
                young,
                poisson,
                kn,
                gn,
                kt,
                gt,
            })
        })
    }
}

impl CompositeNsc {
    /// `ChContactMaterialCompositeNSC::ArchiveOut`, as `{"composite": {...}}`. None for a value that is negative or
    /// not finite.
    pub fn to_archive(&self) -> Option<String> {
        Writer::document("composite", |w| {
            w.version(COMPOSITE_NSC, 0);
            w.version(COMPOSITE, 0);
            let values = self.values();
            values.iter().all(|&v| v >= 0.).then_some(())?;
            let [a, b, c, d, e, f, g, h, i, j, k] = values;
            write_floats(w, SURFACE, [a, b, c, d, e])?;
            write_floats(w, NSC_FIELDS, [f, g, h, i, j, k])
        })
    }

    /// `ChContactMaterialCompositeNSC::ArchiveIn`. A negative value is refused, as by [CompositeNsc::new].
    pub fn from_archive(text: &str) -> Option<Self> {
        Reader::document(text, |r, n| {
            r.version(n, COMPOSITE_NSC, 0)?;
            r.version(n, COMPOSITE, 0)?;
            let [fixed, slide, roll, spin, restitution] = read_floats(n, SURFACE)?;
            let [cohesion, dampingf, c, ct, rolling, spinning] = read_floats(n, NSC_FIELDS)?;
            let composite = Self {
                static_friction: fixed,
                sliding_friction: slide,
                rolling_friction: roll,
                spinning_friction: spin,
                restitution,
                cohesion,
                dampingf,
                compliance: c,
                compliance_t: ct,
                compliance_rolling: rolling,
                compliance_spinning: spinning,
            };
            composite
                .values()
                .iter()
                .all(|&v| v >= 0.)
                .then_some(composite)
        })
    }
}

fn class_document(root: &str, class: &'static str) -> Option<String> {
    Writer::document(root, |w| {
        w.version(class, 0);
        Some(())
    })
}

impl CompositeSmc {
    /// `ChContactMaterialComposite::ArchiveOut`, which ChContactMaterialCompositeSMC does not override: the class version
    /// alone, without a coefficient. A composite is made anew from its two materials in each step.
    pub fn to_archive(&self) -> Option<String> {
        class_document("composite", COMPOSITE)
    }

    /// `ChContactMaterialComposite::ArchiveIn`: whether the text is that of [Self::to_archive]. The coefficients keep
    /// their values, as in C++.
    pub fn accepts_archive(&self, text: &str) -> bool {
        Reader::document(text, |r, n| r.version(n, COMPOSITE, 0)).is_some()
    }
}

/// `ChContactMaterialCompositionStrategy::ArchiveOut`: the class version alone, for a strategy has no data.
pub fn strategy_to_archive(_strategy: &dyn CompositionStrategy) -> Option<String> {
    class_document("strategy", STRATEGY)
}

/// `ChContactMaterialCompositionStrategy::ArchiveIn`: whether the text is that of [strategy_to_archive].
pub fn strategy_accepts_archive(_strategy: &dyn CompositionStrategy, text: &str) -> bool {
    Reader::document(text, |r, n| r.version(n, STRATEGY, 0)).is_some()
}

/// What `ChObj::ArchiveOut` writes of an item that has no [super::object::ObjectInfo] here: `m_name`, `m_tag` and
/// `ChTime` in s. The visual model and the cameras are empty.
#[derive(Clone, Debug, PartialEq)]
pub struct ItemRecord {
    /// At most [MAX_NAME] bytes without quotes, backslashes or control characters, which C++ writes without an escape.
    pub name: String,
    pub tag: i32,
    pub time: f64,
}

impl Default for ItemRecord {
    /// No name, tag -1 and time 0.
    fn default() -> Self {
        Self {
            name: String::new(),
            tag: -1,
            time: 0.,
        }
    }
}

impl ItemRecord {
    fn valid(&self) -> bool {
        self.name.len() <= MAX_NAME
            && !self
                .name
                .contains(|c: char| c == '"' || c == '\\' || c.is_control())
            && self.time.is_finite()
    }

    /// `ChPhysicsItem::ArchiveOut` with that of ChObj.
    pub(super) fn write(&self, w: &mut Writer) -> Option<()> {
        self.valid().then_some(())?;
        w.version(ITEM, 0);
        self.write_object(w)
    }

    /// `ChObj::ArchiveOut`.
    pub(super) fn write_object(&self, w: &mut Writer) -> Option<()> {
        self.valid().then_some(())?;
        w.version(OBJECT, 0);
        w.text("m_name", &self.name);
        w.raw("m_tag", self.tag);
        w.number("ChTime", self.time)?;
        w.null("visual_model");
        w.objects("cameras", [(); 0], |_, ()| Some(()))
    }

    /// `ChPhysicsItem::ArchiveIn` with that of ChObj. An item with a visual model or a camera is refused.
    pub(super) fn read(r: &mut Reader, n: &Node) -> Option<Self> {
        r.version(n, ITEM, 0)?;
        Self::read_object(r, n)
    }

    /// `ChObj::ArchiveIn`.
    pub(super) fn read_object(r: &mut Reader, n: &Node) -> Option<Self> {
        r.version(n, OBJECT, 0)?;
        let item = Self {
            name: n.text("m_name")?.to_owned(),
            tag: n.signed("m_tag")?,
            time: n.number("ChTime")?,
        };
        r.null(n, "visual_model")?;
        // The reader of an element refuses it.
        r.objects(n, "cameras", |_, _| None::<()>)?;
        item.valid().then_some(item)
    }

    /// `ChIndexedNodes::ArchiveOut` of a node cluster: the item alone; the nodes belong to the class derived from it.
    pub fn to_indexed_nodes_archive(&self) -> Option<String> {
        self.document("nodes", &[NODES])
    }

    /// `ChIndexedNodes::ArchiveIn`.
    pub fn from_indexed_nodes_archive(text: &str) -> Option<Self> {
        Self::from_document(text, &[NODES])
    }

    /// `ChIndexedParticles::ArchiveOut` of a particle cluster: the item alone; [super::ParticleCloud] adds its particles.
    pub fn to_indexed_particles_archive(&self) -> Option<String> {
        self.document("particles", &[PARTICLES])
    }

    /// `ChIndexedParticles::ArchiveIn`.
    pub fn from_indexed_particles_archive(text: &str) -> Option<Self> {
        Self::from_document(text, &[PARTICLES])
    }

    /// `ChPhysicsItem::ArchiveOut` of an item without a class of its own, as `{"item": {...}}`. [Self::default] is what
    /// `ChPhysicsItem()` writes, but for the name that C++ makes from its identifier.
    pub fn to_item_archive(&self) -> Option<String> {
        self.document("item", &[])
    }

    /// `ChPhysicsItem::ArchiveIn`.
    pub fn from_item_archive(text: &str) -> Option<Self> {
        Self::from_document(text, &[])
    }

    /// `ChProximityContainer::ArchiveOut`, as `{"proximities": {...}}`: a version number without the class, 1, and the
    /// item. C++ writes no proximity, for the next collision detection reports them.
    pub fn to_proximity_container_archive(&self) -> Option<String> {
        Writer::document("proximities", |w| {
            w.raw(PLAIN_VERSION, 1);
            self.write(w)
        })
    }

    /// `ChProximityContainer::ArchiveIn`. C++ reads the version number and does not look at it; another one is refused.
    pub fn from_proximity_container_archive(text: &str) -> Option<Self> {
        Reader::document(text, |r, n| {
            (n.signed(PLAIN_VERSION)? == 1).then_some(())?;
            Self::read(r, n)
        })
    }

    fn document(&self, root: &str, classes: &[&'static str]) -> Option<String> {
        Writer::document(root, |w| {
            classes.iter().for_each(|class| w.version(class, 0));
            self.write(w)
        })
    }

    fn from_document(text: &str, classes: &[&'static str]) -> Option<Self> {
        Reader::document(text, |r, n| {
            classes
                .iter()
                .try_for_each(|class| r.version(n, class, 0))?;
            Self::read(r, n)
        })
    }
}

impl ContactContainer {
    /// `SupportsCheckpoint`: true; the contacts are made anew from the state of the bodies.
    pub fn supports_checkpoint(&self) -> bool {
        true
    }

    /// `ArchiveOut` of ChContactContainerNSC or ChContactContainerSMC with that of ChContactContainer, as
    /// `{"container": {...}}`: the item and, for NSC, the minimum bounce speed of `system` (m/s,
    /// [super::Nsc::bounce_threshold]). C++ writes no contact, for the next collision detection makes them. None for
    /// another contact method of the system.
    pub fn to_archive(&self, system: &System, item: &ItemRecord) -> Option<String> {
        if system.contact_method() != Some(self.method()) {
            return None;
        }
        Writer::document("container", |w| {
            let nsc = system.nsc();
            w.version(
                if nsc.is_some() {
                    CONTAINER_NSC
                } else {
                    CONTAINER_SMC
                },
                0,
            );
            w.version(CONTAINER, 0);
            item.write(w)?;
            nsc.map_or(Some(()), |nsc| {
                w.number("min_bounce_speed", nsc.bounce_threshold)
            })
        })
    }

    /// `ArchiveIn`: set the minimum bounce speed of `system` for NSC and remove the contacts of the container. Returns the
    /// item, or None with the system and the container unchanged.
    pub fn restore_archive(&mut self, system: &mut System, text: &str) -> Option<ItemRecord> {
        if system.contact_method() != Some(self.method()) {
            return None;
        }
        let nsc = system.nsc();
        let (item, nsc) = Reader::document(text, |r, n| {
            let class = if nsc.is_some() {
                CONTAINER_NSC
            } else {
                CONTAINER_SMC
            };
            r.version(n, class, 0)?;
            r.version(n, CONTAINER, 0)?;
            let item = ItemRecord::read(r, n)?;
            let nsc = match nsc {
                Some(old) => Some(super::Nsc {
                    bounce_threshold: n.number("min_bounce_speed")?,
                    ..old
                }),
                None => None,
            };
            Some((item, nsc))
        })?;
        if nsc.is_some() && !system.set_nsc(nsc) {
            return None;
        }
        self.remove_all_contacts();
        Some(item)
    }
}

impl Feeder {
    /// `SupportsCheckpoint`: true; a feeder has a record in [System::checkpoint].
    pub fn supports_checkpoint(&self) -> bool {
        true
    }

    /// `ChFeeder::ArchiveOut`, as `{"feeder": {...}}`: the item, the vibration frame and the speeds (m/s and rad/s). C++
    /// writes no feeder object.
    pub fn to_archive(&self, item: &ItemRecord) -> Option<String> {
        Writer::document("feeder", |w| {
            w.version(FEEDER, 0);
            item.write(w)?;
            let (reference, v, s) = self.vibration();
            w.frame("reference", reference)?;
            for (key, value) in SCREW.into_iter().zip([v.x, v.y, v.z, s.x, s.y, s.z]) {
                w.number(key, value)?;
            }
            Some(())
        })
    }

    /// `ChFeeder::ArchiveIn`: take the vibration of the text and keep the feeder object. Returns the item, or None with the
    /// feeder unchanged.
    pub fn restore_archive(&mut self, text: &str) -> Option<ItemRecord> {
        Reader::document(text, |r, n| {
            r.version(n, FEEDER, 0)?;
            let item = ItemRecord::read(r, n)?;
            let reference = r.frame(n, "reference")?;
            let mut s = [0.; 6];
            for (key, value) in SCREW.into_iter().zip(&mut s) {
                *value = n.number(key)?;
            }
            Some((item, reference, s))
        })
        .and_then(|(item, reference, [a, b, c, d, e, f])| {
            use crate::math::Vec3;
            self.set_vibration(reference, Vec3::new(a, b, c), Vec3::new(d, e, f))
                .then_some(item)
        })
    }
}

impl System {
    /// [Feeder::restore_archive] of the feeder `id`.
    pub fn restore_feeder_archive(&mut self, id: usize, text: &str) -> Option<ItemRecord> {
        self.feeders.get_mut(id)?.restore_archive(text)
    }

    /// `ChLoadContainer::ArchiveOut` of the loads of the system, as `{"loads": {}}`: the compiled function is empty
    /// (ChLoadContainer.cpp:100-102). [System::checkpoint] holds the loads.
    pub fn loads_to_archive(&self) -> Option<String> {
        Writer::document("loads", |_| Some(()))
    }

    /// `ChLoadContainer::ArchiveIn`: whether the text is that of [Self::loads_to_archive]. The loads stay, as in C++.
    pub fn loads_accept_archive(&self, text: &str) -> bool {
        Reader::document(text, |_, _| Some(())).is_some()
    }
}
