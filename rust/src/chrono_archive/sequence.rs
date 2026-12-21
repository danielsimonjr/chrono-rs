//! Standalone ChFunctionSequence archives. Shared child functions are keyed
//! by Chrono object ID, independently of their position in the sequence.
use super::{Functions, Metadata, Object, MAX_BYTES};
use crate::{
    functions::Sample,
    sequence::{Segment, Sequence},
};

/// A nonempty `{"sequence": ...}` ChArchiveJSON document with constant,
/// ramp or sine segments. Stored C0/C1/C2 corrections survive a round trip,
/// including between [Self::set_ramp_slope] and [Self::setup].
#[derive(Clone, Debug)]
pub struct SequenceArchive {
    root: Object,
    sequence: Sequence,
    ids: Vec<u32>,
    functions: Functions,
}

impl SequenceArchive {
    /// Restore a standalone sequence of at most 4 MiB.
    pub fn from_json(text: &str) -> Option<Self> {
        if text.len() > MAX_BYTES {
            return None;
        }
        let root = Object::parse_archive(text)?;
        Metadata::default().visit(&root)?;
        Self::read(root, false)
    }

    fn read(mut root: Object, setup: bool) -> Option<Self> {
        let seq = root.object("sequence")?;
        let mut time = seq.number("m_start")?;
        let start = time;
        let clamped = seq.boolean("m_clamped")?;
        if !root.only_keys(&["sequence"])
            || !seq.only_keys(&[
                "_version_ChFunctionSequence",
                "_version_N6chrono10ChFunctionE",
                "m_start",
                "m_clamped",
                "m_functions",
            ])
            || seq.id("_version_ChFunctionSequence")? != 0
            || seq.id("_version_N6chrono10ChFunctionE")? != 0
        {
            return None;
        }
        let mut functions = Functions::default();
        let mut ids = Vec::new();
        let mut segments = Vec::new();
        let mut offsets = Vec::new();
        for node in seq.objects("m_functions")? {
            if !node.only_keys(&[
                "_version_N6chrono10ChFseqNodeE",
                "fx",
                "duration",
                "weight",
                "t_start",
                "t_end",
                "Iy",
                "Iydt",
                "Iydtdt",
                "y_cont",
                "ydt_cont",
                "ydtdt_cont",
            ]) || node.contains("_version_N6chrono10ChFseqNodeE") != ids.is_empty()
                || node.number("t_start")? != time
            {
                return None;
            }
            let fx = node.object("fx")?;
            if !matches!(
                fx.string("_type")?,
                "ChFunctionConst" | "ChFunctionRamp" | "ChFunctionSine"
            ) {
                return None;
            }
            ids.push(functions.read(fx)?);
            let segment = Segment {
                duration: node.number("duration")?,
                weight: node.number("weight")?,
                c0: node.boolean("y_cont")?,
                c1: node.boolean("ydt_cont")?,
                c2: node.boolean("ydtdt_cont")?,
                fillet: false,
            };
            time += segment.duration;
            if node.number("t_end")? != time {
                return None;
            }
            segments.push(segment);
            offsets.push([
                node.number("Iy")?,
                node.number("Iydt")?,
                node.number("Iydtdt")?,
            ]);
        }
        let sequence = Sequence::prepare(
            start,
            clamped,
            &segments,
            |i, t| functions.sample(ids[i], t).unwrap_or([f64::NAN; 4]),
            (!setup).then_some(&offsets),
        )?;
        if setup {
            let nodes = root.object_mut("sequence")?.objects_mut("m_functions")?;
            for (i, node) in nodes.iter_mut().enumerate() {
                let [y, v, a] = sequence.offsets(i)?;
                node.set_number("Iy", y)?;
                node.set_number("Iydt", v)?;
                node.set_number("Iydtdt", a)?;
            }
        }
        let archive = Self {
            root,
            sequence,
            ids,
            functions,
        };
        archive.to_json()?;
        Some(archive)
    }

    /// Serialize without implicitly running Setup or expanding references.
    pub fn to_json(&self) -> Option<String> {
        self.root
            .to_archive()
            .filter(|text| text.len() <= MAX_BYTES)
    }

    /// One ID per segment in insertion order. Aliases repeat the same ID.
    pub fn function_ids(&self) -> &[u32] {
        &self.ids
    }

    pub fn start(&self) -> f64 {
        self.sequence.start()
    }
    pub fn end(&self) -> f64 {
        self.sequence.end()
    }
    pub fn weight(&self, x: f64) -> Option<f64> {
        self.sequence.weight(x)
    }
    pub fn sample(&self, x: f64) -> Option<Sample> {
        self.sequence.sample(x, |i, t| {
            self.functions
                .sample(self.ids[i], t)
                .unwrap_or([f64::NAN; 4])
        })
    }

    /// Edit the ramp definition and all references immediately, retaining the
    /// cached continuity corrections exactly as ChFunctionRamp::SetAngularCoeff.
    /// Invalid IDs, non-ramps and nonfinite edits leave the sequence unchanged.
    pub fn set_ramp_slope(&mut self, id: u32, slope: f64) -> bool {
        if !slope.is_finite() {
            return false;
        }
        let mut root = self.root.clone();
        let node = root
            .object_mut("sequence")
            .and_then(|seq| seq.objects_mut("m_functions"))
            .and_then(|nodes| {
                nodes
                    .iter_mut()
                    .filter_map(|n| n.object_mut("fx"))
                    .find(|fx| fx.id("_object_ID") == Some(id))
            });
        if node
            .and_then(|fx| fx.set_number("m_ang_coeff", slope))
            .is_none()
        {
            return false;
        }
        self.replace(root, false)
    }

    /// Refresh all segment corrections using current child functions.
    /// A failed refresh leaves the previous corrections intact.
    pub fn setup(&mut self) -> bool {
        self.replace(self.root.clone(), true)
    }

    fn replace(&mut self, root: Object, setup: bool) -> bool {
        let Some(updated) = Self::read(root, setup) else {
            return false;
        };
        *self = updated;
        true
    }
}
