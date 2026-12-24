//! Sequences shared by XYZ position and rotation commands. Child functions
//! are keyed by Chrono object ID, independently of their position in the sequence.
mod positions;
use super::{vector, Functions, Metadata, Object, Vec3, MAX_BYTES};
use crate::{
    functions::Sample,
    motion_profile::fillet3,
    rotation_law::{RotationAxis, RotationSample},
    sequence::{Segment, Sequence},
};
pub(super) use positions::repair_version;
use std::collections::BTreeMap;

mod splice;

#[derive(Clone, Copy, Debug)]
struct Fillet {
    width: f64,
    from: [f64; 2],
    to: [f64; 2],
}

impl Fillet {
    fn read(fx: &Object, saved: &mut BTreeMap<u32, Self>) -> Option<u32> {
        if let Some(id) = fx.id("_reference_ID") {
            return (fx.only_keys(&["_type", "_reference_ID"]) && saved.contains_key(&id))
                .then_some(id);
        }
        let id = fx.id("_object_ID")?;
        let width = fx.number("m_width")?;
        if width <= 0.
            || !fx.only_keys(&[
                "_type",
                "_object_ID",
                "_version_ChFunctionFillet3",
                "m_width",
                "m_val_start",
                "m_val_end",
                "m_der_start",
                "m_der_end",
            ])
        {
            return None;
        }
        saved.insert(
            id,
            Self {
                width,
                from: [fx.number("m_val_start")?, fx.number("m_der_start")?],
                to: [fx.number("m_val_end")?, fx.number("m_der_end")?],
            },
        );
        Some(id)
    }

    fn write(self, fx: &mut Object) -> Option<()> {
        fx.set_number("m_width", self.width)?;
        fx.set_number("m_val_start", self.from[0])?;
        fx.set_number("m_der_start", self.from[1])?;
        fx.set_number("m_val_end", self.to[0])?;
        fx.set_number("m_der_end", self.to[1])
    }
}

fn sampler<'a>(
    functions: &'a Functions,
    ids: &'a [u32],
    fillets: &'a BTreeMap<u32, Fillet>,
) -> impl Fn(usize, f64) -> Sample + 'a {
    let sample = functions.sequence_sampler(ids);
    move |i, t| match fillets.get(&ids[i]) {
        Some(f) => fillet3(t, f.width, f.from[0], f.to[0], f.from[1], f.to[1]),
        None => sample(i, t),
    }
}

// The sequence is defined either on the first rotation command or on
// the first XYZ command's X coordinate. Other uses are typed references.
fn definition(root: &Object) -> Option<(&Object, Vec<Vec3>)> {
    if root.only_keys(&["sequence"]) {
        let seq = root.object("sequence")?;
        return (!seq.contains("_object_ID") && !seq.contains("_type"))
            .then_some((seq, Vec::new()));
    }
    let commands = root.objects("commands")?;
    if !root.only_keys(&["commands", "positions"]) || commands.len() > 4096 {
        return None;
    }
    let angle = commands.first()?.object("fangle")?;
    let seq = if angle.contains("_object_ID") {
        angle
    } else {
        root.objects("positions")?.first()?.object("px")?
    };
    if seq.string("_type")? != "ChFunctionSequence" {
        return None;
    }
    let id = seq.id("_object_ID")?;
    let mut axes = Vec::with_capacity(commands.len());
    for (i, command) in commands.iter().enumerate() {
        command.id("_object_ID")?;
        let axis = command.object("axis")?;
        let angle = command.object("fangle")?;
        if command.string("_type")? != "ChFunctionRotationAxis"
            || !command.only_keys(&[
                "_type",
                "_object_ID",
                "_version_ChFunctionRotationAxis",
                "_version_N6chrono18ChFunctionRotationE",
                "fangle",
                "axis",
            ])
            || command.contains("_version_N6chrono18ChFunctionRotationE") != (i == 0)
            || !axis.only_keys(&["_version_N6chrono9ChVector3IdEE", "x", "y", "z"])
            || axis.contains("_version_N6chrono9ChVector3IdEE") != (i == 0)
            || angle.string("_type")? != "ChFunctionSequence"
            || (!std::ptr::eq(angle, seq) && angle.id("_reference_ID")? != id)
        {
            return None;
        }
        let v = vector(axis)?;
        if (v.norm() - 1.).abs() > 1e-10 {
            return None;
        }
        axes.push(v);
    }
    Some((seq, axes))
}

fn definition_mut(root: &mut Object) -> Option<&mut Object> {
    if root.contains("sequence") {
        root.object_mut("sequence")
    } else if root
        .objects("commands")?
        .first()?
        .object("fangle")?
        .contains("_reference_ID")
    {
        root.objects_mut("positions")?.first_mut()?.object_mut("px")
    } else {
        root.objects_mut("commands")?
            .first_mut()?
            .object_mut("fangle")
    }
}

/// A nonempty `{"sequence": ...}` ChArchiveJSON document with scalar
/// profiles, nested operators or automatic cubic fillet segments.
/// Alternatively, `{"commands": [...]}` can contain up to 4096 distinct
/// ChFunctionRotationAxis objects sharing the same sequence by reference.
/// Optional `positions` contains up to 4096 ChFunctionPositionXYZFunctions
/// records referring to the sequence, its child laws or additional scalar laws.
/// Fillets are supported as direct sequence children, including aliases.
/// Their saved width and endpoints are used until setup refits the joins.
/// Operator graphs have at most
/// 32 levels and 65,536 cached (function, argument) values per call.
/// Stored C0/C1/C2 corrections survive a round trip,
/// including between [Self::set_ramp_slope] and [Self::setup].
#[derive(Clone, Debug)]
pub struct SequenceArchive {
    root: Object,
    sequence: Sequence,
    declared_start: f64,
    axes: Vec<Vec3>,
    positions: positions::Positions,
    times: Vec<f64>,
    ids: Vec<u32>,
    functions: Functions,
    fillets: BTreeMap<u32, Fillet>,
}

impl SequenceArchive {
    /// Restore a sequence or command archive of at most 4 MiB.
    pub fn from_json(text: &str) -> Option<Self> {
        if text.len() > MAX_BYTES {
            return None;
        }
        let mut root = Object::parse_archive(text)?;
        positions::repair_version(&mut root)?;
        Metadata::checked(&root)?;
        Self::read(root, false)
    }

    fn read(mut root: Object, setup: bool) -> Option<Self> {
        let (seq, axes) = definition(&root)?;
        let declared_start = seq.number("m_start")?;
        // RemoveFunct(0) drops the first node without running Setup. The
        // remaining nodes retain their stored start times until the next fit.
        let start = if setup {
            declared_start
        } else {
            seq.objects("m_functions")?.first()?.number("t_start")?
        };
        if start < declared_start {
            return None;
        }
        let mut time = start;
        let mut times = vec![start];
        let clamped = seq.boolean("m_clamped")?;
        if !seq.only_keys(&[
            "_type",
            "_object_ID",
            "_version_ChFunctionSequence",
            "_version_N6chrono10ChFunctionE",
            "m_start",
            "m_clamped",
            "m_functions",
        ]) || seq.id("_version_ChFunctionSequence")? != 0
            || seq.id("_version_N6chrono10ChFunctionE")? != 0
        {
            return None;
        }
        let mut functions = Functions::default();
        let mut ids = Vec::new();
        let mut fillets = BTreeMap::new();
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
                || (!setup && node.number("t_start")? != time)
            {
                return None;
            }
            let fx = node.object("fx")?;
            let fillet = fx.string("_type")? == "ChFunctionFillet3";
            ids.push(if fillet {
                Fillet::read(fx, &mut fillets)?
            } else {
                functions.read(fx)?
            });
            let segment = Segment {
                duration: node.number("duration")?,
                weight: node.number("weight")?,
                c0: node.boolean("y_cont")?,
                c1: node.boolean("ydt_cont")?,
                c2: node.boolean("ydtdt_cont")?,
                fillet: setup && fillet,
            };
            time += segment.duration;
            times.push(time);
            if !setup && node.number("t_end")? != time {
                return None;
            }
            segments.push(segment);
            offsets.push([
                node.number("Iy")?,
                node.number("Iydt")?,
                node.number("Iydtdt")?,
            ]);
        }
        let positions = positions::Positions::read(&root, seq, &mut functions, &mut fillets)?;
        let sequence = if setup {
            let sample = functions.sequence_sampler(&ids);
            let mut sequence =
                Sequence::prepare(start, clamped, &segments, &sample, None, |i, from| {
                    // Setup updates the start before asking the next function for
                    // its raw start. Adjacent segments can alias the same cubic.
                    let to = match ids.get(i + 1) {
                        None => [0.; 2],
                        Some(next) if *next == ids[i] => [from[0], 0.],
                        Some(next) => match fillets.get(next) {
                            Some(f) => [f.from[0], 0.],
                            None => {
                                let [y, v, ..] = sample(i + 1, 0.);
                                [y, v]
                            }
                        },
                    };
                    fillets.insert(
                        ids[i],
                        Fillet {
                            width: segments[i].duration,
                            from,
                            to,
                        },
                    );
                    Some(to)
                })?;
            let nodes = definition_mut(&mut root)?.objects_mut("m_functions")?;
            for (i, node) in nodes.iter_mut().enumerate() {
                let [y, v, a] = sequence.offsets(i)?;
                node.set_number("t_start", times[i])?;
                node.set_number("t_end", times[i + 1])?;
                node.set_number("Iy", y)?;
                node.set_number("Iydt", v)?;
                node.set_number("Iydtdt", a)?;
                if let Some(f) = fillets.get(&ids[i]) {
                    let fx = node.object_mut("fx")?;
                    if fx.contains("_object_ID") {
                        f.write(fx)?;
                    }
                }
            }
            // Later occurrences can overwrite a shared fillet. Bind every
            // occurrence to its final definition, retaining each offset.
            sequence.use_archived_fillets();
            sequence
        } else {
            Sequence::prepare(
                start,
                clamped,
                &segments,
                sampler(&functions, &ids, &fillets),
                Some(&offsets),
                |_, _| None,
            )?
        };
        let archive = Self {
            root,
            sequence,
            declared_start,
            axes,
            positions,
            times,
            ids,
            functions,
            fillets,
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

    /// Editable definitions in ascending object ID order, including
    /// ramps that occur only as operands inside a nested operator.
    pub fn ramp_ids(&self) -> impl Iterator<Item = u32> + '_ {
        self.functions.ramp_ids()
    }

    /// Declared start argument. After a front removal this may be earlier
    /// than the first remaining node until Setup runs again.
    pub fn start(&self) -> f64 {
        self.declared_start
    }
    pub fn end(&self) -> f64 {
        self.sequence.end()
    }
    pub fn weight(&self, x: f64) -> Option<f64> {
        self.sequence.weight(x)
    }
    pub fn sample(&self, x: f64) -> Option<Sample> {
        self.sequence
            .sample(x, sampler(&self.functions, &self.ids, &self.fillets))
    }

    /// Edit the ramp definition and all references immediately, retaining the
    /// cached continuity corrections exactly as ChFunctionRamp::SetAngularCoeff.
    /// Invalid IDs, non-ramps and nonfinite edits leave the sequence unchanged.
    pub fn set_ramp_slope(&mut self, id: u32, slope: f64) -> bool {
        if !slope.is_finite() {
            return false;
        }
        // Walk serialized definitions only. References have no child
        // fields, so aliases never multiply the work or get expanded.
        fn edit(fx: &mut Object, id: u32, slope: f64) -> bool {
            if fx.id("_object_ID") == Some(id) {
                return fx.set_number("m_ang_coeff", slope).is_some();
            }
            ["m_first_fun", "m_second_fun"].into_iter().any(|key| {
                fx.object_mut(key)
                    .is_some_and(|child| edit(child, id, slope))
            })
        }
        let mut root = self.root.clone();
        let edited = definition_mut(&mut root)
            .and_then(|seq| seq.objects_mut("m_functions"))
            .is_some_and(|nodes| {
                nodes
                    .iter_mut()
                    .any(|node| node.object_mut("fx").is_some_and(|fx| edit(fx, id, slope)))
            });
        if !edited && !positions::edit(&mut root, |fx| edit(fx, id, slope)) {
            return false;
        }
        self.replace(root, false)
    }

    /// Active first segment start followed by the end of each segment.
    pub fn event_times(&self) -> &[f64] {
        &self.times
    }

    /// Unit axes in command order. Empty for standalone sequences.
    pub fn axes(&self) -> &[Vec3] {
        &self.axes
    }

    // Motion commands need only the first two derivatives, even when
    // the forward stencil for the third would cross a singularity.
    fn motion(&self, time: f64) -> Option<Sample> {
        self.sequence
            .motion(time, sampler(&self.functions, &self.ids, &self.fillets))
    }

    /// Evaluate the shared angle once and apply it to each rotation command.
    pub fn rotations(&self, t: f64) -> Option<Vec<RotationSample>> {
        let angle = self.motion(t)?;
        self.axes
            .iter()
            .map(|&axis| RotationAxis::new(axis, |_| angle)?.evaluate(t))
            .collect()
    }

    /// Set the zero-based segment duration and run Setup as one atomic edit.
    pub fn set_duration(&mut self, index: usize, duration: f64) -> bool {
        if index >= self.ids.len() || !duration.is_finite() || duration <= 0. {
            return false;
        }
        let mut root = self.root.clone();
        let changed = definition_mut(&mut root)
            .and_then(|seq| seq.objects_mut("m_functions"))
            .and_then(|nodes| nodes.get_mut(index))
            .and_then(|node| node.set_number("duration", duration));
        changed.is_some() && self.replace(root, true)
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
