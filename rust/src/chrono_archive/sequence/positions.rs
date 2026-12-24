//! XYZ commands in archives that also contain rotation axes.
use super::{sampler, Fillet, Functions, Object, SequenceArchive};
use crate::position_law::PositionSample;
use std::collections::BTreeMap;

const CLASS: &str = "ChFunctionPositionXYZFunctions";
const VERSION: &str = "_version_ChFunctionPositionXYZFunctions";
const BASE: &str = "_version_N6chrono18ChFunctionPositionE";
const COMPONENTS: [&str; 3] = ["px", "py", "pz"];

// ChFunctionPositionXYZFunctions::ArchiveOut writes the base class version
// twice, which ChArchiveOutJSON clusters into one entry. ArchiveIn reads
// both *different* class tags. Supply only the missing concrete version.
pub(in crate::chrono_archive) fn repair_version(root: &mut Object) -> Option<()> {
    if root.contains("positions") {
        let first = root.objects_mut("positions")?.first_mut()?;
        if first.string("_type")? != CLASS || first.id(BASE)? != 0 {
            return None;
        }
        first.ensure_archive_version(VERSION)?;
    }
    Some(())
}

#[derive(Clone, Debug, Default)]
pub(super) struct Positions {
    sequence_id: u32,
    ids: Vec<[u32; 3]>,
}

impl Positions {
    pub(super) fn read(
        root: &Object,
        sequence: &Object,
        functions: &mut Functions,
        fillets: &mut BTreeMap<u32, Fillet>,
    ) -> Option<Self> {
        if !root.contains("positions") {
            return Some(Self::default());
        }
        let commands = root.objects("positions")?;
        if !(1..=4096).contains(&commands.len()) {
            return None;
        }
        let sequence_id = sequence.id("_object_ID")?;
        let mut definitions = BTreeMap::new();
        let mut ids = Vec::with_capacity(commands.len());
        for (i, command) in commands.iter().enumerate() {
            if command.string("_type")? != CLASS {
                return None;
            }
            if let Some(id) = command.id("_reference_ID") {
                // Metadata validation has already required an exact typed
                // reference. C++ can resolve only earlier definitions.
                ids.push(*definitions.get(&id)?);
                continue;
            }
            if !command.only_keys(&["_type", "_object_ID", VERSION, BASE, "px", "py", "pz"])
                || command.contains(BASE) != (i == 0)
                || command.contains(VERSION) != (i == 0)
            {
                return None;
            }
            let mut triple = [0; 3];
            for (j, name) in COMPONENTS.into_iter().enumerate() {
                let law = command.object(name)?;
                triple[j] = match law.string("_type")? {
                    "ChFunctionSequence"
                        if std::ptr::eq(law, sequence)
                            || law.id("_reference_ID")? == sequence_id =>
                    {
                        sequence_id
                    }
                    "ChFunctionFillet3" => Fillet::read(law, fillets)?,
                    _ => functions.read(law)?,
                };
            }
            definitions.insert(command.id("_object_ID")?, triple);
            ids.push(triple);
        }
        Some(Self { sequence_id, ids })
    }
}

// Position-only ramps also appear in ramp_ids(). The shared sequence's
// children are visited by the main sequence editor, never by reference.
pub(super) fn edit(root: &mut Object, mut update: impl FnMut(&mut Object) -> bool) -> bool {
    root.objects_mut("positions").is_some_and(|commands| {
        commands.iter_mut().any(|command| {
            COMPONENTS
                .into_iter()
                .any(|key| command.object_mut(key).is_some_and(&mut update))
        })
    })
}

impl SequenceArchive {
    /// Scalar function IDs for each XYZ command. Repeated IDs denote aliases.
    pub fn position_ids(&self) -> &[[u32; 3]] {
        &self.positions.ids
    }

    /// Evaluate position, velocity and acceleration in the command frame.
    /// A sequence evaluates segments at local times. Direct references to
    /// those same scalar nodes evaluate at the caller's absolute time.
    pub fn positions(&self, time: f64) -> Option<Vec<PositionSample>> {
        if !time.is_finite() {
            return None;
        }
        let triples = self.position_ids();
        let sample = sampler(&self.functions, triples.as_flattened(), &self.fillets);
        let mut values = BTreeMap::new();
        let mut result = Vec::with_capacity(triples.len());
        for (i, ids) in triples.iter().enumerate() {
            let mut xyz = [[0.; 4]; 3];
            for (j, &id) in ids.iter().enumerate() {
                xyz[j] = *values.entry(id).or_insert_with(|| {
                    if id == self.positions.sequence_id {
                        self.motion(time).unwrap_or([f64::NAN; 4])
                    } else {
                        sample(i * 3 + j, time)
                    }
                });
            }
            result.push(PositionSample::xyz(xyz[0], xyz[1], xyz[2])?);
        }
        Some(result)
    }
}
