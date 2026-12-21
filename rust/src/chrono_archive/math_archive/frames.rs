// Copyright (c) 2014 projectchrono.org. BSD license, see LICENSE.
//! Clustered versions and shared ownership for vectors of `ChFrameMoving<double>`.
use super::{coordinates, derivative, pose, MathValue, Object, FRAME, MAX_BYTES, MOVING};
use crate::{quaternion_rate::QuaternionRate, vehicle_json::archive_string};
use std::collections::{BTreeMap, BTreeSet};

/// A named vector of nullable frame references. Each index refers to the
/// archive-wide frame table. Distinct frames may have identical components.
#[derive(Debug, Clone, PartialEq)]
pub struct FrameGroup {
    pub name: String,
    pub slots: Vec<Option<usize>>,
}

/// Ordered roots of a ChArchiveJSON document. Editing a component in
/// `frames` changes every slot referring to that table entry.
#[derive(Debug, Clone, PartialEq)]
pub struct FrameArchive {
    pub frames: Vec<MathValue>,
    pub groups: Vec<FrameGroup>,
}

fn names_valid<'a>(names: impl Iterator<Item = &'a str>) -> bool {
    let mut seen = BTreeSet::new();
    for name in names {
        if name.is_empty()
            || name.len() > 1024
            || name.contains('\0')
            || !seen.insert(name)
            || seen.len() > 256
        {
            return false;
        }
    }
    !seen.is_empty()
}

fn parse_frame(o: &Object, first: bool) -> Option<MathValue> {
    let coords = o.object("m_csys")?;
    let (position, q) = if first {
        if !o.only_keys(&[
            "_object_ID",
            MOVING,
            FRAME,
            "m_csys",
            "m_csys_dt",
            "m_csys_dtdt",
        ]) || o.id(MOVING)? != 0
            || o.id(FRAME)? != 0
        {
            return None;
        }
        pose(coords)?
    } else {
        o.only_keys(&["_object_ID", "m_csys", "m_csys_dt", "m_csys_dtdt"])
            .then_some(())?;
        derivative(coords)?
    };
    let (velocity, dt) = derivative(o.object("m_csys_dt")?)?;
    let (acceleration, dt2) = derivative(o.object("m_csys_dtdt")?)?;
    Some(MathValue::MovingFrame {
        position,
        velocity,
        acceleration,
        rotation: QuaternionRate::from_derivatives(q, dt, dt2)?,
    })
}

impl FrameArchive {
    /// Read named arrays in the caller's Chrono extraction order. A nonzero
    /// reference must resolve to a previous definition in this document.
    pub fn parse(text: &str, names: &[&str]) -> Option<Self> {
        if text.len() > MAX_BYTES || !names_valid(names.iter().copied()) {
            return None;
        }
        let root = Object::parse_archive(text)?;
        (root.keys().count() == names.len()).then_some(())?;
        let mut frames = vec![];
        let mut groups = vec![];
        let mut ids = BTreeMap::new();
        let mut count = 0;
        for &name in names {
            let items = root.objects(name)?;
            count += items.len();
            (count <= 65536).then_some(())?;
            let mut slots = Vec::with_capacity(items.len());
            for item in items {
                if item.contains("_reference_ID") {
                    item.only_keys(&["_reference_ID"]).then_some(())?;
                    slots.push(match item.id("_reference_ID")? {
                        0 => None,
                        id => Some(*ids.get(&id)?),
                    });
                } else {
                    let id = item.id("_object_ID")?;
                    if id == 0 || ids.insert(id, frames.len()).is_some() {
                        return None;
                    }
                    slots.push(Some(frames.len()));
                    frames.push(parse_frame(item, frames.is_empty())?);
                }
            }
            groups.push(FrameGroup {
                name: name.into(),
                slots,
            });
        }
        Some(Self { frames, groups })
    }

    /// Renumber objects by first use, starting at Chrono's 1000000001.
    /// Reject unreferenced entries, invalid motions and missing indices.
    pub fn to_json(&self) -> Option<String> {
        if self.frames.len() > 65536 || !names_valid(self.groups.iter().map(|g| g.name.as_str())) {
            return None;
        }
        let mut ids = vec![0; self.frames.len()];
        let mut defined = 0;
        let mut out = String::from("{");
        let mut count = 0usize;
        for (i, group) in self.groups.iter().enumerate() {
            count = count.checked_add(group.slots.len())?;
            (count <= 65536).then_some(())?;
            if i > 0 {
                out.push(',');
            }
            archive_string(&mut out, &group.name)?;
            out.push_str(":[");
            for (j, slot) in group.slots.iter().enumerate() {
                if j > 0 {
                    out.push(',');
                }
                let mut o = Object::archive_record([]);
                if let Some(index) = *slot {
                    let id = ids.get_mut(index)?;
                    if *id == 0 {
                        let first = defined == 0;
                        defined += 1;
                        *id = 1_000_000_000 + defined as u32;
                        o.insert_integer("_object_ID", *id);
                        if first {
                            o.ensure_archive_version(MOVING)?;
                            o.ensure_archive_version(FRAME)?;
                        }
                        let value = self.frames[index];
                        value.valid().then_some(())?;
                        let MathValue::MovingFrame {
                            position,
                            velocity,
                            acceleration,
                            rotation,
                        } = value
                        else {
                            return None;
                        };
                        o.insert_object(
                            "m_csys",
                            coordinates(position, rotation.rotation(), first)?,
                        );
                        o.insert_object("m_csys_dt", coordinates(velocity, rotation.dt(), false)?);
                        o.insert_object(
                            "m_csys_dtdt",
                            coordinates(acceleration, rotation.dt2(), false)?,
                        );
                    } else {
                        o.insert_integer("_reference_ID", *id);
                    }
                } else {
                    o.insert_integer("_reference_ID", 0);
                }
                out.push_str(&o.to_archive()?);
                (out.len() <= MAX_BYTES).then_some(())?;
            }
            out.push(']');
        }
        out.push('}');
        (out.len() <= MAX_BYTES && defined == self.frames.len()).then_some(out)
    }
}
