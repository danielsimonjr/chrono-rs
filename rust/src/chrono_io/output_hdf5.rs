// Copyright (c) 2025 projectchrono.org. BSD license, see LICENSE.
//! `ChOutputHDF5`: the HDF5 database of `ChOutput`, written with
//! [crate::hdf5::write::Writer] in the layout libhdf5 writes for the C++ class.
//!
//! `FRAMES`: `/Frames/Frame_<frame, 6 digits>` groups with a `Timestamp` attribute
//! and one data set of records per component kind (`{ int id; double ... }` as the
//! structs of ChOutputHDF5.cpp), one `FEA Mesh <name>` data set per mesh and a
//! `Channels` group of scalars with a `units` attribute. `SERIES`: `/Time/time` and
//! one group per component with `(N)` or `(N, 3)` data sets, written by
//! [OutputHdf5::finish] as the C++ destructor writes them.
//!
//! Both writers keep all records in input order and zero any padding. For older
//! C++ files [OutputHdf5::compiled_quirks] reproduces the overwrite of the first
//! set by later sets, refusing shorter sets that would have been read past their end.
//!
//! A `FRAMES` write is refused with [OutputError::Size] when the file would pass
//! [MAX_BYTES], counted as [GROUP_BYTES] per group, [OBJECT_BYTES] per data set and
//! attribute,
//! [MEMBER_BYTES] per member of a record type, and the record and name bytes, on top
//! of the size of the empty file; that count is not below the size of the finished
//! file.
use super::output::{check_size, Channel, Components, OutputError, OutputMode, Series};
use crate::hdf5::write::{check_name, Writer};
use crate::hdf5::Error;

/// Largest `FRAMES` file, in bytes, as counted by [OBJECT_BYTES].
pub const MAX_BYTES: usize = 16 * 1024 * 1024;
/// Bytes counted for each group of a `FRAMES` write: object header, local heap,
/// B-tree node and the symbol table entry in its parent.
pub const GROUP_BYTES: usize = 1024;
/// Bytes counted for each data set and attribute of a `FRAMES` write: object header
/// or attribute message and the symbol table entry.
pub const OBJECT_BYTES: usize = 256;
/// Bytes counted for each member of a record type: name, offset, dimensions and the
/// member's `f64` or `i32` type, written in the data set header.
pub const MEMBER_BYTES: usize = 80;

/// An HDF5 output database. [OutputHdf5::finish] returns the file bytes.
#[derive(Clone, Debug, PartialEq)]
pub struct OutputHdf5 {
    mode: OutputMode,
    writer: Writer,
    series: Series,
    quirks: bool,
    /// Bytes counted for the empty file and the `FRAMES` written so far.
    used: usize,
}

const BODY: [&str; 8] = ["id", "x", "y", "z", "e0", "e1", "e2", "e3"];
const REACTION: [&str; 7] = ["id", "Fx", "Fy", "Fz", "Tx", "Ty", "Tz"];
const MARKER: [&str; 10] = ["id", "x", "y", "z", "xd", "yd", "zd", "xdd", "ydd", "zdd"];
const SHAFT: [&str; 5] = ["id", "x", "xd", "xdd", "torque"];
const COUPLE: [&str; 6] = ["id", "x", "xd", "xdd", "torque1", "torque2"];
const FORCE: [&str; 4] = ["id", "x", "xd", "force"];
const TORQUE: [&str; 4] = ["id", "x", "xd", "torque"];
const NODE: [&str; 17] = [
    "id", "x", "y", "z", "xd", "yd", "zd", "e0", "e1", "e2", "e3", "wx", "wy", "wz", "Dx", "Dy",
    "Dz",
];

type Rows = Vec<(i32, Vec<f64>)>;

fn valid_name(name: &str) -> bool {
    !name.is_empty() && name != "." && !name.contains(['/', '\0'])
}

impl OutputHdf5 {
    /// The C++ constructor: `/Frames`, or the eight `SERIES` groups.
    pub fn new(mode: OutputMode) -> Self {
        let mut writer = Writer::new();
        let groups: &[&str] = match mode {
            OutputMode::Frames => &["Frames"],
            OutputMode::Series => &[
                "Time",
                "Bodies",
                "Shafts",
                "Joints",
                "TSDAs",
                "RSDAs",
                "FEA_Nodes",
                "Channels",
            ],
        };
        for g in groups {
            let _ = writer.create_group(g);
        }
        // The count starts at the bytes of the file with its top groups.
        let used = writer.finish().len();
        Self {
            mode,
            writer,
            series: Series::default(),
            quirks: false,
            used,
        }
    }

    /// Reuse a frame's data set for later component sets as the legacy C++ writer did.
    pub fn compiled_quirks(mut self, on: bool) -> Self {
        self.quirks = on;
        self
    }

    pub fn mode(&self) -> OutputMode {
        self.mode
    }

    /// `ChOutput::Write` for several component sets and channels.
    pub fn write(
        &mut self,
        frame: i32,
        time: f64,
        sets: &[&Components],
        channels: &[Channel],
    ) -> Result<(), OutputError> {
        check_size(sets, channels)?;
        // A SERIES path is created once, at finish. Reject ambiguous names
        // before any samples are buffered. Later calls must match this schema.
        if self.mode == OutputMode::Frames || self.series.time.is_empty() {
            let mut meshes = std::collections::BTreeMap::new();
            let mut nodes = std::collections::BTreeSet::new();
            for m in sets.iter().flat_map(|set| &set.mesh_nodes) {
                if !valid_name(&m.mesh)
                    || meshes
                        .insert(&m.mesh, m.mesh_id)
                        .is_some_and(|id| id != m.mesh_id)
                    || (self.mode == OutputMode::Series
                        && m.nodes.iter().any(|n| !nodes.insert((&m.mesh, n.id))))
                {
                    return Err(OutputError::Components);
                }
            }
        }
        if self.mode == OutputMode::Series {
            if self.series.time.is_empty() {
                fn unique<'a>(mut names: impl Iterator<Item = &'a str>) -> bool {
                    let mut seen = std::collections::BTreeSet::new();
                    names.all(|s| valid_name(s) && seen.insert(s))
                }
                macro_rules! validate_names {
                    ($($kind:ident),+) => {
                        $(if !unique(sets.iter().flat_map(|set| set.$kind.iter().map(|v| v.name.as_str()))) {
                            return Err(OutputError::Components);
                        })+
                    };
                }
                validate_names!(bodies, shafts, joints, tsdas, rsdas);
                if !unique(channels.iter().map(|c| c.name.as_str())) {
                    return Err(OutputError::Channels);
                }
            }
            return self.series.record(time, sets, channels);
        }
        let group = format!("Frames/Frame_{frame:06}");
        if self.writer.exists(&group) {
            return Err(Error::Format("link name already exists").into());
        }
        let mut sets_of: Vec<(String, &'static [&'static str], Vec<Rows>)> = Vec::new();
        let mut add = |name: String, names: &'static [&'static str], rows: Rows| {
            if rows.is_empty() {
                return;
            }
            match sets_of.iter_mut().find(|(n, ..)| *n == name) {
                Some((.., list)) => list.push(rows),
                None => sets_of.push((name, names, vec![rows])),
            }
        };
        for c in sets {
            add(
                "Bodies".into(),
                &BODY,
                c.bodies
                    .iter()
                    .map(|b| {
                        let (p, q) = (b.com.pos, b.com.rot);
                        (b.id, vec![p.x, p.y, p.z, q.w, q.x, q.y, q.z])
                    })
                    .collect(),
            );
        }
        for c in sets {
            add(
                "Markers".into(),
                &MARKER,
                c.markers
                    .iter()
                    .map(|m| {
                        let (p, v, a) = (m.pos, m.vel, m.acc);
                        (m.id, vec![p.x, p.y, p.z, v.x, v.y, v.z, a.x, a.y, a.z])
                    })
                    .collect(),
            );
        }
        for c in sets {
            add(
                "Shafts".into(),
                &SHAFT,
                c.shafts
                    .iter()
                    .map(|s| (s.id, vec![s.pos, s.vel, s.acc, s.load]))
                    .collect(),
            );
        }
        for c in sets {
            add(
                "Joints".into(),
                &REACTION,
                c.joints
                    .iter()
                    .map(|j| {
                        let (f, t) = (j.force2, j.torque2);
                        (j.id, vec![f.x, f.y, f.z, t.x, t.y, t.z])
                    })
                    .collect(),
            );
        }
        for c in sets {
            add(
                "Couples".into(),
                &COUPLE,
                c.couples
                    .iter()
                    .map(|x| (x.id, vec![x.pos, x.vel, x.acc, x.reaction1, x.reaction2]))
                    .collect(),
            );
        }
        for c in sets {
            add(
                "Body-body Loads".into(),
                &REACTION,
                c.bushings
                    .iter()
                    .map(|b| {
                        let (f, t) = (b.force, b.torque);
                        (b.id, vec![f.x, f.y, f.z, t.x, t.y, t.z])
                    })
                    .collect(),
            );
        }
        for c in sets {
            add(
                "Lin Springs".into(),
                &FORCE,
                c.tsdas
                    .iter()
                    .map(|s| (s.id, vec![s.length, s.velocity, s.force]))
                    .collect(),
            );
        }
        for c in sets {
            add(
                "Rot Springs".into(),
                &TORQUE,
                c.rsdas
                    .iter()
                    .map(|s| (s.id, vec![s.angle, s.velocity, s.torque]))
                    .collect(),
            );
        }
        for c in sets {
            add(
                "Lin Motors".into(),
                &FORCE,
                c.lin_motors
                    .iter()
                    .map(|m| (m.id, vec![m.pos, m.vel, m.load]))
                    .collect(),
            );
        }
        for c in sets {
            add(
                "Rot Motors".into(),
                &TORQUE,
                c.rot_motors
                    .iter()
                    .map(|m| (m.id, vec![m.pos, m.vel, m.load]))
                    .collect(),
            );
        }
        for c in sets {
            for m in &c.mesh_nodes {
                if !valid_name(&m.mesh) {
                    return Err(Error::Format("link name").into());
                }
                add(
                    format!("FEA Mesh {}", m.mesh),
                    &NODE,
                    m.nodes
                        .iter()
                        .map(|n| {
                            let nan = f64::NAN;
                            let (q, w) = n.rot.map_or(([nan; 4], [nan; 3]), |(q, w)| {
                                ([q.w, q.x, q.y, q.z], [w.x, w.y, w.z])
                            });
                            let d = n.slope.map_or([nan; 3], |d| [d.x, d.y, d.z]);
                            let mut v = vec![
                                n.pos.x,
                                n.pos.y,
                                n.pos.z,
                                n.lin_vel.x,
                                n.lin_vel.y,
                                n.lin_vel.z,
                            ];
                            v.extend(q.into_iter().chain(w).chain(d));
                            (n.id as i32, v)
                        })
                        .collect(),
                );
            }
        }
        let mut datasets = Vec::new();
        for (name, names, list) in sets_of {
            let mut rows: Rows = Vec::new();
            for next in list {
                if rows.is_empty() || !self.quirks {
                    rows.extend(next);
                } else if next.len() >= rows.len() {
                    let n = rows.len();
                    rows = next;
                    rows.truncate(n);
                } else {
                    return Err(OutputError::Components);
                }
            }
            datasets.push((name, names, rows));
        }
        for (name, ..) in &datasets {
            check_name(name)?;
        }
        let mut seen = std::collections::HashSet::new();
        if channels
            .iter()
            .any(|c| check_name(&c.name).is_err() || !seen.insert(c.name.as_str()))
        {
            return Err(Error::Format("channel name").into());
        }
        let groups = 1 + usize::from(!channels.is_empty());
        let objects = 1 + datasets.len() + 2 * channels.len();
        let bytes = groups * GROUP_BYTES
            + objects * OBJECT_BYTES
            + datasets
                .iter()
                .map(|(name, names, rows)| {
                    name.len() + names.len() * (MEMBER_BYTES + 8 * rows.len())
                })
                .sum::<usize>()
            + channels
                .iter()
                .map(|c| c.name.len() + c.units.len() + 8)
                .sum::<usize>();
        if self.used + bytes > MAX_BYTES {
            return Err(OutputError::Size);
        }
        self.used += bytes;
        // Every name is checked: the insertions below cannot fail.
        self.writer.create_group(&group)?;
        self.writer.attribute_f64(&group, "Timestamp", time)?;
        for (name, names, rows) in datasets {
            self.writer
                .create_records(&format!("{group}/{name}"), names, &rows)?;
        }
        if !channels.is_empty() {
            let g = format!("{group}/Channels");
            self.writer.create_group(&g)?;
            for c in channels {
                let path = format!("{g}/{}", c.name);
                self.writer.create_f64(&path, &[], &[c.value])?;
                self.writer.attribute_str(&path, "units", &c.units)?;
            }
        }
        Ok(())
    }

    /// The file bytes; in `SERIES` mode the buffers are written here, as in the C++
    /// destructor. Repeated or invalid component names are refused, as
    /// `createGroup` throws for them in C++.
    pub fn finish(&self) -> Result<Vec<u8>, OutputError> {
        if self.mode == OutputMode::Frames {
            return Ok(self.writer.finish());
        }
        let mut w = self.writer.clone();
        let b = &self.series;
        let n = b.time.len() as u64;
        let (s1, s3) = ([n], [n, 3]);
        w.create_f64("Time/time", &s1, &b.time)?;
        for x in &b.bodies {
            let g = format!("Bodies/{}", x.name);
            w.create_group(&g)?;
            for (name, v) in [
                ("pos", &x.pos),
                ("rot", &x.rot),
                ("lin_vel", &x.lin_vel),
                ("ang_vel", &x.ang_vel),
            ] {
                w.create_f64(&format!("{g}/{name}"), &s3, v)?;
            }
        }
        for x in &b.shafts {
            let g = format!("Shafts/{}", x.name);
            w.create_group(&g)?;
            w.create_f64(&format!("{g}/pos"), &s1, &x.pos)?;
            w.create_f64(&format!("{g}/vel"), &s1, &x.vel)?;
        }
        for x in &b.joints {
            let g = format!("Joints/{}", x.name);
            w.create_group(&g)?;
            for (name, v) in [
                ("force1", &x.force1),
                ("torque1", &x.torque1),
                ("force2", &x.force2),
                ("torque2", &x.torque2),
            ] {
                w.create_f64(&format!("{g}/{name}"), &s3, v)?;
            }
        }
        for x in &b.tsdas {
            let g = format!("TSDAs/{}", x.name);
            w.create_group(&g)?;
            w.create_f64(&format!("{g}/point1"), &s3, &x.point1)?;
            w.create_f64(&format!("{g}/point2"), &s3, &x.point2)?;
            for (name, v) in [("len", &x.len), ("vel", &x.vel), ("force", &x.force)] {
                w.create_f64(&format!("{g}/{name}"), &s1, v)?;
            }
        }
        for x in &b.rsdas {
            let g = format!("RSDAs/{}", x.name);
            w.create_group(&g)?;
            for (name, v) in [("ang", &x.ang), ("vel", &x.vel), ("torque", &x.torque)] {
                w.create_f64(&format!("{g}/{name}"), &s1, v)?;
            }
        }
        for x in &b.nodes {
            let mesh = format!("FEA_Nodes/{}", x.mesh);
            if !valid_name(&x.mesh) {
                return Err(Error::Format("link name").into());
            }
            if !w.exists(&mesh) {
                w.create_group(&mesh)?;
            }
            let g = format!("{mesh}/node_{}", x.id);
            w.create_group(&g)?;
            w.create_f64(&format!("{g}/pos"), &s3, &x.pos)?;
            w.create_f64(&format!("{g}/lin_vel"), &s3, &x.lin_vel)?;
            if x.has_rot {
                w.create_f64(&format!("{g}/rot"), &s3, &x.rot)?;
                w.create_f64(&format!("{g}/ang_vel"), &s3, &x.ang_vel)?;
            }
            if x.has_slope {
                w.create_f64(&format!("{g}/slope"), &s3, &x.slope)?;
            }
        }
        for x in &b.channels {
            let path = format!("Channels/{}", x.name);
            w.create_f64(&path, &s1, &x.values)?;
            w.attribute_str(&path, "units", &x.units)?;
        }
        Ok(w.finish())
    }
}
