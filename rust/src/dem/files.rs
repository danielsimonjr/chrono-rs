//! Text files of `ChSystemDem` and `ChSystemDemMesh`: `WriteMesh` and
//! `WriteMeshes` (legacy VTK), `WriteContactInfoFile` (CSV) and the contact
//! history of `WriteContactHistoryFile` and `ReadContactHistoryFile`. The
//! functions give and take the text; the caller stores it.
use super::{
    boundary::BoundaryKind, json::FrictionMode, output::OutputMode, record::ContactRecord, Contact,
    Dem, Mesh, Vec3, MAX_PARTNERS,
};
use crate::{cxx_text::stream, math::Vec3f};
use std::{collections::BTreeMap, fmt::Write};

// NULL_CHDEM_ID: an empty contact slot.
const EMPTY: u32 = u32::MAX;

/// The text of `WriteContactInfoFile` for contact records with the forces in
/// N and the torques in N m: `bi, bj, n_mag, fx, fy, fz` for each grain pair
/// with the forces on `bi` < `bj`, and `mx, my, mz` with `rolling`. Rows
/// ascend by both grains, where the C++ keeps the order of its contact
/// slots, and boundary contacts are left out as there. Values are rounded to
/// f32 and written with six significant digits.
pub fn contact_info(records: &[ContactRecord], rolling: bool) -> String {
    let mut text = String::from("bi, bj, n_mag, fx, fy, fz");
    text.push_str(if rolling { ", mx, my, mz\n" } else { "\n" });
    let mut pairs: Vec<_> = records.iter().filter(|r| !r.boundary).collect();
    pairs.sort_by_key(|r| (r.particle, r.partner));
    for r in pairs {
        let _ = write!(text, "{}, {}", r.particle, r.partner);
        let normal = Vec3f::from(r.normal_force);
        let mut row = vec![normal.dot(normal).sqrt()];
        row.extend(Vec3f::from(r.tangential_force).0);
        if rolling {
            row.extend(Vec3f::from(r.rolling_torque).0);
        }
        for v in row {
            text.push_str(", ");
            text.push_str(&stream(f64::from(v)));
        }
        text.push('\n');
    }
    text
}

// The vertices in world coordinates, in f32 as ApplyFrameTransform computes
// them from the f32 rotation matrix of generate_rot_matrix.
fn world_vertices(mesh: &Mesh) -> impl Iterator<Item = [f32; 3]> + '_ {
    let q = mesh.frame.rotation;
    let (w, x, y, z) = (q.w, q.x, q.y, q.z);
    let rows = [
        [w * w + x * x - 0.5, x * y - w * z, x * z + w * y],
        [x * y + w * z, w * w + y * y - 0.5, y * z - w * x],
        [x * z - w * y, y * z + w * x, w * w + z * z - 0.5],
    ]
    .map(|row| row.map(|v| (2. * v) as f32));
    let origin = Vec3f::from(mesh.frame.position).0;
    mesh.surface.vertices().iter().map(move |&v| {
        let p = Vec3f::from(v).0;
        std::array::from_fn(|i| {
            origin[i] + rows[i][0] * p[0] + rows[i][1] * p[1] + rows[i][2] * p[2]
        })
    })
}

fn vtk(meshes: &[Mesh]) -> String {
    let vertices: usize = meshes.iter().map(|m| m.surface.vertices().len()).sum();
    let faces: usize = meshes.iter().map(|m| m.surface.faces().len()).sum();
    let mut text = String::from(
        "# vtk DataFile Version 2.0\nVTK from simulation\nASCII\n\n\nDATASET UNSTRUCTURED_GRID\n",
    );
    let _ = writeln!(text, "POINTS {vertices} float");
    for [x, y, z] in meshes.iter().flat_map(world_vertices) {
        let [x, y, z] = [x, y, z].map(|v| stream(f64::from(v)));
        let _ = writeln!(text, "{x} {y} {z}");
    }
    let _ = writeln!(text, "\n\nCELLS {faces} {}", 4 * faces);
    let mut offset = 0;
    for mesh in meshes {
        for [a, b, c] in mesh.surface.faces().iter().map(|f| f.map(|i| i + offset)) {
            let _ = writeln!(text, "3 {a} {b} {c}");
        }
        offset += mesh.surface.vertices().len();
    }
    let _ = writeln!(text, "\n\nCELL_TYPES {faces}");
    text.push_str(&"5 \n".repeat(faces));
    text
}

impl Dem {
    /// `WriteMesh`: one mesh at its current pose as a legacy VTK file, with
    /// vertices (m) in f32. None for an unknown mesh, where the C++ warns and
    /// writes no file; empty in the output mode `None`. The C++ adds the
    /// suffix `.vtk` to a file name without it. The faces are those of
    /// [Mesh::surface].
    pub fn mesh_file(&self, mesh: usize) -> Option<String> {
        let mesh = self.meshes.get(mesh)?;
        Some(match self.output.mode {
            OutputMode::None => String::new(),
            _ => vtk(std::slice::from_ref(mesh)),
        })
    }

    /// `WriteMeshes`: all meshes in one file as [Dem::mesh_file] writes one.
    /// None without a mesh.
    pub fn meshes_file(&self) -> Option<String> {
        match self.output.mode {
            _ if self.meshes.is_empty() => None,
            OutputMode::None => Some(String::new()),
            _ => Some(vtk(&self.meshes)),
        }
    }

    /// `WriteContactInfoFile`: [contact_info] of the last accepted step,
    /// with torques when a rolling coefficient is set. None, where the C++
    /// exits, without recording or friction.
    pub fn contact_info_file(&self) -> Option<String> {
        self.contacts()
            .map(|records| contact_info(records, self.rolling_resistance()))
    }

    // The label of a contact partner in the slots of the C++: the other
    // grain, or the grain count plus one plus the boundary ID; the meshes
    // follow the boundaries (ChDemSMCtrimesh.cu:728).
    fn partner_labels(&self, key: Contact) -> Option<[(usize, usize); 2]> {
        let first = self.particles.len() + 1;
        let one = |i, label| Some([(i, label), (i, label)]);
        match key {
            Contact::Pair(i, j) => Some([(i, j), (j, i)]),
            Contact::Mesh(i, k) => one(i, first + self.boundary_id_count() + 1 + k),
            other => self
                .boundary_of(other)
                .and_then(|(i, id)| one(i, first + id)),
        }
    }

    // The contact key of a label and whether the grain is its first side.
    fn partner_key(&self, grain: usize, label: usize) -> Option<(Contact, bool)> {
        let n = self.particles.len();
        if label < n {
            return (label != grain).then(|| {
                let first = grain < label;
                let (i, j) = (grain.min(label), grain.max(label));
                (Contact::Pair(i, j), first)
            });
        }
        let id = label.checked_sub(n + 1)?;
        let ids = self.boundary_id_count();
        let key = if id < ids {
            match self.boundary_kind(id)? {
                BoundaryKind::Wall(k) => Contact::Wall(grain, k),
                BoundaryKind::Plane(k) => Contact::Wall(grain, self.wall_forces.len() + k),
                BoundaryKind::Cylinder(k) => Contact::Cylinder(grain, k),
                BoundaryKind::Sphere(k) => Contact::Sphere(grain, k),
                BoundaryKind::Cone(_) => return None,
            }
        } else {
            let mesh = id.checked_sub(ids + 1)?;
            (mesh < self.meshes.len()).then_some(Contact::Mesh(grain, mesh))?
        };
        Some((key, true))
    }

    /// `WriteContactHistoryFile`: one line per grain with the labels of its
    /// 12 contact slots (4294967295 for an empty one) and, with multi-step
    /// friction, the tangential displacement (m, f32) of each. A label below
    /// the grain count is a grain, then follow the count plus one plus the
    /// boundary ID, and the meshes. Slots ascend by label, where the C++
    /// keeps the order in which contacts began. Empty in the frictionless
    /// mode, as the C++ leaves the file. None if a grain has more than 12
    /// partners.
    pub fn contact_history_file(&self) -> Option<String> {
        let mode = self.friction_mode();
        let multi = match mode {
            FrictionMode::Frictionless => return Some(String::new()),
            FrictionMode::SingleStep => false,
            FrictionMode::MultiStep => true,
        };
        let mut rows = vec![BTreeMap::new(); self.particles.len()];
        // Single-step friction of the coefficient-based law gives slots to
        // grain pairs only.
        let boundaries = multi || self.materials.is_some();
        for &key in self.contact_keys.iter().chain(self.history.keys()) {
            let pair = matches!(key, Contact::Pair(..));
            if !pair && !boundaries {
                continue;
            }
            let Some([first, second]) = self.partner_labels(key) else {
                continue;
            };
            let displacement = self.history.get(&key).copied().unwrap_or(Vec3::ZERO);
            rows.get_mut(first.0)?.insert(first.1, displacement);
            if pair {
                rows.get_mut(second.0)?.insert(second.1, -displacement);
            }
        }
        let mut text = format!("partners {MAX_PARTNERS}");
        if multi {
            let _ = write!(text, " history {MAX_PARTNERS}");
        }
        text.push('\n');
        for row in rows {
            let empty = MAX_PARTNERS.checked_sub(row.len())?;
            for label in row.keys() {
                let _ = write!(text, "{label} ");
            }
            text.push_str(&format!("{EMPTY} ").repeat(empty));
            if multi {
                for v in row.values().flat_map(|&v| Vec3f::from(v).0) {
                    // A zero of either sign prints as 0, as a sum gives it.
                    let _ = write!(text, "{} ", stream(f64::from(v) + 0.));
                }
                text.push_str(&"0 0 0 ".repeat(empty));
            }
            text.push('\n');
        }
        Some(text)
    }

    /// `ReadContactHistoryFile`: the contact partners and tangential
    /// displacements for the next step, from the text of
    /// [Dem::contact_history_file] or of the C++ writer. The grains,
    /// boundaries and meshes must be in place. Contacts of the system are
    /// replaced; contact durations start at zero, as in the C++, and the
    /// records of the last step are cleared. A pair takes the line of its
    /// smaller grain. Displacements are used with multi-step friction only.
    /// Returns the number of contacts, or None with the system unchanged in
    /// the frictionless mode, for a header without `partners`, a line count
    /// other than the grain count, a missing or malformed field, or a label
    /// without a contact partner, where the C++ exits, fills zeros or keeps
    /// the label.
    pub fn read_contact_history(&mut self, text: &str) -> Option<usize> {
        let multi = match self.friction_mode() {
            FrictionMode::Frictionless => return None,
            FrictionMode::SingleStep => false,
            FrictionMode::MultiStep => true,
        };
        let mut lines = text.lines().filter(|l| !l.trim_matches(' ').is_empty());
        let header = lines.next()?;
        if !header.contains("partners") {
            return None;
        }
        let with_history = header.contains("history");
        let mut contacts: BTreeMap<Contact, (bool, Vec3)> = BTreeMap::new();
        let mut grains = 0;
        for (grain, line) in lines.enumerate() {
            if grain >= self.particles.len() {
                return None;
            }
            let mut fields = line.split_ascii_whitespace();
            let mut labels = [EMPTY; MAX_PARTNERS];
            for label in &mut labels {
                *label = fields.next()?.parse().ok()?;
            }
            for (slot, &label) in labels.iter().enumerate() {
                let mut v = [0f32; 3];
                if with_history {
                    for x in &mut v {
                        *x = fields.next()?.parse().ok()?;
                    }
                }
                let v = Vec3::from(Vec3f(v));
                if !v.is_finite() || labels[..slot].contains(&label) && label != EMPTY {
                    return None;
                }
                if label == EMPTY {
                    continue;
                }
                let (key, first) = self.partner_key(grain, usize::try_from(label).ok()?)?;
                let entry = contacts.entry(key).or_insert((false, Vec3::ZERO));
                if first || !entry.0 {
                    *entry = (first, if first { v } else { -v });
                }
            }
            grains += 1;
        }
        if grains != self.particles.len() {
            return None;
        }
        self.contact_keys = contacts.keys().copied().collect();
        self.history.clear();
        if multi {
            self.history
                .extend(contacts.iter().map(|(&key, &(_, v))| (key, v)));
        }
        self.durations.clear();
        self.records.clear();
        Some(contacts.len())
    }
}
