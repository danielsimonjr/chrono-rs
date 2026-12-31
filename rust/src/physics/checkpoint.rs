//! Portable state of the rigid solver. Scratch arrays, sweep candidates and
//! trial bodies are rebuilt from the committed state on the next step.

mod hydraulic;

use super::contact_work::{read_contact_work, write_contact_work, CONTACT_WORK_TAG};
use super::{
    nonnegative, Body, BodyAccumulator, ContactCompliance, Cuboid, HertzMaterial, Material,
    MeshContactMode, Nsc, PhysicalSmcLaw, Smc, SmcAdhesion, SmcMaterial, SmcModel, Spring, System,
};
use crate::{
    archive::{Reader, Writer},
    broadphase::MeshTree,
    drive::work::{read_motor_work, write_motor_work, MOTOR_WORK_TAG},
    geometry::{
        Aabb, CachedContact, Capsule, ChildHistory, CollisionMesh, ContactManifold, Cylinder,
        ManifoldPoint,
    },
    hydraulic::Mount,
    joints::{Joint, Solver},
    links::Link,
    loads::{BodyLoad, Bushing},
    math::{Frame, Vec3},
    solver::{Apgd, ProjectedSweep},
    surface::TriangleMesh,
    terrain::Terrain,
    tsda::{ForceLaw, Response},
    wheel::Wheel,
};

const TAG: [u8; 4] = *b"RIGD";
// Optional trailers appear once each in this order. Omitting unused features
// preserves the exact earlier layout, including the checksum.
const LOAD_TAG: [u8; 4] = *b"LD01";
const NSC_TAG: [u8; 4] = *b"NS01";
const BODY_TAG: [u8; 4] = *b"BM01";
const HYDRAULIC_SAMPLES_TAG: [u8; 4] = *b"HY02";
const HYDRAULIC_TAG: [u8; 4] = *b"HY01";
const WHEEL_TAG: [u8; 4] = *b"WH01";
const TERRAIN_TAG: [u8; 4] = *b"TR01";
const TSDA_TAG: [u8; 4] = *b"TS01";
const SCM_TAG: [u8; 4] = *b"SC01";
const HERTZ_TAG: [u8; 4] = *b"HZ01";
const SMC_TAG: [u8; 4] = *b"SM01";
const SMC_FORCE_TAG: [u8; 4] = *b"SP01";
const MESH_MODE_TAG: [u8; 4] = *b"MC01";
const BOX_CYLINDER_TAG: [u8; 4] = *b"BF01";
const MOTION_TAG: [u8; 4] = *b"MO01";
// The bodies with collision switched off (ChBody::EnableCollision), before the mesh trees that read the switch.
const COLLIDE_TAG: [u8; 4] = *b"CE01";
// The removed bodies, joints, springs and torsion links.
const REMOVED_TAG: [u8; 4] = *b"RM01";
const ACCUMULATOR_TAG: [u8; 4] = *b"AC01";
const ACCELERATION_TAG: [u8; 4] = *b"AA01";
const REFERENCE_TAG: [u8; 4] = *b"RF01";
const COMPOUND_TAG: [u8; 4] = *b"CF01";
const ROTATION_STATE_TAG: [u8; 4] = *b"QD01";
const ROTATION_POSE_TAG: [u8; 4] = *b"QP01";
const SCATTER_QDDOT_TAG: [u8; 4] = *b"QD02";
const CHILD_PAIRS_TAG: [u8; 4] = *b"CP01";
const CHILD_MANIFOLDS_TAG: [u8; 4] = *b"CM01";
const SINGLE_CHILD_TAG: [u8; 4] = *b"CS01";
const MULTIPLE_CHILD_TAG: [u8; 4] = *b"CC01";
const PRIMITIVE_CHILD_TAG: [u8; 4] = *b"PC01";
const MESH_ORDER_TAG: [u8; 4] = *b"MP01";
const MOVING_MESH_ORDER_TAG: [u8; 4] = *b"MP02";
const COMPOUND_MESH_ORDER_TAG: [u8; 4] = *b"MP03";
const LARGE_MESH_ORDER_TAG: [u8; 4] = *b"MP04";
const DISPATCH_ORDER_TAG: [u8; 4] = *b"MD01";
const MANIFOLD_ORDER_TAG: [u8; 4] = *b"MD02";
const WIDE_MANIFOLD_ORDER_TAG: [u8; 4] = *b"MD03";
const MESH_TREE_TAG: [u8; 4] = *b"MT01";
const FIXED_MESH_TREE_TAG: [u8; 4] = *b"MT02";
const PARTIAL_MESH_TREE_TAG: [u8; 4] = *b"MT03";
const SPARSE_MESH_TREE_TAG: [u8; 4] = *b"MT04";
const MESH_FILTER_TAG: [u8; 4] = *b"MF01";
const MESH_FILTER_EDITS_TAG: [u8; 4] = *b"MF02";
const MESH_BINDING_TAG: [u8; 4] = *b"MB01";
const DIRECT_PAIR_TAG: [u8; 4] = *b"PD01";
const APGD_TAG: [u8; 4] = *b"AP01";
const PJACOBI_TAG: [u8; 4] = *b"PJ01";
const RECOVERY_TAG: [u8; 4] = *b"RC01";
const CHRONO_PSOR_TAG: [u8; 4] = *b"PS01";
const BB_CONTACT_TAG: [u8; 4] = *b"BC01";
const LINK_LOAD_TAG: [u8; 4] = *b"LL01";
// The filtered order and history trailers describe what survives a body
// edit, but the next step still releases stale Bullet slots by swapping in
// the last manifold. RH01 stores the live lists verbatim only when the
// filtered sections would restore different ones.
const MOTOR_REFRESH_TAG: [u8; 4] = *b"MR01";
const RAW_HISTORY_TAG: [u8; 4] = *b"RH01";
/// Names and tags of bodies that set them (`ChObj::ArchiveOut` writes `m_name` and `m_tag`).
const OBJECT_TAG: [u8; 4] = *b"OB01";
// The ChLoadHydrodynamics of the system.
const HYDRODYNAMIC_TAG: [u8; 4] = *b"HL01";
/// The custom loads of a system with a ChLoadBodyInertia, the hydrodynamic loads among them.
const CUSTOM_LOAD_TAG: [u8; 4] = *b"CL01";
/// The feeders of the system.
const FEEDER_TAG: [u8; 4] = *b"FD01";
/// The flag of ChSystemSMC::SetContactStiff, without data: the section is there when the flag is set.
const STIFF_CONTACTS_TAG: [u8; 4] = *b"KC01";
// The ChTimestepper::Type value of a system whose type is not the default.
const TIMESTEPPER_TAG: [u8; 4] = *b"TT01";
// The settings, internal step size and counts of the implicit stepper, after the type.
const IMPLICIT_TAG: [u8; 4] = *b"IM01";
// The system name and the thread counts of ChSystem::SetNumThreads when they differ from the defaults.
const SETTINGS_TAG: [u8; 4] = *b"SN01";
/// The shafts of the system with their links, constraints, reactions, names and removed indices.
const SHAFTS_TAG: [u8; 4] = *b"SH01";
/// The explicit proximity report: its reporting tree, the order it keeps and the reported pairs.
const PROXIMITY_TAG: [u8; 4] = *b"PX01";

fn write_sweep<const SEQUENTIAL: bool>(
    w: &mut Writer,
    tag: [u8; 4],
    settings: ProjectedSweep<SEQUENTIAL>,
) -> Option<()> {
    if settings != ProjectedSweep::default() {
        // Rigid steps always start cold. There are no seed multipliers to save.
        if settings.warm_start {
            return None;
        }
        for byte in tag {
            w.u8(byte)?;
        }
        w.usize(settings.max_iterations)?;
        w.f64(settings.tolerance)?;
        w.f64(settings.omega)?;
        w.f64(settings.sharpness)?;
    }
    Some(())
}

fn read_sweep<const SEQUENTIAL: bool>(r: &mut Reader<'_>) -> Option<ProjectedSweep<SEQUENTIAL>> {
    let settings = ProjectedSweep {
        max_iterations: r.usize()?,
        tolerance: r.f64()?,
        omega: r.f64()?,
        sharpness: r.f64()?,
        warm_start: false,
    };
    (settings != ProjectedSweep::default()).then_some(settings)
}

// HZ01 already represents the default Hertz law. SM01 stores only a
// nondefault law and/or per-body spring, damping and adhesion coefficients.
fn write_smc(w: &mut Writer, settings: Smc) -> Option<()> {
    w.u8(match settings.model {
        SmcModel::Hooke => 0,
        SmcModel::Hertz => 1,
        SmcModel::PlainCoulomb => 2,
        SmcModel::Flores => 3,
    })?;
    w.bool(settings.use_material_properties)?;
    w.bool(settings.one_step)?;
    w.u8(match settings.adhesion {
        SmcAdhesion::Constant => 0,
        SmcAdhesion::Dmt => 1,
        SmcAdhesion::Perko => 2,
    })?;
    w.f64(settings.slip_threshold)?;
    w.f64(settings.impact_velocity)?;
    w.bool(settings.effective_radius.is_some())?;
    if let Some(radius) = settings.effective_radius {
        w.f64(radius)?;
    }
    Some(())
}

fn read_smc(r: &mut Reader<'_>) -> Option<Smc> {
    let settings = Smc {
        model: match r.u8()? {
            0 => SmcModel::Hooke,
            1 => SmcModel::Hertz,
            2 => SmcModel::PlainCoulomb,
            3 => SmcModel::Flores,
            _ => return None,
        },
        use_material_properties: r.bool()?,
        one_step: r.bool()?,
        adhesion: match r.u8()? {
            0 => SmcAdhesion::Constant,
            1 => SmcAdhesion::Dmt,
            2 => SmcAdhesion::Perko,
            _ => return None,
        },
        slip_threshold: r.f64()?,
        impact_velocity: r.f64()?,
        effective_radius: if r.bool()? { Some(r.f64()?) } else { None },
    };
    (settings.valid() && settings != Smc::default()).then_some(settings)
}

// Sparse overrides have strictly increasing body IDs. An empty section
// is only meaningful when it selects a contact law.
fn read_body_overrides(
    r: &mut Reader<'_>,
    bodies: &mut [Body],
    enabled: bool,
    min_payload: usize,
    read: impl Fn(&mut Reader<'_>, &mut Body) -> Option<()>,
) -> Option<()> {
    let count = r.count(4 + min_payload)?;
    if (!enabled && count == 0) || count > bodies.len() {
        return None;
    }
    let mut previous = None;
    for _ in 0..count {
        let id = r.usize()?;
        if previous.is_some_and(|p| id <= p) {
            return None;
        }
        read(r, bodies.get_mut(id)?)?;
        previous = Some(id);
    }
    Some(())
}

fn write_response(w: &mut Writer, response: &Response) -> Option<()> {
    match response {
        Response::FedaShock => None, // Like other ODEs, requires an in-memory checkpoint.
        Response::Linear(coefficient) => {
            w.u8(0)?;
            w.f64(*coefficient)
        }
        Response::Curve(points) => {
            w.u8(1)?;
            w.usize(points.len())?;
            for &[x, y] in points {
                w.f64(x)?;
                w.f64(y)?;
            }
            Some(())
        }
        Response::Map { deformation, rows } => {
            w.u8(2)?;
            w.usize(deformation.len())?;
            for &x in deformation {
                w.f64(x)?;
            }
            // The shared column count fixes the number of forces per velocity.
            w.usize(rows.len())?;
            for row in rows {
                if row.len() != deformation.len().checked_add(1)? {
                    return None;
                }
                for &value in row {
                    w.f64(value)?;
                }
            }
            Some(())
        }
        Response::Degressive {
            coefficients: [closing, opening],
            compression,
            expansion,
        } => {
            // Records with one coefficient for both strokes keep their form.
            let split = closing != opening;
            w.u8(if split { 5 } else { 3 })?;
            w.f64(*closing)?;
            if split {
                w.f64(*opening)?;
            }
            w.f64(*compression)?;
            w.f64(*expansion)
        }
        Response::Banded {
            window,
            midstroke,
            bump,
        } => {
            w.u8(4)?;
            for &x in window.iter().chain(midstroke).chain(bump) {
                w.f64(x)?;
            }
            Some(())
        }
        Response::Quadratic { linear, quadratic } => {
            w.u8(6)?;
            w.f64(*linear)?;
            w.f64(*quadratic)
        }
        Response::AirCoil {
            rate,
            pressure,
            radius,
            height,
            exponent,
        } => {
            w.u8(7)?;
            for &x in [rate, pressure, radius, height, exponent] {
                w.f64(x)?;
            }
            Some(())
        }
    }
}

fn write_curve(w: &mut Writer, points: &[[f64; 2]]) -> Option<()> {
    w.usize(points.len())?;
    for &[x, y] in points {
        w.f64(x)?;
        w.f64(y)?;
    }
    Some(())
}

fn read_curve(r: &mut Reader<'_>) -> Option<Vec<[f64; 2]>> {
    let count = r.count(16)?;
    let mut points = Vec::new();
    points.try_reserve_exact(count).ok()?;
    for _ in 0..count {
        points.push([r.f64()?, r.f64()?]);
    }
    Some(points)
}

fn read_response(r: &mut Reader<'_>) -> Option<Response> {
    match r.u8()? {
        0 => Some(Response::Linear(r.f64()?)),
        1 => Some(Response::Curve(read_curve(r)?)),
        2 => {
            // Each column needs a deformation and at least two force values.
            let columns = r.count(3 * 8)?;
            if columns < 2 {
                return None;
            }
            let width = columns.checked_add(1)?;
            let mut deformation = Vec::new();
            deformation.try_reserve_exact(columns).ok()?;
            for _ in 0..columns {
                deformation.push(r.f64()?);
            }
            // Include the leading velocity when bounding all rows before allocation.
            let count = r.count(width.checked_mul(8)?)?;
            if count < 2 {
                return None;
            }
            let mut rows = Vec::new();
            rows.try_reserve_exact(count).ok()?;
            for _ in 0..count {
                let mut row = Vec::new();
                row.try_reserve_exact(width).ok()?;
                for _ in 0..width {
                    row.push(r.f64()?);
                }
                rows.push(row);
            }
            Some(Response::Map { deformation, rows })
        }
        3 => {
            let coefficient = r.f64()?;
            Some(Response::Degressive {
                coefficients: [coefficient; 2],
                compression: r.f64()?,
                expansion: r.f64()?,
            })
        }
        4 => {
            let mut v = [0.; 6];
            for x in &mut v {
                *x = r.f64()?;
            }
            Some(Response::Banded {
                window: [v[0], v[1]],
                midstroke: [v[2], v[3]],
                bump: [v[4], v[5]],
            })
        }
        5 => {
            let coefficients = [r.f64()?, r.f64()?];
            // Equal coefficients are written with tag 3.
            (coefficients[0] != coefficients[1]).then_some(())?;
            Some(Response::Degressive {
                coefficients,
                compression: r.f64()?,
                expansion: r.f64()?,
            })
        }
        6 => Some(Response::Quadratic {
            linear: r.f64()?,
            quadratic: r.f64()?,
        }),
        7 => Some(Response::AirCoil {
            rate: r.f64()?,
            pressure: r.f64()?,
            radius: r.f64()?,
            height: r.f64()?,
            exponent: r.f64()?,
        }),
        _ => None,
    }
}

// Store only the welded local geometry. Derived collision data is rebuilt
// on restore. Validate both counts against the input before each allocation.
fn write_mesh(w: &mut Writer, mesh: &CollisionMesh) -> Option<()> {
    w.usize(mesh.vertices().len())?;
    for &vertex in mesh.vertices() {
        w.vec3(vertex)?;
    }
    w.usize(mesh.faces().len())?;
    for face in mesh.faces() {
        for &id in face {
            w.usize(id)?;
        }
    }
    Some(())
}

fn read_mesh(r: &mut Reader<'_>) -> Option<CollisionMesh> {
    let nv = r.count(3 * 8)?;
    if !(3..=CollisionMesh::MAX_ELEMENTS).contains(&nv) {
        return None;
    }
    let mut vertices = Vec::new();
    vertices.try_reserve_exact(nv).ok()?;
    for _ in 0..nv {
        vertices.push(r.vec3()?);
    }
    let nf = r.count(3 * 4)?;
    if !(1..=CollisionMesh::MAX_ELEMENTS).contains(&nf) {
        return None;
    }
    let mut faces = Vec::new();
    faces.try_reserve_exact(nf).ok()?;
    for _ in 0..nf {
        faces.push([r.usize()?, r.usize()?, r.usize()?]);
    }
    let mesh = CollisionMesh::new(TriangleMesh::new(vertices, faces).ok()?)?;
    // A canonical record cannot require welding or face removal on load.
    (mesh.vertices().len() == nv && mesh.faces().len() == nf).then_some(mesh)
}

fn two_face_meshes(bodies: &[Body], pair: (usize, usize)) -> bool {
    [pair.0, pair.1].into_iter().all(|id| {
        bodies
            .get(id)
            .and_then(|body| body.mesh.as_ref())
            .is_some_and(|mesh| mesh.faces().len() == 2)
    })
}

// CS01 (one triangle) and PC01 (a primitive) store only the compound's
// index, regardless of body order. CC01 stores both face indices in body
// order. The 2x2 case belongs to CP01.
fn dispatch_bounds(
    bodies: &[Body],
    (a, b): (usize, usize),
    tag: [u8; 4],
) -> Option<(usize, usize)> {
    let (a, b) = (bodies.get(a)?, bodies.get(b)?);
    let primitive = |body: &Body| body.mesh.is_none() && MeshTree::order_faces(body) == 1;
    let faces = |body: &Body| body.mesh.as_ref().map_or(0, |mesh| mesh.faces().len());
    match (tag, faces(a), faces(b)) {
        (PRIMITIVE_CHILD_TAG, 0, n) if n > 1 && primitive(a) => Some((n, 1)),
        (PRIMITIVE_CHILD_TAG, n, 0) if n > 1 && primitive(b) => Some((n, 1)),
        (SINGLE_CHILD_TAG, 1, n) | (SINGLE_CHILD_TAG, n, 1) if n > 1 => Some((n, 1)),
        (MULTIPLE_CHILD_TAG, m, n) if m > 1 && n > 1 && (m, n) != (2, 2) => Some((m, n)),
        _ => None,
    }
}

const POINT_BYTES: usize = 10 * 8;

fn write_manifold(w: &mut Writer, points: &[CachedContact]) -> Option<()> {
    w.usize(points.len())?;
    for cached in points {
        w.vec3(cached.point.local_a)?;
        w.vec3(cached.point.local_b)?;
        w.vec3(cached.point.normal_on_b)?;
        w.f64(cached.distance)?;
    }
    Some(())
}

fn read_manifold(r: &mut Reader<'_>) -> Option<ContactManifold> {
    let n = r.count(POINT_BYTES)?;
    if n > 4 {
        return None;
    }
    let mut points = Vec::with_capacity(n);
    for _ in 0..n {
        let point = ManifoldPoint {
            local_a: r.vec3()?,
            local_b: r.vec3()?,
            normal_on_b: r.vec3()?,
        };
        if point.normal_on_b == Vec3::ZERO {
            return None;
        }
        points.push(CachedContact {
            point,
            distance: r.f64()?,
        });
    }
    let manifold = ContactManifold::from_points(&points)?;
    // The archive stores f64, but the scalar cache contains exact f32
    // values. Reject records that would silently change during restore.
    (manifold.points() == points).then_some(manifold)
}

type Pair = (usize, usize);

/// Live dispatcher lists and child caches, including entries made stale by
/// a body edit that the next step has not yet released.
struct RawHistory {
    /// Pairs in the order the next step retains them. A fixed pair may sit
    /// in the tree's fixed slots or in the previous order with the same
    /// effect, so equality compares this sequence, not the two lists.
    retained: Vec<Pair>,
    /// Dispatch and manifold orders keyed by the current fixed roles, as
    /// the step reads them.
    keyed: (Vec<Pair>, Vec<(Pair, u64)>),
    mesh_order: Vec<Pair>,
    dispatch_order: Vec<Pair>,
    manifold_order: Vec<(Pair, u64)>,
    child_pairs: Vec<(Pair, ChildHistory)>,
    /// Fixed pair slots of the committed mesh tree, if there is one.
    fixed_slots: Option<Vec<(usize, usize, usize)>>,
    /// A committed mesh tree that no longer fits the bodies.
    stale_tree: Option<StaleTree>,
}

/// A committed mesh tree that a body edit made incompatible with the
/// bodies. The MT sections omit it and the next step replaces it, but
/// that step still reads its filters and pending filter edits to decide
/// which pairs were rebound, and a later body edit can make it fit again.
/// RH01 therefore keeps every field of it.
#[derive(Clone, Debug, PartialEq)]
struct StaleTree {
    path: u32,
    cleanup: usize,
    nodes: Vec<Option<(usize, Aabb)>>,
    body_ids: Vec<usize>,
    filters: Vec<(u8, u16)>,
    binding_ranks: Vec<usize>,
    filter_edits: Vec<(usize, u8, u16)>,
    fixed_slots: Vec<(usize, usize, usize)>,
}

impl StaleTree {
    fn of(tree: &MeshTree) -> Self {
        let (path, nodes) = tree.snapshot();
        Self {
            path,
            cleanup: tree.cleanup,
            nodes,
            body_ids: tree.body_ids.clone(),
            filters: tree.filters.clone(),
            binding_ranks: tree.binding_ranks.clone(),
            filter_edits: tree.filter_edits.clone(),
            fixed_slots: tree.fixed_slots.clone(),
        }
    }

    // The live tree keeps the invariants that the MT readers check, except
    // compatibility with the bodies. A tree that fits the bodies belongs in
    // the MT sections, so it is rejected here.
    fn build(self, bodies: &[Body], mesh_order: usize) -> Option<MeshTree> {
        let tree = self.restore(bodies, mesh_order)?;
        (!tree.compatible(bodies) && !tree.can_extend(bodies)).then_some(tree)
    }

    /// The tree with every invariant checked except how it fits the bodies.
    fn restore(self, bodies: &[Body], mesh_order: usize) -> Option<MeshTree> {
        let mut tree = MeshTree::restore(self.path, self.nodes)?;
        let n = tree.leaf_count();
        if self.body_ids.len() != n
            || self.body_ids.windows(2).any(|w| w[0] >= w[1])
            || self.body_ids.last().is_none_or(|&id| id >= bodies.len())
            || self.cleanup as u64 >= n as u64 * (n as u64 - 1) / 2
            || !(self.filters.is_empty() || self.filters.len() == n)
            || self.filters.iter().any(|&(family, _)| family >= 16)
            || self.filter_edits.len() > MeshTree::MAX_FILTER_EDITS
            || self.fixed_slots.len() > MeshTree::MAX_FIXED_SLOTS
        {
            return None;
        }
        tree.body_ids = self.body_ids;
        tree.cleanup = self.cleanup;
        tree.filters = self.filters;
        tree.binding_ranks = self.binding_ranks;
        if !tree.binding_ranks.is_empty() {
            validate_binding_ranks(&tree)?;
        }
        if (self.filter_edits.iter())
            .any(|&(id, family, _)| tree.leaf_index(id).is_none() || family >= 16)
        {
            return None;
        }
        tree.filter_edits = self.filter_edits;
        // Slot positions increase strictly within the previous order and
        // the fixed slots, and each names two distinct leaves once.
        let total = mesh_order.checked_add(self.fixed_slots.len())?;
        let mut seen = std::collections::BTreeSet::new();
        let ordered = self.fixed_slots.windows(2).all(|w| w[0].0 < w[1].0);
        if !ordered
            || self.fixed_slots.iter().any(|&(slot, a, b)| {
                slot >= total
                    || a == b
                    || tree.leaf_index(a).is_none()
                    || tree.leaf_index(b).is_none()
                    || !seen.insert((a.min(b), a.max(b)))
            })
        {
            return None;
        }
        tree.fixed_slots = self.fixed_slots;
        Some(tree)
    }

    fn write(&self, w: &mut Writer) -> Option<()> {
        w.usize(self.path as usize)?;
        w.usize(self.cleanup)?;
        w.usize(self.nodes.len())?;
        for node in &self.nodes {
            w.bool(node.is_some())?;
            if let Some((id, bounds)) = node {
                w.usize(*id)?;
                w.vec3(bounds.min)?;
                w.vec3(bounds.max)?;
            }
        }
        let list = |w: &mut Writer, items: &[usize]| -> Option<()> {
            w.usize(items.len())?;
            items.iter().try_for_each(|&item| w.usize(item))
        };
        list(w, &self.body_ids)?;
        w.usize(self.filters.len())?;
        for &(family, mask) in &self.filters {
            w.u8(family)?;
            mask.to_le_bytes()
                .into_iter()
                .try_for_each(|byte| w.u8(byte))?;
        }
        list(w, &self.binding_ranks)?;
        w.usize(self.filter_edits.len())?;
        for &(id, family, mask) in &self.filter_edits {
            w.usize(id)?;
            w.u8(family)?;
            mask.to_le_bytes()
                .into_iter()
                .try_for_each(|byte| w.u8(byte))?;
        }
        w.usize(self.fixed_slots.len())?;
        for &(slot, a, b) in &self.fixed_slots {
            w.usize(slot)?;
            w.usize(a)?;
            w.usize(b)?;
        }
        Some(())
    }

    fn read(r: &mut Reader<'_>) -> Option<Self> {
        let path = u32::try_from(r.usize()?).ok()?;
        let cleanup = r.usize()?;
        let count = r.count(1 + (4 + 6 * 8) / 2)?;
        let mut nodes = Vec::new();
        nodes.try_reserve_exact(count).ok()?;
        for _ in 0..count {
            nodes.push(if r.bool()? {
                Some((
                    r.usize()?,
                    Aabb {
                        min: r.vec3()?,
                        max: r.vec3()?,
                    },
                ))
            } else {
                None
            });
        }
        let list = |r: &mut Reader<'_>| -> Option<Vec<usize>> {
            (0..r.count(4)?).map(|_| r.usize()).collect()
        };
        let body_ids = list(r)?;
        let mask = |r: &mut Reader<'_>| Some(u16::from_le_bytes([r.u8()?, r.u8()?]));
        let filters = (0..r.count(3)?)
            .map(|_| Some((r.u8()?, mask(r)?)))
            .collect::<Option<_>>()?;
        let binding_ranks = list(r)?;
        let filter_edits = (0..r.count(4 + 3)?)
            .map(|_| Some((r.usize()?, r.u8()?, mask(r)?)))
            .collect::<Option<_>>()?;
        let fixed_slots = (0..r.count(3 * 4)?)
            .map(|_| Some((r.usize()?, r.usize()?, r.usize()?)))
            .collect::<Option<_>>()?;
        Some(Self {
            path,
            cleanup,
            nodes,
            body_ids,
            filters,
            binding_ranks,
            filter_edits,
            fixed_slots,
        })
    }
}

impl PartialEq for RawHistory {
    fn eq(&self, other: &Self) -> bool {
        self.retained == other.retained
            && self.keyed == other.keyed
            && self.child_pairs == other.child_pairs
            && self.stale_tree == other.stale_tree
    }
}

impl RawHistory {
    // Entries naming a missing body and empty child caches carry no state
    // that a step reads, so they are left to the filtered sections. The
    // other entries are stored as they are, so that a restored world saves
    // the same filtered sections again.
    fn of(system: &System) -> Self {
        let n = system.bodies.len();
        let valid = |&(a, b): &Pair| a < n && b < n && a != b;
        let key = |(a, b): Pair| MeshTree::pair_key(&system.bodies, a, b);
        let pairs = |list: &[Pair]| -> Vec<Pair> { list.iter().copied().filter(valid).collect() };
        let mesh_order = pairs(&system.sweep.mesh_order);
        let dispatch_order = pairs(&system.sweep.dispatch_order);
        let manifold_order: Vec<_> = (system.sweep.manifold_order.iter().copied())
            .filter(|(pair, _)| valid(pair))
            .collect();
        // The next step discards a tree that no longer fits the bodies.
        let tree = (system.sweep.mesh_tree.as_ref())
            .filter(|tree| tree.compatible(&system.bodies) || tree.can_extend(&system.bodies));
        let retained = match tree {
            Some(tree) => tree.retained_pairs(&system.bodies, &mesh_order).collect(),
            // A new tree also drops pairs whose collider was removed.
            None => (mesh_order.iter().copied())
                .filter(|&(a, b)| {
                    MeshTree::order_faces(&system.bodies[a]) > 0
                        && MeshTree::order_faces(&system.bodies[b]) > 0
                })
                .map(key)
                .collect(),
        };
        let keyed = (
            dispatch_order.iter().copied().map(key).collect(),
            (manifold_order.iter())
                .map(|&(pair, id)| (key(pair), id))
                .collect(),
        );
        Self {
            retained,
            keyed,
            mesh_order,
            dispatch_order,
            manifold_order,
            child_pairs: system
                .child_pairs
                .iter()
                .filter(|&(pair, history)| valid(pair) && *history != ChildHistory::default())
                .map(|(&pair, history)| (pair, history.clone()))
                .collect(),
            fixed_slots: tree
                .map(|tree| -> Vec<_> {
                    (tree.fixed_slots.iter().copied())
                        .filter(|&(_, a, b)| valid(&(a, b)))
                        .collect()
                })
                .filter(|slots| !slots.is_empty()),
            stale_tree: (system.sweep.mesh_tree.as_ref())
                .filter(|_| tree.is_none())
                .map(StaleTree::of),
        }
    }

    fn apply(self, system: &mut System) -> Option<()> {
        match (
            &mut system.sweep.mesh_tree,
            self.fixed_slots,
            self.stale_tree,
        ) {
            (Some(tree), slots, None) => tree.fixed_slots = slots.unwrap_or_default(),
            (None, None, None) => {}
            (None, None, Some(stale)) => {
                let order = self.mesh_order.len();
                system.sweep.mesh_tree = Some(stale.build(&system.bodies, order)?);
            }
            _ => return None,
        }
        system.sweep.mesh_order = self.mesh_order;
        system.sweep.dispatch_order = self.dispatch_order;
        system.sweep.manifold_order = self.manifold_order;
        system.child_pairs = self.child_pairs.into_iter().collect();
        Some(())
    }

    fn write(&self, w: &mut Writer) -> Option<()> {
        let pairs = |w: &mut Writer, list: &[Pair]| -> Option<()> {
            w.usize(list.len())?;
            for &(a, b) in list {
                w.usize(a)?;
                w.usize(b)?;
            }
            Some(())
        };
        pairs(w, &self.mesh_order)?;
        pairs(w, &self.dispatch_order)?;
        w.usize(self.manifold_order.len())?;
        for &((a, b), id) in &self.manifold_order {
            w.usize(a)?;
            w.usize(b)?;
            w.i64(i64::try_from(id).ok()?)?;
        }
        w.usize(self.child_pairs.len())?;
        for ((a, b), history) in &self.child_pairs {
            w.usize(*a)?;
            w.usize(*b)?;
            write_manifold(w, history.direct.points())?;
            w.bool(history.primitive)?;
            w.usize(history.single.len())?;
            for (id, manifold) in &history.single {
                w.usize(*id)?;
                write_manifold(w, manifold.points())?;
            }
            w.usize(history.multiple.len())?;
            for ((i, j), manifold) in &history.multiple {
                w.usize(*i)?;
                w.usize(*j)?;
                write_manifold(w, manifold.points())?;
            }
            w.bytes(&history.order)?;
            for manifold in &history.manifolds {
                write_manifold(w, manifold.points())?;
            }
        }
        w.bool(self.fixed_slots.is_some())?;
        if let Some(slots) = &self.fixed_slots {
            w.usize(slots.len())?;
            for &(slot, a, b) in slots {
                w.usize(slot)?;
                w.usize(a)?;
                w.usize(b)?;
            }
        }
        w.bool(self.stale_tree.is_some())?;
        if let Some(tree) = &self.stale_tree {
            tree.write(w)?;
        }
        Some(())
    }

    // Every pair references two distinct bodies. Child and face IDs keep
    // the bounds of the live caches: 2x2 order codes below 4 and face
    // indices below 2^32.
    fn read(r: &mut Reader<'_>, bodies: usize) -> Option<Self> {
        let pair = |r: &mut Reader<'_>| -> Option<Pair> {
            let (a, b) = (r.usize()?, r.usize()?);
            (a < bodies && b < bodies && a != b).then_some((a, b))
        };
        let face = |r: &mut Reader<'_>| r.usize().filter(|&i| i <= u32::MAX as usize);
        let pairs = |r: &mut Reader<'_>| -> Option<Vec<Pair>> {
            (0..r.count(8)?).map(|_| pair(r)).collect()
        };
        let mesh_order = pairs(r)?;
        let dispatch_order = pairs(r)?;
        let manifold_order = (0..r.count(16)?)
            .map(|_| Some((pair(r)?, u64::try_from(r.i64()?).ok()?)))
            .collect::<Option<Vec<_>>>()?;
        let mut child_pairs: Vec<(Pair, ChildHistory)> = Vec::new();
        for _ in 0..r.count(8 + 4 + 1 + 4 + 4 + 4 + 4 * 4)? {
            let key = pair(r)?;
            if child_pairs.last().is_some_and(|(last, _)| *last >= key) {
                return None;
            }
            let direct = read_manifold(r)?;
            let primitive = r.bool()?;
            let single = (0..r.count(8)?)
                .map(|_| Some((face(r)?, read_manifold(r)?)))
                .collect::<Option<Vec<_>>>()?;
            let multiple = (0..r.count(12)?)
                .map(|_| Some(((face(r)?, face(r)?), read_manifold(r)?)))
                .collect::<Option<Vec<_>>>()?;
            let order = r.bytes()?.to_vec();
            if order.len() > 4 || order.iter().any(|&id| id > 3) {
                return None;
            }
            let manifolds = [
                read_manifold(r)?,
                read_manifold(r)?,
                read_manifold(r)?,
                read_manifold(r)?,
            ];
            let history = ChildHistory {
                lists: [0; 2],
                direct,
                primitive,
                single,
                multiple,
                order,
                manifolds,
            };
            child_pairs.push((key, history));
        }
        // Fixed slot positions increase strictly, as in the live tree.
        let fixed_slots = if r.bool()? {
            let count = r.count(12)?;
            if count > MeshTree::MAX_FIXED_SLOTS {
                return None;
            }
            let slots = (0..count)
                .map(|_| Some((r.usize()?, pair(r)?)))
                .map(|slot| slot.map(|(slot, (a, b))| (slot, a, b)))
                .collect::<Option<Vec<_>>>()?;
            if slots.is_empty() || slots.windows(2).any(|w| w[0].0 >= w[1].0) {
                return None;
            }
            Some(slots)
        } else {
            None
        };
        let stale_tree = if r.bool()? {
            Some(StaleTree::read(r)?)
        } else {
            None
        };
        // The live lists and caches never repeat a slot.
        fn unique<T: Ord + Copy>(items: impl Iterator<Item = T>) -> bool {
            let mut seen = std::collections::BTreeSet::new();
            items.into_iter().all(|item| seen.insert(item))
        }
        if !unique(mesh_order.iter().copied())
            || !unique(dispatch_order.iter().copied())
            || !unique(manifold_order.iter().copied())
            || !child_pairs.iter().all(|(_, h)| {
                unique(h.order.iter().copied())
                    && unique(h.single.iter().map(|(id, _)| *id))
                    && unique(h.multiple.iter().map(|(ids, _)| *ids))
            })
        {
            return None;
        }
        Some(Self {
            retained: Vec::new(),
            keyed: Default::default(),
            mesh_order,
            dispatch_order,
            manifold_order,
            child_pairs,
            fixed_slots,
            stale_tree,
        })
    }
}

fn write_child_history(w: &mut Writer, system: &System) -> Option<()> {
    // Body edits can replace a mesh between steps. Apply the same filter to
    // both sections so no persisted manifold can outlive its body pair.
    let pairs = system.child_pairs.iter().filter(|&(&pair, h)| {
        !h.primitive && !h.order.is_empty() && two_face_meshes(&system.bodies, pair)
    });
    let count = pairs.clone().count();
    if count == 0 {
        return Some(());
    }
    for byte in CHILD_PAIRS_TAG {
        w.u8(byte)?;
    }
    w.usize(count)?;
    for (&(a, b), history) in pairs.clone() {
        w.usize(a)?;
        w.usize(b)?;
        w.bytes(&history.order)?;
    }

    // CP01 preserves dispatcher order. CM01 keys by child ID, independent
    // of slot order, and only records manifolds with retained contacts.
    let manifolds = pairs.flat_map(|(&(a, b), history)| {
        history
            .manifolds
            .iter()
            .enumerate()
            .filter_map(move |(id, cache)| {
                let points = cache.points();
                (!points.is_empty()).then_some((a, b, id, points))
            })
    });
    let count = manifolds.clone().count();
    if count != 0 {
        for byte in CHILD_MANIFOLDS_TAG {
            w.u8(byte)?;
        }
        w.usize(count)?;
        for (a, b, id, points) in manifolds {
            w.usize(a)?;
            w.usize(b)?;
            w.u8(id as u8)?;
            write_manifold(w, points)?;
        }
    }
    Some(())
}

fn read_child_manifolds(r: &mut Reader<'_>, system: &mut System) -> Option<()> {
    let count = r.count(4 + 4 + 1 + 4 + POINT_BYTES)?;
    if count == 0 || count > system.child_pairs.len().saturating_mul(4) {
        return None;
    }
    let mut previous = None;
    for _ in 0..count {
        let pair = (r.usize()?, r.usize()?);
        let id = r.u8()?;
        let history = system.child_pairs.get_mut(&pair)?;
        if previous.is_some_and(|key| (pair, id) <= key) || !history.order.contains(&id) {
            return None;
        }
        let manifold = read_manifold(r)?;
        if manifold.points().is_empty() {
            return None;
        }
        history.manifolds[usize::from(id)] = manifold;
        previous = Some((pair, id));
    }
    Some(())
}

// Dispatch order includes children with no contacts, so write each slot
// beside its possibly empty manifold. Omit stale pairs after mesh changes.
fn write_dispatch_history(w: &mut Writer, system: &System, tag: [u8; 4]) -> Option<()> {
    let multiple = tag == MULTIPLE_CHILD_TAG;
    let pairs = system.child_pairs.iter().filter(|&(&pair, h)| {
        if h.primitive != (tag == PRIMITIVE_CHILD_TAG) {
            return false;
        }
        let Some((m, n)) = dispatch_bounds(&system.bodies, pair, tag) else {
            return false;
        };
        if multiple {
            !h.multiple.is_empty() && h.multiple.iter().all(|((a, b), _)| *a < m && *b < n)
        } else {
            !h.single.is_empty()
                && h.single.iter().all(|(id, cache)| {
                    *id < m && (tag != PRIMITIVE_CHILD_TAG || cache.points().len() <= 1)
                })
        }
    });
    let count = pairs.clone().count();
    if count != 0 {
        for byte in tag {
            w.u8(byte)?;
        }
        w.usize(count)?;
        for (&(a, b), history) in pairs {
            w.usize(a)?;
            w.usize(b)?;
            if multiple {
                if history.multiple.len() > CollisionMesh::MAX_ELEMENTS {
                    return None;
                }
                w.usize(history.multiple.len())?;
                for ((i, j), manifold) in &history.multiple {
                    w.usize(*i)?;
                    w.usize(*j)?;
                    write_manifold(w, manifold.points())?;
                }
            } else {
                w.usize(history.single.len())?;
                for (id, manifold) in &history.single {
                    w.usize(*id)?;
                    write_manifold(w, manifold.points())?;
                }
            }
        }
    }
    Some(())
}

fn read_dispatch_history(r: &mut Reader<'_>, system: &mut System, tag: [u8; 4]) -> Option<()> {
    let multiple = tag == MULTIPLE_CHILD_TAG;
    // Each slot has one or two face IDs followed by its point count.
    let slot_bytes = if multiple { 3 * 4 } else { 2 * 4 };
    let count = r.count(3 * 4 + slot_bytes)?;
    if count == 0 {
        return None;
    }
    let mut previous = None;
    for _ in 0..count {
        let key = (r.usize()?, r.usize()?);
        let (m, n) = dispatch_bounds(&system.bodies, key, tag)?;
        let limit = m.saturating_mul(n).min(CollisionMesh::MAX_ELEMENTS);
        let slots = r.count(slot_bytes)?;
        if key.0 >= key.1 || previous.is_some_and(|p| key <= p) || !(1..=limit).contains(&slots) {
            return None;
        }
        let mut history = ChildHistory {
            primitive: tag == PRIMITIVE_CHILD_TAG,
            ..ChildHistory::default()
        };
        if multiple {
            history.multiple.try_reserve_exact(slots).ok()?;
        } else {
            history.single.try_reserve_exact(slots).ok()?;
        }
        let mut seen = std::collections::BTreeSet::new();
        for _ in 0..slots {
            let i = r.usize()?;
            let j = if multiple { r.usize()? } else { 0 };
            if i >= m || j >= n || !seen.insert((i, j)) {
                return None;
            }
            let manifold = read_manifold(r)?;
            if tag == PRIMITIVE_CHILD_TAG && manifold.points().len() > 1 {
                return None;
            }
            if multiple {
                history.multiple.push(((i, j), manifold));
            } else {
                history.single.push((i, manifold));
            }
        }
        system.child_pairs.insert(key, history);
        previous = Some(key);
    }
    Some(())
}

// All MP versions preserve the sequence of broadphase proxies. MP01 uses
// (moving, fixed). MP02 adds (higher ID, lower ID) when both move. MP03
// supports two faces, and MP04 carries pairs with larger meshes.
// Legacy MP sections may cover a mesh subset of a larger unsupported scene.
// A primitive pair has a direct proxy only in a supported scalar tree.
fn valid_mesh_pair(bodies: &[Body], pair @ (a, b): (usize, usize), supported: bool) -> bool {
    let (Some(first), Some(second)) = (bodies.get(a), bodies.get(b)) else {
        return false;
    };
    a != b
        && !first.fixed
        && MeshTree::order_faces(first) > 0
        && MeshTree::order_faces(second) > 0
        && MeshTree::pair_key(bodies, a, b) == pair
        && match (first.mesh.is_some(), second.mesh.is_some()) {
            (true, true) => true,
            (false, false) => supported && MeshTree::direct_pair(first, second),
            _ => supported,
        }
}

fn order_tag(bodies: &[Body], pairs: impl Iterator<Item = (usize, usize)>) -> [u8; 4] {
    let mut tag = MESH_ORDER_TAG;
    for (a, b) in pairs {
        match MeshTree::order_faces(&bodies[a]).max(MeshTree::order_faces(&bodies[b])) {
            1 if tag == MESH_ORDER_TAG && !bodies[b].fixed => tag = MOVING_MESH_ORDER_TAG,
            1 => (),
            2 => tag = COMPOUND_MESH_ORDER_TAG,
            _ => return LARGE_MESH_ORDER_TAG,
        }
    }
    tag
}

fn write_order(
    w: &mut Writer,
    tag: [u8; 4],
    pairs: impl Iterator<Item = (usize, usize)> + Clone,
) -> Option<()> {
    let count = pairs.clone().count();
    if count != 0 {
        for byte in tag {
            w.u8(byte)?;
        }
        w.usize(count)?;
        for (a, b) in pairs {
            w.usize(a)?;
            w.usize(b)?;
        }
    }
    Some(())
}

fn current_dispatch_key(system: &System, (a, b): (usize, usize)) -> Option<(usize, usize)> {
    system.bodies.get(a)?;
    system.bodies.get(b)?;
    Some(MeshTree::pair_key(&system.bodies, a, b))
}

// PD01 stores box and cylinder pairs (including like shapes) after the
// proxy, tree and binding records. Keys are ascending body
// IDs, but the local witnesses remain in the original binding order. A
// fixed/fixed proxy can keep its points until one body moves again.
fn direct_proxies(system: &System) -> std::collections::BTreeSet<(usize, usize)> {
    let bodies = &system.bodies;
    let sweep = &system.sweep;
    let direct = |(a, b): (usize, usize)| {
        MeshTree::direct_pair(&bodies[a], &bodies[b]).then_some((a.min(b), a.max(b)))
    };
    if let Some(tree) = sweep
        .mesh_tree
        .as_ref()
        .filter(|t| t.compatible(bodies) || t.can_extend(bodies))
    {
        tree.retained_pairs(bodies, &sweep.mesh_order)
            .filter_map(direct)
            .collect()
    } else if MeshTree::supports(bodies) {
        sweep
            .mesh_order
            .iter()
            .copied()
            .filter(|&pair| valid_mesh_pair(bodies, pair, true))
            .filter_map(direct)
            .collect()
    } else {
        Default::default()
    }
}

fn write_direct_history(w: &mut Writer, system: &System) -> Option<()> {
    if !system
        .child_pairs
        .values()
        .any(|h| !h.direct.points().is_empty())
    {
        return Some(());
    }
    let proxies = direct_proxies(system);
    let records = system
        .child_pairs
        .iter()
        .filter(|&(key, h)| proxies.contains(key) && !h.direct.points().is_empty());
    let count = records.clone().count();
    if count != 0 {
        for byte in DIRECT_PAIR_TAG {
            w.u8(byte)?;
        }
        w.usize(count)?;
        for (&(a, b), h) in records {
            w.usize(a)?;
            w.usize(b)?;
            write_manifold(w, h.direct.points())?;
        }
    }
    Some(())
}

fn read_direct_history(r: &mut Reader<'_>, system: &mut System) -> Option<()> {
    let count = r.count(3 * 4 + POINT_BYTES)?;
    let proxies = direct_proxies(system);
    if count == 0 || count > proxies.len() {
        return None;
    }
    let mut previous = None;
    for _ in 0..count {
        let key = (r.usize()?, r.usize()?);
        if previous.is_some_and(|p| key <= p) || !proxies.contains(&key) {
            return None;
        }
        let direct = read_manifold(r)?;
        if direct.points().is_empty() {
            return None;
        }
        system.child_pairs.insert(
            key,
            ChildHistory {
                direct,
                ..ChildHistory::default()
            },
        );
        previous = Some(key);
    }
    Some(())
}

fn write_mesh_order(w: &mut Writer, system: &System) -> Option<()> {
    // Split the global cache using the same roles as the next sweep.
    let bodies = &system.bodies;
    let prior = &system.sweep.mesh_order;
    let retained;
    let tree = system
        .sweep
        .mesh_tree
        .as_ref()
        .filter(|t| t.compatible(bodies) || t.can_extend(bodies));
    let source = if let Some(tree) = tree {
        retained = tree.retained_pairs(bodies, prior).collect::<Vec<_>>();
        &retained
    } else {
        prior
    };
    let supported = tree.is_some() || MeshTree::supports(bodies);
    let pairs = source
        .iter()
        .copied()
        .filter(|&pair| valid_mesh_pair(bodies, pair, supported));
    let tag = order_tag(&system.bodies, pairs.clone());
    write_order(w, tag, pairs.clone())?;

    // MD01 preserves dispatcher slots independently of proxy order. Even
    // direct pairs can change slots in a scene containing a compound.
    if !system.sweep.dispatch_order.is_empty()
        && system.bodies.iter().any(|b| MeshTree::order_faces(b) > 1)
    {
        // Fixed proxy slots live in the tree section, separate from MP.
        let live: std::collections::BTreeSet<_> = if tree.is_some() {
            source.iter().copied().collect()
        } else {
            pairs.collect()
        };
        let slots = system
            .sweep
            .dispatch_order
            .iter()
            .copied()
            .filter_map(|pair| current_dispatch_key(system, pair))
            .filter(|key| live.contains(key));
        if system.sweep.manifold_order.is_empty() {
            // Older states have only pair order. The sweep expands them
            // on its next step, retaining the original bytes until then.
            write_order(w, DISPATCH_ORDER_TAG, slots)?;
        } else {
            let mut children = std::collections::BTreeSet::new();
            let active: Vec<_> = slots
                .filter(|&key| allocated_children(system, key, &mut children))
                .collect();
            let tag = manifold_tag(system, &active);
            write_order(w, DISPATCH_ORDER_TAG, active.into_iter())?;
            write_manifold_order(w, system, tag, children)?;
        }
    }
    Some(())
}

fn read_mesh_order(r: &mut Reader<'_>, system: &mut System, tag: [u8; 4]) -> Option<()> {
    let count = r.count(2 * 4)?;
    if count == 0 || !system.sweep.mesh_order.is_empty() {
        return None;
    }
    let mut fixed = 0_u64;
    let mut moving = 0_u64;
    let supported = MeshTree::supports(&system.bodies);
    let max_faces = match tag {
        LARGE_MESH_ORDER_TAG => CollisionMesh::MAX_ELEMENTS,
        COMPOUND_MESH_ORDER_TAG => 2,
        _ => 1,
    };
    for body in system.bodies.iter().filter(|b| {
        (supported || b.mesh.is_some()) && (1..=max_faces).contains(&MeshTree::order_faces(b))
    }) {
        if body.fixed {
            fixed += 1;
        } else {
            moving += 1;
        }
    }
    // Body counts are u32 on the wire. Widen before multiplying on Wasm.
    let mut limit = fixed * moving;
    if tag != MESH_ORDER_TAG {
        limit += moving * moving.saturating_sub(1) / 2;
    }
    if count as u64 > limit {
        return None;
    }
    let mut seen = std::collections::BTreeSet::new();
    let pairs = &mut system.sweep.mesh_order;
    pairs.try_reserve_exact(count).ok()?;
    for _ in 0..count {
        let pair = (r.usize()?, r.usize()?);
        if !valid_mesh_pair(&system.bodies, pair, supported) || !seen.insert(pair) {
            return None;
        }
        pairs.push(pair);
    }
    (order_tag(&system.bodies, pairs.iter().copied()) == tag).then_some(())
}

fn read_dispatch_order(
    r: &mut Reader<'_>,
    system: &mut System,
    pending: &mut std::collections::BTreeSet<(usize, usize)>,
) -> Option<()> {
    let count = r.count(2 * 4)?;
    let fixed = system
        .bodies
        .iter()
        .filter(|b| b.fixed && MeshTree::order_faces(b) > 0)
        .count() as u64;
    let limit = (fixed * fixed.saturating_sub(1) / 2).min(MeshTree::MAX_FIXED_SLOTS as u64);
    if count == 0
        || count > system.sweep.mesh_order.len().checked_add(limit as usize)?
        || !system.bodies.iter().any(|b| MeshTree::order_faces(b) > 1)
    {
        return None;
    }
    let mut available: std::collections::BTreeSet<_> =
        system.sweep.mesh_order.iter().copied().collect();
    system.sweep.dispatch_order.try_reserve_exact(count).ok()?;
    for _ in 0..count {
        let pair = (r.usize()?, r.usize()?);
        if !available.remove(&pair) {
            // Fixed proxies follow MD01. Validate IDs before reading any
            // child slots, then require membership in the restored tree.
            let (a, b) = pair;
            if a >= b
                || !system.bodies.get(a)?.fixed
                || !system.bodies.get(b)?.fixed
                || MeshTree::order_faces(&system.bodies[a]) == 0
                || MeshTree::order_faces(&system.bodies[b]) == 0
                || pending.len() >= limit as usize
                || !pending.insert(pair)
            {
                return None;
            }
        }
        system.sweep.dispatch_order.push(pair);
    }
    Some(())
}

// MD02 interleaves MD01 slots using a single child byte. MD03 widens
// every ID when any dispatched pair includes a mesh with over two faces.
// An inactive large proxy alone does not change the manifold record.
type ManifoldSlot = ((usize, usize), u64);

fn manifold_tag(system: &System, pairs: &[(usize, usize)]) -> [u8; 4] {
    if order_tag(&system.bodies, pairs.iter().copied()) == LARGE_MESH_ORDER_TAG {
        WIDE_MANIFOLD_ORDER_TAG
    } else {
        MANIFOLD_ORDER_TAG
    }
}

// An allocated child can have no contact points. Follow the stored history,
// using ascending body IDs to interpret CC01 face indices even when MD01
// has the opposite pair orientation. Mirror the CS01, CC01 and PC01 validity
// checks so a mesh edit cannot preserve part of an omitted history.
fn allocated_children(
    system: &System,
    pair @ (a, b): (usize, usize),
    slots: &mut std::collections::BTreeSet<ManifoldSlot>,
) -> bool {
    let key = (a.min(b), a.max(b));
    let primitive = system.bodies[key.0].mesh.is_none() || system.bodies[key.1].mesh.is_none();
    let m = MeshTree::order_faces(&system.bodies[key.0]);
    let n = MeshTree::order_faces(&system.bodies[key.1]);
    if (m, n) == (1, 1) {
        return slots.insert((pair, 0));
    }
    let Some(h) = system.child_pairs.get(&key) else {
        return false;
    };
    if h.primitive != primitive {
        return false;
    }
    let before = slots.len();
    match (m, n) {
        (1, _) | (_, 1) => {
            if h.single
                .iter()
                .any(|(id, cache)| *id >= m.max(n) || (primitive && cache.points().len() > 1))
            {
                return false;
            }
            slots.extend(h.single.iter().map(|&(id, _)| (pair, id as u64)));
        }
        (2, 2) => slots.extend(h.order.iter().map(|&id| (pair, u64::from(id)))),
        _ => {
            if h.multiple.iter().any(|&((i, j), _)| i >= m || j >= n) {
                return false;
            }
            slots.extend(
                h.multiple
                    .iter()
                    .map(|&((i, j), _)| (pair, ((i as u64) << 32) | j as u64)),
            );
        }
    }
    slots.len() > before
}

fn write_manifold_order(
    w: &mut Writer,
    system: &System,
    tag: [u8; 4],
    mut children: std::collections::BTreeSet<ManifoldSlot>,
) -> Option<()> {
    let slots: Vec<_> = system
        .sweep
        .manifold_order
        .iter()
        .copied()
        .filter_map(|(pair, id)| Some((current_dispatch_key(system, pair)?, id)))
        .filter(|slot| children.remove(slot))
        .collect();
    // If a mesh edit introduced a new child, no complete ordering exists.
    // Keep MD01 only and use the normal legacy expansion during replay.
    if slots.is_empty() || !children.is_empty() {
        return Some(());
    }
    for byte in tag {
        w.u8(byte)?;
    }
    w.usize(slots.len())?;
    for ((a, b), id) in slots {
        w.usize(a)?;
        w.usize(b)?;
        if tag == WIDE_MANIFOLD_ORDER_TAG {
            // The mesh size limit keeps both face indices below 2^16.
            w.i64(i64::try_from(id).ok()?)?;
        } else {
            w.u8(u8::try_from(id).ok()?)?;
        }
    }
    Some(())
}

fn read_manifold_order(r: &mut Reader<'_>, system: &mut System, tag: [u8; 4]) -> Option<()> {
    let wide = tag == WIDE_MANIFOLD_ORDER_TAG;
    let count = r.count(if wide { 16 } else { 9 })?;
    let pairs = &system.sweep.dispatch_order;
    if count == 0
        || count < pairs.len()
        || !system.sweep.manifold_order.is_empty()
        || manifold_tag(system, pairs) != tag
    {
        return None;
    }
    let mut children = std::collections::BTreeSet::new();
    for &pair in pairs {
        if !allocated_children(system, pair, &mut children) || children.len() > count {
            return None;
        }
    }
    if count != children.len() {
        return None;
    }
    let order = &mut system.sweep.manifold_order;
    order.try_reserve_exact(count).ok()?;
    for _ in 0..count {
        let pair = (r.usize()?, r.usize()?);
        let id = if wide {
            u64::try_from(r.i64()?).ok()?
        } else {
            u64::from(r.u8()?)
        };
        if !children.remove(&(pair, id)) {
            return None;
        }
        order.push((pair, id));
    }
    Some(())
}

// Preorder keeps each branch's child order. Only leaf bounds are stored,
// since restore reconstructs the union at each internal node.
fn write_mesh_tree(w: &mut Writer, system: &System) -> Option<()> {
    let Some(tree) = system
        .sweep
        .mesh_tree
        .as_ref()
        .filter(|t| t.compatible(&system.bodies) || t.can_extend(&system.bodies))
    else {
        return Some(());
    };
    // MT02 adds the positions of fixed/fixed proxies in the global cache.
    // Recompute positions after body edits that remove either type of pair.
    let fixed = tree.retained_fixed_slots(&system.bodies, &system.sweep.mesh_order);
    // MT03 stores only the pre-existing tree. Appended bodies have
    // not been inserted yet and must be queried in order on the next step.
    // MT04 uses compact leaf indices in the snapshot, while the pair
    // and filter records continue to use logical body IDs. The collider
    // prefix is implicit, even if more colliders await insertion.
    let tag = if system
        .bodies
        .iter()
        .any(|body| MeshTree::order_faces(body) == 0)
    {
        SPARSE_MESH_TREE_TAG
    } else if tree.leaf_count() < system.bodies.len() {
        PARTIAL_MESH_TREE_TAG
    } else if fixed.is_empty() {
        MESH_TREE_TAG
    } else {
        FIXED_MESH_TREE_TAG
    };
    let (path, nodes) = tree.snapshot();
    for byte in tag {
        w.u8(byte)?;
    }
    w.usize(path as usize)?;
    w.usize(tree.cleanup)?;
    w.usize(nodes.len())?;
    for node in nodes {
        w.bool(node.is_some())?;
        if let Some((id, bounds)) = node {
            w.usize(id)?;
            w.vec3(bounds.min)?;
            w.vec3(bounds.max)?;
        }
    }
    if tag != MESH_TREE_TAG {
        w.usize(fixed.len())?;
        for (index, a, b) in fixed {
            w.usize(index)?;
            w.usize(a)?;
            w.usize(b)?;
        }
    }
    // BM01 holds current filters. A pending change must still be detected
    // at the next broadphase pass, including changes on unmoved fixed leaves.
    if !tree.filters.is_empty() && tree.filters.len() != tree.leaf_count() {
        return None;
    }
    let pending = tree
        .body_ids
        .iter()
        .copied()
        .zip(tree.filters.iter().copied())
        .filter(|&(id, _)| tree.filter_changed(id, &system.bodies[id]));
    let count = pending.clone().count();
    if count != 0 {
        for byte in MESH_FILTER_TAG {
            w.u8(byte)?;
        }
        w.usize(count)?;
        for (id, (family, mask)) in pending {
            write_filter(w, (id, family, mask))?;
        }
    }
    if tree.filter_edits.len() > MeshTree::MAX_FILTER_EDITS {
        return None;
    }
    // Preserve even one setter. A second call after restore must
    // follow it, including when it undoes the first change.
    if !tree.filter_edits.is_empty() {
        for byte in MESH_FILTER_EDITS_TAG {
            w.u8(byte)?;
        }
        w.usize(tree.filter_edits.len())?;
        for &entry in &tree.filter_edits {
            tree.leaf_index(entry.0)?;
            write_filter(w, entry)?;
        }
    }
    // Binding ranks describe the committed tree, before any queued edits
    // or newly appended bodies are processed. Omission means body ID order.
    if !tree.binding_ranks.is_empty() {
        validate_binding_ranks(tree)?;
        for byte in MESH_BINDING_TAG {
            w.u8(byte)?;
        }
        w.usize(tree.binding_ranks.len())?;
        for &rank in &tree.binding_ranks {
            w.usize(rank)?;
        }
    }
    Some(())
}

fn validate_binding_ranks(tree: &MeshTree) -> Option<()> {
    let count = tree.leaf_count();
    if tree.binding_ranks.len() != count || tree.binding_ranks.iter().copied().eq(0..count) {
        return None;
    }
    let mut seen = vec![false; count];
    for &rank in &tree.binding_ranks {
        if std::mem::replace(seen.get_mut(rank)?, true) {
            return None;
        }
    }
    Some(())
}

fn read_mesh_bindings(r: &mut Reader<'_>, system: &mut System) -> Option<()> {
    let tree = system.sweep.mesh_tree.as_mut()?;
    let count = r.count(4)?;
    if count != tree.leaf_count() {
        return None;
    }
    tree.binding_ranks.try_reserve_exact(count).ok()?;
    for _ in 0..count {
        tree.binding_ranks.push(r.usize()?);
    }
    validate_binding_ranks(tree)
}

fn write_filter(w: &mut Writer, (id, family, mask): (usize, u8, u16)) -> Option<()> {
    if family >= 16 {
        return None;
    }
    w.usize(id)?;
    w.u8(family)?;
    for byte in mask.to_le_bytes() {
        w.u8(byte)?;
    }
    Some(())
}

fn read_mesh_filter_edits(r: &mut Reader<'_>, system: &mut System) -> Option<()> {
    let tree = system.sweep.mesh_tree.as_mut()?;
    let count = r.count(4 + 1 + 2)?;
    if !(1..=MeshTree::MAX_FILTER_EDITS).contains(&count) {
        return None;
    }
    tree.filter_edits.try_reserve_exact(count).ok()?;
    for _ in 0..count {
        let id = r.usize()?;
        let family = r.u8()?;
        let mask = u16::from_le_bytes([r.u8()?, r.u8()?]);
        if tree.leaf_index(id).is_none() || family >= 16 {
            return None;
        }
        tree.filter_edits.push((id, family, mask));
    }
    Some(())
}

fn read_mesh_filters(r: &mut Reader<'_>, system: &mut System) -> Option<()> {
    let tree = system.sweep.mesh_tree.as_mut()?;
    let count = r.count(4 + 1 + 2)?;
    if count == 0 || count > tree.filters.len() {
        return None;
    }
    let mut previous = None;
    for _ in 0..count {
        let id = r.usize()?;
        let family = r.u8()?;
        let mask = u16::from_le_bytes([r.u8()?, r.u8()?]);
        let leaf = tree.leaf_index(id)?;
        let filter = tree.filters.get_mut(leaf)?;
        if previous.is_some_and(|last| last >= id) || family >= 16 || *filter == (family, mask) {
            return None;
        }
        *filter = (family, mask);
        previous = Some(id);
    }
    let prefix = system.bodies.get(..=*tree.body_ids.last()?)?;
    MeshTree::supports_filters(prefix, &tree.filters).then_some(())
}

fn read_fixed_slots(
    r: &mut Reader<'_>,
    system: &System,
    tree: &mut MeshTree,
    allow_empty: bool,
) -> Option<()> {
    let count = r.count(3 * 4)?;
    let bodies = &system.bodies;
    let fixed = tree.body_ids.iter().filter(|&&id| bodies[id].fixed).count() as u64;
    if (!allow_empty && count == 0)
        || count > MeshTree::MAX_FIXED_SLOTS
        || count as u64 > fixed * fixed.saturating_sub(1) / 2
    {
        return None;
    }
    let total = system.sweep.mesh_order.len().checked_add(count)?;
    let mut seen = std::collections::BTreeSet::new();
    let mut previous = None;
    tree.fixed_slots.try_reserve_exact(count).ok()?;
    for _ in 0..count {
        let index = r.usize()?;
        let a = r.usize()?;
        let b = r.usize()?;
        // Family changes do not immediately evict a cached proxy. Its
        // position matters until the normal cleanup pass reaches it.
        if index >= total
            || previous.is_some_and(|prev| index <= prev)
            || a >= b
            || tree.leaf_index(a).is_none()
            || tree.leaf_index(b).is_none()
            || !bodies.get(a)?.fixed
            || !bodies.get(b)?.fixed
            || (bodies[a].mesh.is_none()
                && bodies[b].mesh.is_none()
                && !MeshTree::direct_pair(&bodies[a], &bodies[b]))
            || !seen.insert((a, b))
        {
            return None;
        }
        tree.fixed_slots.push((index, a, b));
        previous = Some(index);
    }
    Some(())
}

fn read_mesh_tree(r: &mut Reader<'_>, system: &mut System, tag: [u8; 4]) -> Option<()> {
    if system.sweep.mesh_tree.is_some() {
        return None;
    }
    let path = u32::try_from(r.usize()?).ok()?;
    let cleanup = r.usize()?;
    // Each node has one tag byte. More than half are leaves, with one
    // body index and six f64 coordinates each. A full binary tree has
    // exactly 2 * leaf_count - 1 nodes, including in a partial checkpoint.
    let count = r.count(1 + (4 + 6 * 8) / 2)?;
    let leaves = count / 2 + 1;
    let colliders = system
        .bodies
        .iter()
        .enumerate()
        .filter_map(|(id, body)| (MeshTree::order_faces(body) > 0).then_some(id));
    let total = colliders.clone().count();
    let sparse = total < system.bodies.len();
    let partial = leaves < total;
    if count.is_multiple_of(2)
        || leaves < 2
        || leaves > total
        || sparse != (tag == SPARSE_MESH_TREE_TAG)
        || (!sparse && partial != (tag == PARTIAL_MESH_TREE_TAG))
    {
        return None;
    }
    // The cleanup cursor may predate edits that removed proxy slots, but
    // it cannot point past the pair capacity of the original tree.
    let n = leaves as u64;
    if cleanup as u64 >= n * (n - 1) / 2 {
        return None;
    }
    let mut nodes = Vec::new();
    nodes.try_reserve_exact(count).ok()?;
    for _ in 0..count {
        nodes.push(if r.bool()? {
            Some((
                r.usize()?,
                Aabb {
                    min: r.vec3()?,
                    max: r.vec3()?,
                },
            ))
        } else {
            None
        });
    }
    let mut tree = MeshTree::restore(path, nodes)?;
    tree.cleanup = cleanup;
    if sparse {
        tree.body_ids.clear();
        tree.body_ids.extend(colliders.take(leaves));
    }
    // Dispatch and manifold slots are subsets of the validated proxy
    // records. Child histories can also reference inactive pairs.
    if partial {
        if !tree.can_extend(&system.bodies)
            || system
                .sweep
                .mesh_order
                .iter()
                .chain(system.child_pairs.keys())
                .any(|&(a, b)| tree.leaf_index(a).is_none() || tree.leaf_index(b).is_none())
        {
            return None;
        }
    } else if !tree.compatible(&system.bodies) {
        return None;
    }
    if tag != MESH_TREE_TAG {
        read_fixed_slots(r, system, &mut tree, partial || sparse)?;
    }
    // MT01–04 alone mean all leaf filters are current. Appended bodies
    // do not have old proxies and cannot be referenced by MF01.
    tree.filters = tree
        .body_ids
        .iter()
        .map(|&id| {
            let b = &system.bodies[id];
            (b.family, b.partners())
        })
        .collect();
    system.sweep.mesh_tree = Some(tree);
    Some(())
}

impl Body {
    // MO01 stores only deviations from legacy body defaults. A disabled
    // limiter still remembers its thresholds for later reactivation.
    fn motion_flags(&self) -> u8 {
        u8::from(self.limit_speed)
            | (u8::from(!self.use_gyro_torque) << 1)
            | (u8::from(self.max_linear_speed != 0.5) << 2)
            | (u8::from(self.max_angular_speed != std::f32::consts::TAU) << 3)
    }

    fn read_motion(r: &mut Reader<'_>, body: &mut Body) -> Option<()> {
        let flags = r.u8()?;
        if !(1..=0x0f).contains(&flags) {
            return None;
        }
        body.limit_speed = flags & 1 != 0;
        body.use_gyro_torque = flags & 2 == 0;
        for (bit, field) in [
            (4, &mut body.max_linear_speed),
            (8, &mut body.max_angular_speed),
        ] {
            if flags & bit != 0 {
                *field = f32::from_le_bytes([r.u8()?, r.u8()?, r.u8()?, r.u8()?]);
                if !field.is_finite() || *field < 0. {
                    return None;
                }
            }
        }
        (body.motion_flags() == flags).then_some(())
    }

    fn has_contact_overrides(&self) -> bool {
        self.family != 0
            || self.mask != u16::MAX
            || self.material != Material::default()
            || self.resistance.rolling != 0.
            || self.resistance.spinning != 0.
            || self.compliance != ContactCompliance::default()
            || self.cohesion_impulse != 0.
            || self.collision_envelope != 0.
            || self.mesh_box_margin != 0.
            || self.mesh_cylinder_margin != 0.
    }

    fn write_contact(&self, w: &mut Writer) -> Option<()> {
        w.u8(self.family)?;
        for byte in self.mask.to_le_bytes() {
            w.u8(byte)?;
        }
        let m = self.material;
        // The low four BM01 flags retain their original meaning. Only
        // positive rolling and spinning lengths need an extra field.
        if !self.resistance.valid()
            || !self.compliance.valid()
            || !nonnegative(self.collision_envelope)
            || !self.valid_mesh_box_margin(self.mesh_box_margin)
            || !self.valid_mesh_cylinder_margin(self.mesh_cylinder_margin)
        {
            return None;
        }
        let fields = [
            m.friction,
            m.restitution,
            m.stiffness,
            m.damping,
            (self.resistance.rolling != 0.).then_some(self.resistance.rolling),
            (self.resistance.spinning != 0.).then_some(self.resistance.spinning),
        ];
        let mut flags = 0;
        for (bit, field) in fields.iter().enumerate() {
            flags |= u8::from(field.is_some()) << bit;
        }
        // BM01 bit 6 appends a mask for compliance, envelope and shape rounding.
        // Older records (including resistance) retain their exact layout.
        let c = self.compliance;
        let values = [
            c.normal,
            c.tangential,
            c.rolling,
            c.spinning,
            c.damping,
            self.collision_envelope,
            self.mesh_box_margin,
            self.mesh_cylinder_margin,
        ];
        let mut mask = 0;
        for (bit, &value) in values.iter().enumerate() {
            mask |= u8::from(value != 0.) << bit;
        }
        // Bit 7 appends the cohesion impulse after the masked values.
        flags |= u8::from(mask != 0) << 6;
        flags |= u8::from(self.cohesion_impulse != 0.) << 7;
        w.u8(flags)?;
        for value in fields.into_iter().flatten() {
            w.f64(value)?;
        }
        if mask != 0 {
            w.u8(mask)?;
            for value in values.into_iter().filter(|&v| v != 0.) {
                w.f64(value)?;
            }
        }
        if self.cohesion_impulse != 0. {
            w.f64(self.cohesion_impulse)?;
        }
        Some(())
    }

    fn read_contact(&mut self, r: &mut Reader<'_>) -> Option<()> {
        self.family = r.u8()?;
        self.mask = u16::from_le_bytes([r.u8()?, r.u8()?]);
        let flags = r.u8()?;
        let m = &mut self.material;
        let fields = [
            &mut m.friction,
            &mut m.restitution,
            &mut m.stiffness,
            &mut m.damping,
        ];
        for (bit, field) in fields.into_iter().enumerate() {
            if flags & (1 << bit) != 0 {
                *field = Some(r.f64()?);
            }
        }
        for (flag, field) in [
            (0x10, &mut self.resistance.rolling),
            (0x20, &mut self.resistance.spinning),
        ] {
            if flags & flag != 0 {
                *field = r.f64()?;
                if *field <= 0. {
                    return None;
                }
            }
        }
        if flags & 0x40 != 0 {
            let mask = r.u8()?;
            if mask == 0 {
                return None;
            }
            let c = &mut self.compliance;
            let fields = [
                &mut c.normal,
                &mut c.tangential,
                &mut c.rolling,
                &mut c.spinning,
                &mut c.damping,
                &mut self.collision_envelope,
                &mut self.mesh_box_margin,
                &mut self.mesh_cylinder_margin,
            ];
            for (bit, field) in fields.into_iter().enumerate() {
                if mask & (1 << bit) != 0 {
                    *field = r.f64()?;
                    if *field <= 0. {
                        return None;
                    }
                }
            }
        }
        if flags & 0x80 != 0 {
            self.cohesion_impulse = r.f64()?;
            // Zero is encoded by omission. Body validation also checks
            // that a positive impulse remains positive and finite as f32.
            if self.cohesion_impulse <= 0. {
                return None;
            }
        }
        self.validate().ok()?;
        self.has_contact_overrides().then_some(())
    }

    fn write(&self, w: &mut Writer) -> Option<()> {
        if !nonnegative(self.mesh_sweep_radius)
            || (self.mesh_sweep_radius != 0. && self.mesh.is_none())
        {
            return None;
        }
        w.f64(self.mass)?;
        w.vec3(self.position)?;
        w.vec3(self.velocity)?;
        w.quat(self.orientation)?;
        w.vec3(self.angular_velocity)?;
        w.vec3(self.inertia)?;
        w.bool(self.fixed)?;
        w.f64(self.radius)?;
        // Tags 0 and 1 retain the original one-byte cuboid flag.
        match (&self.cuboid, &self.capsule, &self.cylinder, &self.mesh) {
            (None, None, None, None) => w.u8(0)?,
            (Some(shape), None, None, None) if self.radius == 0.0 => {
                w.u8(1)?;
                w.vec3(shape.lengths())?;
            }
            (None, Some(shape), None, None) if self.radius == 0.0 => {
                w.u8(2)?;
                w.f64(shape.radius())?;
                w.f64(shape.height())?;
            }
            (None, None, Some(shape), None) if self.radius == 0.0 => {
                w.u8(3)?;
                w.f64(shape.radius())?;
                w.f64(shape.height())?;
            }
            (None, None, None, Some(mesh)) if self.radius == 0.0 => {
                // Keep the original mesh layout for zero-thickness surfaces.
                if self.mesh_sweep_radius == 0. {
                    w.u8(4)?;
                } else {
                    w.u8(5)?;
                    w.f64(self.mesh_sweep_radius)?;
                }
                write_mesh(w, mesh)?;
            }
            _ => return None,
        }
        w.vec3(self.force)?;
        w.vec3(self.torque)
    }

    fn read(r: &mut Reader<'_>) -> Option<Self> {
        let mut body = Self::new(r.f64()?, r.vec3()?).ok()?;
        // A record stores only nonzero envelopes: absent means zero.
        body.collision_envelope = 0.;
        body.velocity = r.vec3()?;
        body.orientation = r.quat()?;
        body.angular_velocity = r.vec3()?;
        body.inertia = r.vec3()?;
        body.fixed = r.bool()?;
        body.radius = r.f64()?;
        match r.u8()? {
            0 => {}
            1 if body.radius == 0.0 => body.cuboid = Some(Cuboid::new(r.vec3()?)?),
            2 if body.radius == 0.0 => body.capsule = Some(Capsule::new(r.f64()?, r.f64()?)?),
            3 if body.radius == 0.0 => body.cylinder = Some(Cylinder::new(r.f64()?, r.f64()?)?),
            4 if body.radius == 0.0 => body.mesh = Some(read_mesh(r)?),
            5 if body.radius == 0.0 => {
                body.mesh_sweep_radius = r.f64()?;
                if body.mesh_sweep_radius <= 0. {
                    return None;
                }
                body.mesh = Some(read_mesh(r)?);
            }
            _ => return None,
        }
        body.force = r.vec3()?;
        body.torque = r.vec3()?;
        body.validate().ok()?;
        Some(body)
    }
}

impl System {
    fn needs_motor_refresh(&self) -> bool {
        self.nsc.is_some()
            && self
                .joints
                .iter()
                .any(|joint| matches!(joint, Joint::Drive(drive) if drive.stale_residual()))
    }

    /// Capture the committed system, including pending loads, accumulator slots, winding history
    /// and the last drive reactions. Persistent loads, bushing plastic
    /// offsets, NSC and SMC settings, body materials, collision filters and hydraulic
    /// mounts, wheel mounts, tire curves, collision meshes, mesh contact mode, mesh pair dispatch
    /// order, mesh tree topology and bounds, child pair order and manifolds, rigid terrain,
    /// spring force laws, speed limits and gyroscopic torque settings are preserved.
    /// Jacobi settings persist even when another solver is selected.
    /// A retained quaternion survives a spin edit. Only a derivative that
    /// agrees with the current pose and spin is saved.
    /// The shafts of the system are saved with their links, constraints and last reactions.
    /// Returns None for an invalid state, with sleeping allowed, with compiled quirks, markers or
    /// forces, with a [crate::loads::LoadCustom] (its model is code, which no record holds; a
    /// hydrodynamic load and a [crate::loads::BodyInertiaLoad] have a record) or a
    /// [crate::loads::LoadFunction], with a spring of [System::set_spring_ode], with a finite element mesh, or with a body whose sleep state or thresholds differ
    /// from the defaults.
    pub fn checkpoint(&self) -> Option<Vec<u8>> {
        // As ChBody::SupportsCheckpoint, the format holds no sleep state. Nor does it hold the weights of a system
        // with compiled quirks, nor the markers and forces, nor the shape list of a body.
        if self.compiled_quirks != super::CompiledQuirks::default()
            || self.markers.iter().any(Option::is_some)
            || self.forces.iter().any(Option::is_some)
            || self.custom_loads.iter().any(|load| !load.has_record())
            || !self.load_functions.is_empty()
            || self.mesh_count() != 0
            || self.has_spring_ode()
            || self.sleeping
            || self.bodies.iter().any(|b| b.shapes.is_some())
            || self
                .bodies
                .iter()
                .any(|b| b.sleep != super::Sleep::default())
        {
            return None;
        }
        let mut w = Writer::new(TAG);
        w.f64(self.time)?;
        w.vec3(self.gravity)?;
        w.f64(self.contact_stiffness)?;
        w.f64(self.contact_damping)?;
        w.f64(self.friction)?;
        w.f64(self.slip_speed)?;
        w.u8(match self.joint_solver {
            Solver::Psor => 0,
            Solver::BarzilaiBorwein => 1,
            Solver::BarzilaiBorweinContact => 2,
            Solver::PJacobi => 3,
            Solver::Apgd => 4,
            Solver::ChronoPsor => 5,
            Solver::ChronoBb => 6,
            Solver::Krylov(crate::linear::IterativeLsMethod::Gmres) => 7,
            Solver::Krylov(crate::linear::IterativeLsMethod::Bicgstab) => 8,
            Solver::Krylov(crate::linear::IterativeLsMethod::Minres) => 9,
        })?;
        w.usize(self.bodies.len())?;
        for body in &self.bodies {
            body.write(&mut w)?;
        }
        w.usize(self.springs.len())?;
        for link in &self.springs {
            let spring = &link.geometry;
            w.usize(spring.a)?;
            w.usize(spring.b)?;
            w.vec3(spring.local_a)?;
            w.vec3(spring.local_b)?;
            w.f64(spring.rest_length)?;
            w.f64(spring.stiffness)?;
            w.f64(spring.damping)?;
        }
        w.usize(self.torsion.len())?;
        for link in &self.torsion {
            link.write(&mut w)?;
        }
        w.usize(self.joints.len())?;
        for joint in &self.joints {
            joint.write(&mut w)?;
        }
        w.usize(self.reactions.len())?;
        for &value in &self.reactions {
            w.f64(value)?;
        }
        if !self.loads.is_empty() || !self.bushings.is_empty() {
            for byte in LOAD_TAG {
                w.u8(byte)?;
            }
            w.usize(self.loads.len())?;
            for load in &self.loads {
                load.write(&mut w)?;
            }
            w.usize(self.bushings.len())?;
            for mount in &self.bushings {
                mount.write(&mut w)?;
            }
        }
        if let Some(material) = self.nsc {
            for byte in NSC_TAG {
                w.u8(byte)?;
            }
            w.f64(material.friction)?;
            w.f64(material.restitution)?;
            w.f64(material.bounce_threshold)?;
            w.f64(material.recovery)?;
            w.f64(material.max_recovery_speed)?;
        }
        let overrides = self
            .bodies
            .iter()
            .enumerate()
            .filter(|(_, b)| b.has_contact_overrides());
        let count = overrides.clone().count();
        if count != 0 {
            for byte in BODY_TAG {
                w.u8(byte)?;
            }
            w.usize(count)?;
            for (id, body) in overrides {
                w.usize(id)?;
                body.write_contact(&mut w)?;
            }
        }
        if !self.hydraulics.is_empty() {
            for byte in HYDRAULIC_TAG {
                w.u8(byte)?;
            }
            w.usize(self.hydraulics.len())?;
            for mount in &self.hydraulics {
                mount.write(&mut w)?;
            }
        }
        if !self.hydraulic_samples.is_empty() {
            for byte in HYDRAULIC_SAMPLES_TAG {
                w.u8(byte)?;
            }
            w.usize(self.hydraulic_samples.len())?;
            for sample in &self.hydraulic_samples {
                for &x in sample {
                    w.f64(x)?;
                }
            }
        }
        if !self.wheels.is_empty() {
            for byte in WHEEL_TAG {
                w.u8(byte)?;
            }
            w.usize(self.wheels.len())?;
            for wheel in &self.wheels {
                wheel.write(&mut w)?;
            }
        }
        if !self.wheel_terrain.is_default() {
            for byte in TERRAIN_TAG {
                w.u8(byte)?;
            }
            self.wheel_terrain.write(&mut w)?;
        }
        // Keep the legacy spring geometry and rest length in the base record.
        // Only links with a custom force law need a sparse trailer entry.
        let laws = self
            .springs
            .iter()
            .enumerate()
            .filter_map(|(id, link)| link.law.as_ref().map(|law| (id, law)));
        let count = laws.clone().count();
        if count != 0 {
            for byte in TSDA_TAG {
                w.u8(byte)?;
            }
            w.usize(count)?;
            for (id, law) in laws {
                if law.rest_length != self.springs[id].geometry.rest_length
                    || !law.valid_with_overlap()
                {
                    return None;
                }
                w.usize(id)?;
                write_response(&mut w, &law.spring)?;
                write_response(&mut w, &law.damper)?;
                // Preserve the old 0/1 flag for absent and ordered stops.
                // Tag 2 explicitly opts into overlapping leaf spring stops.
                // Tags 3 and 4 add the bump and rebound stop curves.
                if let Some([min, max]) = law.stops {
                    let curves = u8::from(law.stop_curves.is_some()) * 2;
                    w.u8(curves + if law.stops_overlap() { 2 } else { 1 })?;
                    w.f64(min)?;
                    w.f64(max)?;
                    if let Some([bump, rebound]) = &law.stop_curves {
                        write_curve(&mut w, bump)?;
                        write_curve(&mut w, rebound)?;
                    }
                } else {
                    w.u8(0)?;
                }
                w.f64(law.preload)?;
            }
        }
        if let Some(grid) = &self.scm {
            for byte in SCM_TAG {
                w.u8(byte)?;
            }
            grid.write(&mut w)?;
        }
        // Elastic constants persist even while the Hertz law is disabled.
        let materials = self
            .bodies
            .iter()
            .enumerate()
            .filter(|(_, body)| body.hertz_material != HertzMaterial::default());
        let count = materials.clone().count();
        let hertz = self.smc == Some(Smc::default());
        if hertz || count != 0 {
            for byte in HERTZ_TAG {
                w.u8(byte)?;
            }
            w.bool(hertz)?;
            w.usize(count)?;
            for (id, body) in materials {
                w.usize(id)?;
                w.f64(body.hertz_material.young)?;
                w.f64(body.hertz_material.poisson)?;
            }
        }
        let custom = self.smc.filter(|_| !hertz);
        let coefficients = self
            .bodies
            .iter()
            .enumerate()
            .filter(|(_, b)| b.smc_material != SmcMaterial::default());
        let count = coefficients.clone().count();
        if custom.is_some() || count != 0 {
            for byte in SMC_TAG {
                w.u8(byte)?;
            }
            w.bool(custom.is_some())?;
            if let Some(settings) = custom {
                write_smc(&mut w, settings)?;
            }
            w.usize(count)?;
            for (id, body) in coefficients {
                w.usize(id)?;
                let m = body.smc_material;
                for value in [m.kn, m.kt, m.gn, m.gt, m.adhesion, m.adhesion_dmt] {
                    w.f64(value)?;
                }
            }
        }
        if let Some(law) = self.smc_force {
            for byte in SMC_FORCE_TAG {
                w.u8(byte)?;
            }
            w.u8(match law {
                PhysicalSmcLaw::Hooke => 0,
                PhysicalSmcLaw::Hertz => 1,
            })?;
        }
        // Auto is encoded by omission, even if the system has mesh colliders.
        let mode = match self.mesh_contact_mode {
            MeshContactMode::Auto => None,
            MeshContactMode::Patch => Some(1),
            MeshContactMode::PerTriangle => Some(2),
            MeshContactMode::Scalar => Some(3),
        };
        if let Some(code) = mode {
            for byte in MESH_MODE_TAG {
                w.u8(byte)?;
            }
            w.u8(code)?;
        }
        if self.box_cylinder_faces() {
            for byte in BOX_CYLINDER_TAG {
                w.u8(byte)?;
            }
        }
        let overrides = self
            .bodies
            .iter()
            .enumerate()
            .filter(|(_, b)| b.motion_flags() != 0);
        let count = overrides.clone().count();
        if count != 0 {
            for byte in MOTION_TAG {
                w.u8(byte)?;
            }
            w.usize(count)?;
            for (id, body) in overrides {
                let flags = body.motion_flags();
                w.usize(id)?;
                w.u8(flags)?;
                for (bit, speed) in [(4, body.max_linear_speed), (8, body.max_angular_speed)] {
                    if flags & bit != 0 {
                        for byte in speed.to_le_bytes() {
                            w.u8(byte)?;
                        }
                    }
                }
            }
        }
        let disabled = self
            .bodies
            .iter()
            .enumerate()
            .filter_map(|(id, b)| (!b.collide).then_some(id));
        let count = disabled.clone().count();
        if count != 0 {
            for byte in COLLIDE_TAG {
                w.u8(byte)?;
            }
            w.usize(count)?;
            for id in disabled {
                w.usize(id)?;
            }
        }
        let bodies = self.bodies.iter().enumerate();
        let removed = [
            &bodies
                .filter(|(_, b)| b.removed)
                .map(|(id, _)| id)
                .collect(),
            &self.removed_links.joints,
            &self.removed_links.springs,
            &self.removed_links.torsion,
        ];
        if removed.iter().any(|set| !set.is_empty()) {
            for byte in REMOVED_TAG {
                w.u8(byte)?;
            }
            for set in removed {
                w.usize(set.len())?;
                for &id in set {
                    w.usize(id)?;
                }
            }
        }
        // Omit bodies without slots. Within a body, zero loads still occupy
        // a slot so existing accumulator indices remain valid after restore.
        let populated = self
            .bodies
            .iter()
            .enumerate()
            .filter(|(_, body)| !body.accumulators.is_empty());
        let count = populated.clone().count();
        if count != 0 {
            for byte in ACCUMULATOR_TAG {
                w.u8(byte)?;
            }
            w.usize(count)?;
            for (id, body) in populated {
                if body.accumulators.len() > Body::MAX_ACCUMULATORS {
                    return None;
                }
                w.usize(id)?;
                w.usize(body.accumulators.len())?;
                for slot in &body.accumulators {
                    w.vec3(slot.force)?;
                    w.vec3(slot.torque)?;
                }
            }
        }
        // Either world acceleration can be zero independently, e.g. in free fall.
        let accelerated = self.bodies.iter().enumerate().filter_map(|(id, body)| {
            let mask = u8::from(body.acceleration != Vec3::ZERO)
                | (u8::from(body.angular_acceleration != Vec3::ZERO) << 1);
            (mask != 0).then_some((id, mask, body))
        });
        let count = accelerated.clone().count();
        if count != 0 {
            for byte in ACCELERATION_TAG {
                w.u8(byte)?;
            }
            w.usize(count)?;
            for (id, mask, body) in accelerated {
                w.usize(id)?;
                w.u8(mask)?;
                if mask & 1 != 0 {
                    w.vec3(body.acceleration)?;
                }
                if mask & 2 != 0 {
                    w.vec3(body.angular_acceleration)?;
                }
            }
        }
        // World reference motion follows from the COM state and this rigid offset.
        let references = self
            .bodies
            .iter()
            .enumerate()
            .filter(|(_, body)| body.reference_to_com != Frame::IDENTITY);
        let count = references.clone().count();
        if count != 0 {
            for byte in REFERENCE_TAG {
                w.u8(byte)?;
            }
            w.usize(count)?;
            for (id, body) in references {
                w.usize(id)?;
                w.vec3(body.reference_to_com.position)?;
                w.quat(body.reference_to_com.rotation)?;
            }
        }
        // Only shapes that Bullet holds in a compound.
        let compounds = self
            .bodies
            .iter()
            .enumerate()
            .filter_map(|(id, body)| Some((id, body.compound?)));
        let count = compounds.clone().count();
        if count != 0 {
            for byte in COMPOUND_TAG {
                w.u8(byte)?;
            }
            w.usize(count)?;
            for (id, frame) in compounds {
                w.usize(id)?;
                w.vec3(frame.position)?;
                w.quat(frame.rotation)?;
            }
        }
        // Reconstructing qdot from angular velocity can change the last bits
        // of slip velocity. Keep valid pairs in the original QD01 layout.
        let rotations = self.bodies.iter().enumerate().filter_map(|(id, body)| {
            let (q, d) = body.retained_rotation()?;
            Some((id, (q, d?)))
        });
        let count = rotations.clone().count();
        if count != 0 {
            for byte in ROTATION_STATE_TAG {
                w.u8(byte)?;
            }
            w.usize(count)?;
            for (id, (q, qdot)) in rotations {
                w.usize(id)?;
                w.quat(q)?;
                w.quat(qdot)?;
            }
        }
        // A spin edit leaves the pose available for IntStateIncrement.
        // Do not synthesize a derivative or serialize an obsolete one.
        let poses = self.bodies.iter().enumerate().filter_map(|(id, body)| {
            let (q, d) = body.retained_rotation()?;
            d.is_none().then_some((id, q))
        });
        let count = poses.clone().count();
        if count != 0 {
            for byte in ROTATION_POSE_TAG {
                w.u8(byte)?;
            }
            w.usize(count)?;
            for (id, q) in poses {
                w.usize(id)?;
                w.quat(q)?;
            }
        }
        // Pose-only scatter preserves q_dtdt, including the component along
        // q which cannot be recovered from angular acceleration alone.
        let retained = self
            .bodies
            .iter()
            .enumerate()
            .filter_map(|(id, body)| Some((id, body.retained_qddot()?)));
        let count = retained.clone().count();
        if count != 0 {
            for byte in SCATTER_QDDOT_TAG {
                w.u8(byte)?;
            }
            w.usize(count)?;
            for (id, dd) in retained {
                w.usize(id)?;
                w.quat(dd)?;
            }
        }
        write_child_history(&mut w, self)?;
        write_dispatch_history(&mut w, self, SINGLE_CHILD_TAG)?;
        write_dispatch_history(&mut w, self, MULTIPLE_CHILD_TAG)?;
        write_dispatch_history(&mut w, self, PRIMITIVE_CHILD_TAG)?;
        write_mesh_order(&mut w, self)?;
        write_mesh_tree(&mut w, self)?;
        write_direct_history(&mut w, self)?;
        write_motor_work(&mut w, self)?;
        write_contact_work(&mut w, self)?;
        write_sweep(&mut w, PJACOBI_TAG, self.jacobi_settings())?;
        let apgd = self.apgd_settings();
        if apgd != Apgd::default() {
            for byte in APGD_TAG {
                w.u8(byte)?;
            }
            w.usize(apgd.max_iterations)?;
            w.f64(apgd.tolerance)?;
        }
        write_sweep(&mut w, CHRONO_PSOR_TAG, self.chrono_psor_settings())?;
        if let Some(speed) = self.max_penetration_recovery_speed() {
            for byte in RECOVERY_TAG {
                w.u8(byte)?;
            }
            w.f64(speed)?;
        }
        let bb = self.bb_contact_settings();
        if bb != super::BbContactSettings::default() {
            for byte in BB_CONTACT_TAG {
                w.u8(byte)?;
            }
            w.usize(bb.max_iterations)?;
            w.bool(bb.record_violation)?;
        }
        if !self.link_loads.is_empty() {
            for byte in LINK_LOAD_TAG {
                w.u8(byte)?;
            }
            w.usize(self.link_loads.len())?;
            for load in &self.link_loads {
                load.write(&mut w)?;
            }
        }
        if !self.custom_loads.is_empty() {
            // A section of hydrodynamic loads alone has no kind in front of each record.
            let mixed = !self.custom_loads.iter().all(|load| load.is_hydrodynamic());
            for byte in if mixed {
                CUSTOM_LOAD_TAG
            } else {
                HYDRODYNAMIC_TAG
            } {
                w.u8(byte)?;
            }
            w.usize(self.custom_loads.len())?;
            for load in &self.custom_loads {
                if mixed {
                    w.bool(load.is_hydrodynamic())?;
                }
                load.write(&mut w)?;
            }
        }
        if !self.feeders.is_empty() {
            for byte in FEEDER_TAG {
                w.u8(byte)?;
            }
            w.usize(self.feeders.len())?;
            for feeder in &self.feeders {
                feeder.write(&mut w)?;
            }
        }
        if self.contact_stiff() {
            for byte in STIFF_CONTACTS_TAG {
                w.u8(byte)?;
            }
        }
        if let Some(tree) = &self.proximity.tree {
            for byte in PROXIMITY_TAG {
                w.u8(byte)?;
            }
            StaleTree::of(tree).write(&mut w)?;
            for list in [&self.proximity.moving, &self.proximity.pairs] {
                w.usize(list.len())?;
                for &(a, b) in list {
                    w.usize(a)?;
                    w.usize(b)?;
                }
            }
        }
        if self.timestepper != crate::timestepper::Type::default() {
            for byte in TIMESTEPPER_TAG {
                w.u8(byte)?;
            }
            w.u8(self.timestepper.id() as u8)?;
        }
        if let Some(stepper) = &self.implicit {
            for byte in IMPLICIT_TAG {
                w.u8(byte)?;
            }
            stepper.write(&mut w)?;
        }
        if !self.name.is_empty() || self.threads != [1; 3] {
            for byte in SETTINGS_TAG {
                w.u8(byte)?;
            }
            w.bytes(self.name.as_bytes())?;
            for count in self.threads {
                w.usize(count as usize)?;
            }
        }
        // The identifier is not stored: a restored body is a new object, as after a C++ archive.
        let named = self
            .bodies
            .iter()
            .enumerate()
            .filter(|(_, b)| b.tag() != -1 || b.info.has_name());
        let count = named.clone().count();
        if count != 0 {
            for byte in OBJECT_TAG {
                w.u8(byte)?;
            }
            w.usize(count)?;
            for (id, body) in named {
                w.usize(id)?;
                w.i64(body.tag().into())?;
                w.bool(body.info.has_name())?;
                if body.info.has_name() {
                    w.bytes(body.name().as_bytes())?;
                }
            }
        }
        if let Some(items) = &self.shafts {
            for byte in SHAFTS_TAG {
                w.u8(byte)?;
            }
            items.write(&mut w, self)?;
        }
        // Only stale motor commands need this bit. Do not serialize contact
        // reports or change the existing layout for contact-free snapshots.
        if self.previous_nsc_contact && self.needs_motor_refresh() {
            for byte in MOTOR_REFRESH_TAG {
                w.u8(byte)?;
            }
        }
        let bytes = w.finish();
        // Use the same validation for both directions, including references
        // in public joint definitions which may have been edited since stepping.
        let restored = Self::from_checkpoint(&bytes)?;
        if RawHistory::of(&restored) == RawHistory::of(self) {
            return Some(bytes);
        }
        let mut r = Reader::new(&bytes, TAG)?;
        let mut w = Writer::new(TAG);
        while !r.done() {
            w.u8(r.u8()?)?;
        }
        for byte in RAW_HISTORY_TAG {
            w.u8(byte)?;
        }
        RawHistory::of(self).write(&mut w)?;
        let bytes = w.finish();
        let restored = Self::from_checkpoint(&bytes)?;
        (RawHistory::of(&restored) == RawHistory::of(self)).then_some(bytes)
    }

    /// Restore an independent system from a complete rigid checkpoint. Invalid,
    /// truncated or trailing data fails without changing any existing system.
    pub fn from_checkpoint(bytes: &[u8]) -> Option<Self> {
        let mut r = Reader::new(bytes, TAG)?;
        let time = r.f64()?;
        let mut system = Self::new(r.vec3()?);
        // A record without the mesh mode tag is in the automatic mode, and one without the NSC or SMC section uses
        // the linear penalty law.
        system.mesh_contact_mode = MeshContactMode::Auto;
        system.set_spring_damper();
        system.time = time;
        system.contact_stiffness = r.f64()?;
        system.contact_damping = r.f64()?;
        if !nonnegative(time)
            || !nonnegative(system.contact_stiffness)
            || !nonnegative(system.contact_damping)
            || !system.set_friction(r.f64()?, r.f64()?)
        {
            return None;
        }
        system.joint_solver = match r.u8()? {
            0 => Solver::Psor,
            1 => Solver::BarzilaiBorwein,
            2 => Solver::BarzilaiBorweinContact,
            3 => Solver::PJacobi,
            4 => Solver::Apgd,
            5 => Solver::ChronoPsor,
            6 => Solver::ChronoBb,
            7 => Solver::Krylov(crate::linear::IterativeLsMethod::Gmres),
            8 => Solver::Krylov(crate::linear::IterativeLsMethod::Bicgstab),
            9 => Solver::Krylov(crate::linear::IterativeLsMethod::Minres),
            _ => return None,
        };

        // Check counts against the remaining bytes and grow only for
        // successfully decoded records. A body has at least 24 scalars, a flag and a shape tag.
        for _ in 0..r.count(24 * 8 + 2)? {
            system.add_body(Body::read(&mut r)?);
        }
        for _ in 0..r.count(9 * 8 + 2 * 4)? {
            system
                .add_link(Spring {
                    a: r.usize()?,
                    b: r.usize()?,
                    local_a: r.vec3()?,
                    local_b: r.vec3()?,
                    rest_length: r.f64()?,
                    stiffness: r.f64()?,
                    damping: r.f64()?,
                })
                .ok()?;
        }
        for _ in 0..r.count(120)? {
            system.torsion.push(Link::read(&mut r, &system.bodies)?);
        }
        for _ in 0..r.count(18)? {
            system.joints.push(Joint::read(&mut r, &system.bodies)?);
        }
        // The record holds no order across the link lists: the springs and torsion links come after the joints.
        system.link_order.clear();
        // A user may have appended new joints since the last successful step.
        let count = r.count(8)?;
        if count > system.joints.len() {
            return None;
        }
        for joint in &system.joints[..count] {
            let value = r.f64()?;
            if value != 0.0 && !matches!(joint, Joint::Drive(_)) {
                return None;
            }
            system.reactions.push(value);
        }
        let mut sections = [
            LOAD_TAG,
            NSC_TAG,
            BODY_TAG,
            HYDRAULIC_TAG,
            HYDRAULIC_SAMPLES_TAG,
            WHEEL_TAG,
            TERRAIN_TAG,
            TSDA_TAG,
            SCM_TAG,
            HERTZ_TAG,
            SMC_TAG,
            SMC_FORCE_TAG,
            MESH_MODE_TAG,
            BOX_CYLINDER_TAG,
            MOTION_TAG,
            COLLIDE_TAG,
            REMOVED_TAG,
            ACCUMULATOR_TAG,
            ACCELERATION_TAG,
            REFERENCE_TAG,
            COMPOUND_TAG,
            ROTATION_STATE_TAG,
            ROTATION_POSE_TAG,
            SCATTER_QDDOT_TAG,
            CHILD_PAIRS_TAG,
            CHILD_MANIFOLDS_TAG,
            SINGLE_CHILD_TAG,
            MULTIPLE_CHILD_TAG,
            PRIMITIVE_CHILD_TAG,
            MESH_ORDER_TAG,
            MOVING_MESH_ORDER_TAG,
            COMPOUND_MESH_ORDER_TAG,
            LARGE_MESH_ORDER_TAG,
            DISPATCH_ORDER_TAG,
            MANIFOLD_ORDER_TAG,
            WIDE_MANIFOLD_ORDER_TAG,
            MESH_TREE_TAG,
            FIXED_MESH_TREE_TAG,
            PARTIAL_MESH_TREE_TAG,
            SPARSE_MESH_TREE_TAG,
            MESH_FILTER_TAG,
            MESH_FILTER_EDITS_TAG,
            MESH_BINDING_TAG,
            DIRECT_PAIR_TAG,
            MOTOR_WORK_TAG,
            CONTACT_WORK_TAG,
            PJACOBI_TAG,
            APGD_TAG,
            CHRONO_PSOR_TAG,
            RECOVERY_TAG,
            BB_CONTACT_TAG,
            LINK_LOAD_TAG,
            HYDRODYNAMIC_TAG,
            CUSTOM_LOAD_TAG,
            FEEDER_TAG,
            STIFF_CONTACTS_TAG,
            PROXIMITY_TAG,
            TIMESTEPPER_TAG,
            IMPLICIT_TAG,
            SETTINGS_TAG,
            OBJECT_TAG,
            SHAFTS_TAG,
            MOTOR_REFRESH_TAG,
            RAW_HISTORY_TAG,
        ]
        .into_iter();
        let mut pending_fixed = std::collections::BTreeSet::new();
        let mut raw_history = false;
        while !r.done() {
            let tag = [r.u8()?, r.u8()?, r.u8()?, r.u8()?];
            // Consume through the matching tag. Sections are optional, but
            // duplicates and out-of-order records are never canonical.
            sections.find(|candidate| *candidate == tag)?;
            match tag {
                PROXIMITY_TAG => {
                    let stale = StaleTree::read(&mut r)?;
                    // The order of the tree and the report each name a pair of distinct leaves once, so neither
                    // holds more than n (n - 1) / 2 pairs for n leaves. Widen before multiplying on Wasm.
                    let leaves = stale.body_ids.len() as u64;
                    let limit = leaves * leaves.saturating_sub(1) / 2;
                    let key = |(a, b): (usize, usize)| (a.min(b), a.max(b));
                    let mut lists = [Vec::new(), Vec::new()];
                    for list in &mut lists {
                        let count = r.count(8)?;
                        if count as u64 > limit {
                            return None;
                        }
                        list.try_reserve_exact(count).ok()?;
                        let mut seen = std::collections::BTreeSet::new();
                        for _ in 0..count {
                            let pair = (r.usize()?, r.usize()?);
                            if pair.0 == pair.1 || !seen.insert(key(pair)) {
                                return None;
                            }
                            list.push(pair);
                        }
                    }
                    let [moving, pairs] = lists;
                    let tree = stale.restore(&system.bodies, moving.len())?;
                    // An update reports the pairs of the order and of the fixed slots, each once.
                    let mut held: std::collections::BTreeSet<_> =
                        moving.iter().copied().map(key).collect();
                    let leaf = |&(a, b): &(usize, usize)| {
                        tree.leaf_index(a).is_some() && tree.leaf_index(b).is_some()
                    };
                    if !moving.iter().all(leaf)
                        || !tree
                            .fixed_slots
                            .iter()
                            .all(|&(_, a, b)| held.insert(key((a, b))))
                        || pairs.len() != held.len()
                        || !pairs.iter().all(|&pair| held.contains(&key(pair)))
                    {
                        return None;
                    }
                    system.proximity = super::proximity::Proximities {
                        tree: Some(tree),
                        moving,
                        pairs,
                    };
                }
                LOAD_TAG => {
                    for _ in 0..r.count(BodyLoad::MIN_BYTES)? {
                        system.loads.push(BodyLoad::read(&mut r, &system.bodies)?);
                    }
                    for _ in 0..r.count(Bushing::MIN_BYTES)? {
                        system.bushings.push(Bushing::read(&mut r, &system.bodies)?);
                    }
                    if system.loads.is_empty() && system.bushings.is_empty() {
                        return None;
                    }
                }
                NSC_TAG => {
                    let material = Nsc {
                        friction: r.f64()?,
                        restitution: r.f64()?,
                        bounce_threshold: r.f64()?,
                        recovery: r.f64()?,
                        max_recovery_speed: r.f64()?,
                    };
                    if !material.valid() {
                        return None;
                    }
                    system.nsc = Some(material);
                }
                BODY_TAG => {
                    // Strictly increasing IDs keep the sparse records canonical.
                    // Each starts with a u32 ID, u8 family, u16 mask and u8 flags.
                    let count = r.count(8)?;
                    if count == 0 || count > system.bodies.len() {
                        return None;
                    }
                    let mut previous = None;
                    for _ in 0..count {
                        let id = r.usize()?;
                        if previous.is_some_and(|p| id <= p) {
                            return None;
                        }
                        system.bodies.get_mut(id)?.read_contact(&mut r)?;
                        previous = Some(id);
                    }
                }
                HYDRAULIC_TAG => {
                    let count = r.count(Mount::MIN_BYTES)?;
                    if count == 0 {
                        return None;
                    }
                    for _ in 0..count {
                        system.hydraulics.push(Mount::read(&mut r, &system.bodies)?);
                    }
                }
                HYDRAULIC_SAMPLES_TAG => {
                    let count = r.count(24)?;
                    if count == 0 || count != system.hydraulics.len() {
                        return None;
                    }
                    for m in &system.hydraulics {
                        let sample = [r.f64()?, r.f64()?, r.f64()?];
                        m.actuator
                            .evaluate(m.state, sample[0], sample[1], sample[2])
                            .ok()?;
                        system.hydraulic_samples.push(sample);
                    }
                }
                TERRAIN_TAG => {
                    system.wheel_terrain = Terrain::read(&mut r)?;
                    if system.wheel_terrain.is_default() {
                        return None;
                    }
                }
                TSDA_TAG => {
                    // A u32 spring ID, two tagged linear coefficients or
                    // longer curves, a stops flag and a preload.
                    let count = r.count(4 + 2 * 9 + 1 + 8)?;
                    if count == 0 || count > system.springs.len() {
                        return None;
                    }
                    let mut previous = None;
                    for _ in 0..count {
                        let id = r.usize()?;
                        let link = system.springs.get_mut(id)?;
                        if previous.is_some_and(|p| id <= p)
                            || link.geometry.stiffness != 0.
                            || link.geometry.damping != 0.
                        {
                            return None;
                        }
                        let spring = read_response(&mut r)?;
                        let damper = read_response(&mut r)?;
                        let (stops, stop_curves) = match r.u8()? {
                            0 => (None, None),
                            tag @ 1..=4 => {
                                let [min, max] = [r.f64()?, r.f64()?];
                                if (tag % 2 == 0) != (min > max) {
                                    return None;
                                }
                                let curves = if tag > 2 {
                                    Some([read_curve(&mut r)?, read_curve(&mut r)?])
                                } else {
                                    None
                                };
                                (Some([min, max]), curves)
                            }
                            _ => return None,
                        };
                        let law = ForceLaw {
                            rest_length: link.geometry.rest_length,
                            spring,
                            damper,
                            stops,
                            preload: r.f64()?,
                            stop_curves,
                        };
                        if !law.valid_with_overlap() {
                            return None;
                        }
                        link.law = Some(law);
                        previous = Some(id);
                    }
                }
                SCM_TAG => {
                    if !system.set_scm(Some(crate::scm::Grid::read(&mut r)?)) {
                        return None;
                    }
                }
                HERTZ_TAG => {
                    let enabled = r.bool()?;
                    if enabled {
                        if system.nsc.is_some() {
                            return None;
                        }
                        system.smc = Some(Smc::default());
                    }
                    read_body_overrides(&mut r, &mut system.bodies, enabled, 2 * 8, |r, body| {
                        let material = HertzMaterial {
                            young: r.f64()?,
                            poisson: r.f64()?,
                        };
                        if !material.valid() || material == HertzMaterial::default() {
                            return None;
                        }
                        body.hertz_material = material;
                        Some(())
                    })?;
                }
                SMC_TAG => {
                    let enabled = r.bool()?;
                    if enabled {
                        if system.nsc.is_some() || system.smc.is_some() {
                            return None;
                        }
                        system.smc = Some(read_smc(&mut r)?);
                    }
                    read_body_overrides(&mut r, &mut system.bodies, enabled, 6 * 8, |r, body| {
                        let material = SmcMaterial {
                            kn: r.f64()?,
                            kt: r.f64()?,
                            gn: r.f64()?,
                            gt: r.f64()?,
                            adhesion: r.f64()?,
                            adhesion_dmt: r.f64()?,
                        };
                        if !material.valid() || material == SmcMaterial::default() {
                            return None;
                        }
                        body.smc_material = material;
                        Some(())
                    })?;
                }
                SMC_FORCE_TAG => {
                    let law = match r.u8()? {
                        0 => PhysicalSmcLaw::Hooke,
                        1 => PhysicalSmcLaw::Hertz,
                        _ => return None,
                    };
                    if !system.set_smc_force_law(Some(law)) {
                        return None;
                    }
                }
                MESH_MODE_TAG => {
                    system.mesh_contact_mode = match r.u8()? {
                        1 => MeshContactMode::Patch,
                        2 => MeshContactMode::PerTriangle,
                        3 => MeshContactMode::Scalar,
                        _ => return None,
                    };
                }
                BOX_CYLINDER_TAG => {
                    system.set_box_cylinder_faces(true).then_some(())?;
                }
                MOTION_TAG => {
                    read_body_overrides(&mut r, &mut system.bodies, false, 1, Body::read_motion)?;
                }
                COLLIDE_TAG => {
                    read_body_overrides(&mut r, &mut system.bodies, false, 0, |_, body| {
                        body.collide = false;
                        Some(())
                    })?;
                }
                REMOVED_TAG => {
                    let limits = [
                        system.bodies.len(),
                        system.joints.len(),
                        system.springs.len(),
                        system.torsion.len(),
                    ];
                    let mut sets: [std::collections::BTreeSet<usize>; 4] = Default::default();
                    for (set, limit) in sets.iter_mut().zip(limits) {
                        for _ in 0..r.count(4)? {
                            let id = r.usize()?;
                            if id >= limit || set.last().is_some_and(|&last| last >= id) {
                                return None;
                            }
                            set.insert(id);
                        }
                    }
                    let [bodies, joints, springs, torsion] = sets;
                    if [&bodies, &joints, &springs, &torsion]
                        .iter()
                        .all(|s| s.is_empty())
                        || !joints.iter().all(|&i| system.joints[i].is_detached())
                        || !bodies.iter().all(|&i| {
                            let body = &system.bodies[i];
                            body.fixed && !body.collide
                        })
                    {
                        return None;
                    }
                    for i in bodies {
                        system.bodies[i].removed = true;
                    }
                    system.removed_links = super::remove::Links {
                        joints,
                        springs,
                        torsion,
                    };
                }
                ACCUMULATOR_TAG => {
                    // Each body has a slot count and at least one force/torque pair.
                    const SLOT_BYTES: usize = 6 * 8;
                    read_body_overrides(
                        &mut r,
                        &mut system.bodies,
                        false,
                        4 + SLOT_BYTES,
                        |r, body| {
                            let count = r.count(SLOT_BYTES)?;
                            if !(1..=Body::MAX_ACCUMULATORS).contains(&count) {
                                return None;
                            }
                            body.accumulators.try_reserve_exact(count).ok()?;
                            for _ in 0..count {
                                body.accumulators.push(BodyAccumulator {
                                    force: r.vec3()?,
                                    torque: r.vec3()?,
                                });
                            }
                            Some(())
                        },
                    )?;
                }
                ACCELERATION_TAG => {
                    read_body_overrides(
                        &mut r,
                        &mut system.bodies,
                        false,
                        1 + 3 * 8,
                        |r, body| {
                            let mask = r.u8()?;
                            if !(1..=3).contains(&mask) {
                                return None;
                            }
                            for (bit, field) in [
                                (1, &mut body.acceleration),
                                (2, &mut body.angular_acceleration),
                            ] {
                                if mask & bit != 0 {
                                    *field = r.vec3()?;
                                    if *field == Vec3::ZERO {
                                        return None;
                                    }
                                }
                            }
                            Some(())
                        },
                    )?;
                }
                REFERENCE_TAG => {
                    read_body_overrides(&mut r, &mut system.bodies, false, 7 * 8, |r, body| {
                        // Preserve quaternion bits on replay. Validate without renormalizing.
                        body.reference_to_com = Frame {
                            position: r.vec3()?,
                            rotation: r.quat()?,
                        };
                        if body.reference_to_com == Frame::IDENTITY {
                            return None;
                        }
                        body.validate().ok()
                    })?;
                }
                COMPOUND_TAG => {
                    read_body_overrides(&mut r, &mut system.bodies, false, 7 * 8, |r, body| {
                        let frame = Frame {
                            position: r.vec3()?,
                            rotation: r.quat()?,
                        };
                        let unit = (frame.rotation.norm() - 1.).abs() <= 1e-9;
                        body.compound = Some(frame);
                        (frame.position.is_finite() && unit).then_some(())
                    })?;
                }
                ROTATION_STATE_TAG => {
                    read_body_overrides(&mut r, &mut system.bodies, false, 8 * 8, |r, body| {
                        body.rotation_state = Some((r.quat()?, Some(r.quat()?)));
                        body.retained_rotation()?.1?;
                        Some(())
                    })?;
                }
                ROTATION_POSE_TAG => {
                    read_body_overrides(&mut r, &mut system.bodies, false, 4 * 8, |r, body| {
                        // QD01 and QP01 must describe disjoint sets of bodies.
                        if body.rotation_state.is_some() {
                            return None;
                        }
                        body.rotation_state = Some((r.quat()?, None));
                        body.retained_rotation()?;
                        Some(())
                    })?;
                }
                SCATTER_QDDOT_TAG => {
                    read_body_overrides(&mut r, &mut system.bodies, false, 4 * 8, |r, body| {
                        body.scatter_qddot = Some(r.quat()?);
                        body.retained_qddot()?;
                        Some(())
                    })?;
                }
                CHILD_PAIRS_TAG => {
                    // Two u32 body IDs, a u32 length and at least one child ID.
                    let count = r.count(4 + 4 + 4 + 1)?;
                    if count == 0 {
                        return None;
                    }
                    let mut previous = None;
                    for _ in 0..count {
                        let key = (r.usize()?, r.usize()?);
                        let order = r.bytes()?;
                        if key.0 >= key.1
                            || previous.is_some_and(|p| key <= p)
                            || !two_face_meshes(&system.bodies, key)
                            || !(1..=4).contains(&order.len())
                            || order
                                .iter()
                                .enumerate()
                                .any(|(i, &id)| id > 3 || order[..i].contains(&id))
                        {
                            return None;
                        }
                        system.child_pairs.insert(
                            key,
                            ChildHistory {
                                order: order.to_vec(),
                                ..ChildHistory::default()
                            },
                        );
                        previous = Some(key);
                    }
                }
                CHILD_MANIFOLDS_TAG => read_child_manifolds(&mut r, &mut system)?,
                SINGLE_CHILD_TAG | MULTIPLE_CHILD_TAG | PRIMITIVE_CHILD_TAG => {
                    read_dispatch_history(&mut r, &mut system, tag)?
                }
                MESH_ORDER_TAG
                | MOVING_MESH_ORDER_TAG
                | COMPOUND_MESH_ORDER_TAG
                | LARGE_MESH_ORDER_TAG => read_mesh_order(&mut r, &mut system, tag)?,
                DISPATCH_ORDER_TAG => read_dispatch_order(&mut r, &mut system, &mut pending_fixed)?,
                MANIFOLD_ORDER_TAG | WIDE_MANIFOLD_ORDER_TAG => {
                    read_manifold_order(&mut r, &mut system, tag)?
                }
                MESH_TREE_TAG
                | FIXED_MESH_TREE_TAG
                | PARTIAL_MESH_TREE_TAG
                | SPARSE_MESH_TREE_TAG => read_mesh_tree(&mut r, &mut system, tag)?,
                MESH_FILTER_TAG => read_mesh_filters(&mut r, &mut system)?,
                MESH_FILTER_EDITS_TAG => read_mesh_filter_edits(&mut r, &mut system)?,
                MESH_BINDING_TAG => read_mesh_bindings(&mut r, &mut system)?,
                DIRECT_PAIR_TAG => read_direct_history(&mut r, &mut system)?,
                APGD_TAG => {
                    let settings = Apgd {
                        max_iterations: r.usize()?,
                        tolerance: r.f64()?,
                        warm_start: false,
                    };
                    if settings == Apgd::default() || !system.set_apgd_settings(settings) {
                        return None;
                    }
                }
                MOTOR_WORK_TAG => read_motor_work(&mut r, &mut system)?,
                CONTACT_WORK_TAG => read_contact_work(&mut r, &mut system)?,
                PJACOBI_TAG => {
                    if !system.set_jacobi_settings(read_sweep(&mut r)?) {
                        return None;
                    }
                }
                RECOVERY_TAG => {
                    if !system.set_max_penetration_recovery_speed(Some(r.f64()?)) {
                        return None;
                    }
                }
                BB_CONTACT_TAG => {
                    let s = super::BbContactSettings {
                        max_iterations: r.usize()?,
                        record_violation: r.bool()?,
                    };
                    if s == super::BbContactSettings::default()
                        || !system.set_bb_contact_settings(s)
                    {
                        return None;
                    }
                }
                CHRONO_PSOR_TAG => {
                    if !system.set_chrono_psor_settings(read_sweep(&mut r)?) {
                        return None;
                    }
                }
                LINK_LOAD_TAG => {
                    let count = r.count(crate::loads::LinkLoad::MIN_BYTES)?;
                    if count == 0 {
                        return None;
                    }
                    for _ in 0..count {
                        let load =
                            crate::loads::LinkLoad::read(&mut r, &system.joints, &system.bodies)?;
                        system.link_loads.push(load);
                    }
                }
                HYDRODYNAMIC_TAG => {
                    let count = r.count(crate::loads::SystemLoad::MIN_BYTES)?;
                    if count == 0 {
                        return None;
                    }
                    for _ in 0..count {
                        system.read_hydrodynamic_load(&mut r)?;
                    }
                }
                CUSTOM_LOAD_TAG => {
                    let count = r.count(crate::loads::SystemLoad::MIN_MIXED_BYTES)?;
                    for _ in 0..count {
                        if r.bool()? {
                            system.read_hydrodynamic_load(&mut r)?;
                        } else {
                            system.read_inertia_load(&mut r)?;
                        }
                    }
                    // Hydrodynamic loads alone have the section before.
                    if system
                        .custom_loads
                        .iter()
                        .all(|load| load.is_hydrodynamic())
                    {
                        return None;
                    }
                }
                FEEDER_TAG => {
                    let count = r.count(super::Feeder::BYTES)?;
                    if count == 0 {
                        return None;
                    }
                    for _ in 0..count {
                        system.read_feeder(&mut r)?;
                    }
                }
                STIFF_CONTACTS_TAG => system.set_contact_stiff(true),
                TIMESTEPPER_TAG => {
                    let kind = crate::timestepper::Type::from_id(usize::from(r.u8()?))?;
                    // The default is encoded by omission; CUSTOM is never stored.
                    if kind == crate::timestepper::Type::default()
                        || kind == crate::timestepper::Type::Custom
                    {
                        return None;
                    }
                    system.set_timestepper_type(kind).ok()?;
                }
                IMPLICIT_TAG => {
                    system.implicit =
                        Some(super::ImplicitStepper::read(&mut r, system.timestepper)?);
                }
                SETTINGS_TAG => {
                    let name = std::str::from_utf8(r.bytes()?).ok()?;
                    if !system.set_name(name) {
                        return None;
                    }
                    for count in &mut system.threads {
                        *count = u32::try_from(r.usize()?).ok()?;
                    }
                    if system.name.is_empty() && system.threads == [1; 3] {
                        return None;
                    }
                }
                OBJECT_TAG => {
                    read_body_overrides(&mut r, &mut system.bodies, false, 8 + 1, |r, body| {
                        let tag = i32::try_from(r.i64()?).ok()?;
                        let named = r.bool()?;
                        if !named && tag == -1 {
                            return None;
                        }
                        body.set_tag(tag);
                        if named {
                            let bytes = r.bytes()?;
                            if bytes.len() > super::object::MAX_NAME {
                                return None;
                            }
                            body.set_name(std::str::from_utf8(bytes).ok()?)
                                .then_some(())?;
                        }
                        Some(())
                    })?;
                }
                SHAFTS_TAG => {
                    let items = super::ShaftItems::read(&mut r, &system)?;
                    system.shafts = Some(Box::new(items));
                }
                MOTOR_REFRESH_TAG => {
                    if !system.needs_motor_refresh() {
                        return None;
                    }
                    system.previous_nsc_contact = true;
                }
                RAW_HISTORY_TAG => {
                    let raw = RawHistory::read(&mut r, system.bodies.len())?;
                    // A record that the filtered sections already reproduce
                    // is never written, so it is not canonical.
                    let filtered = RawHistory::of(&system);
                    raw.apply(&mut system)?;
                    if RawHistory::of(&system) == filtered {
                        return None;
                    }
                    raw_history = true;
                }
                WHEEL_TAG => {
                    let count = r.count(Wheel::MIN_BYTES)?;
                    if count == 0 {
                        return None;
                    }
                    for _ in 0..count {
                        system.wheels.push(Wheel::read(&mut r, &system.bodies)?);
                    }
                }
                _ => return None,
            }
        }
        // RH01 replaces the fixed slots of the tree, so they need no match.
        if raw_history {
            pending_fixed.clear();
        }
        if !pending_fixed.is_empty() {
            for &(_, a, b) in &system.sweep.mesh_tree.as_ref()?.fixed_slots {
                pending_fixed.remove(&(a, b));
            }
        }
        (r.done() && pending_fixed.is_empty()).then_some(system)
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::drive::Drive;
    use crate::solver::{ChronoPsor, PJacobi};

    fn mechanism() -> System {
        let mut system = System::new(-Vec3::Y * 9.81);
        system.contact_stiffness = 9876.;
        system.contact_damping = 5.5;
        assert!(system.set_friction(0.6, 0.05));
        system.joint_solver = Solver::BarzilaiBorwein;
        let mut base = Body::cuboid(2., -Vec3::Y, Vec3::new(4., 1., 2.)).unwrap();
        base.fixed = true;
        system.add_body(base);
        let mut rotor = Body::new(3., Vec3::ZERO).unwrap();
        rotor.radius = 0.25;
        rotor.inertia = Vec3::new(2., 3., 4.);
        system.add_body(rotor);
        system.add_torsion(0, 1, Vec3::Z, 0.5, 0.1, 1.).unwrap();
        system
            .add_link(Spring {
                a: 0,
                b: 1,
                local_a: Vec3::X,
                local_b: Vec3::X * 0.1,
                rest_length: 1.,
                stiffness: 3.,
                damping: 0.1,
            })
            .unwrap();
        let hinge = Joint::revolute(0, 1, Vec3::ZERO, Vec3::Z, system.bodies()).unwrap();
        let drive = Drive::rotation(0, 1, Vec3::Z, 13., None, system.bodies()).unwrap();
        system.joints.extend([hinge, Joint::Drive(drive)]);
        system
    }

    #[test]
    fn restores_turns_reactions_and_pending_loads_for_identical_replay() {
        let mut original = mechanism();
        assert_eq!(original.drive_reaction(1), None);
        assert!(original.checkpoint().is_some());
        for _ in 0..60 {
            original.step(0.01).unwrap();
        }
        let rotor = original.body_mut(1).unwrap();
        rotor.apply_force_at(Vec3::Y * 3., Vec3::X);
        let saved = original.checkpoint().unwrap();
        let mut restored = System::from_checkpoint(&saved).unwrap();
        assert_eq!(saved, restored.checkpoint().unwrap());
        assert_eq!(restored.time(), original.time());
        assert_eq!(restored.body(1).unwrap().force, Vec3::Y * 3.);
        assert_eq!(restored.body(1).unwrap().torque, Vec3::Z * 3.);
        assert_eq!(restored.drive_reaction(1), original.drive_reaction(1));
        assert!(restored.drive_reaction(1).unwrap().abs() > 0.01);
        for _ in 0..20 {
            original.step(0.01).unwrap();
            restored.step(0.01).unwrap();
            assert_eq!(
                original.checkpoint().unwrap(),
                restored.checkpoint().unwrap()
            );
        }
    }

    #[test]
    fn rejects_bad_references_states_and_incomplete_records() {
        let mut system = mechanism();
        let mut bytes = system.checkpoint().unwrap();
        for end in 0..bytes.len() {
            assert!(System::from_checkpoint(&bytes[..end]).is_none());
        }
        bytes.push(0);
        assert!(System::from_checkpoint(&bytes).is_none());
        system.body_mut(1).unwrap().inertia.y = 0.;
        assert!(system.checkpoint().is_none());
        system.body_mut(1).unwrap().inertia.y = 3.;
        system.joints.push(Joint::Guide {
            body: 4,
            origin: Vec3::ZERO,
            axis: Vec3::Z,
        });
        assert!(system.checkpoint().is_none());
        system.joints.pop();
        system.contact_stiffness = -1.;
        assert!(system.checkpoint().is_none());
    }

    #[test]
    fn rejects_impossible_count_before_allocating_and_empty_roundtrips() {
        let bytes = System::default().checkpoint().unwrap();
        assert_eq!(
            System::from_checkpoint(&bytes)
                .unwrap()
                .checkpoint()
                .unwrap(),
            bytes
        );
        let mut w = Writer::new(TAG);
        w.f64(0.).unwrap();
        w.vec3(Vec3::ZERO).unwrap();
        for x in [1., 1., 0., 0.2] {
            w.f64(x).unwrap();
        }
        w.u8(0).unwrap();
        w.usize(u32::MAX as usize).unwrap();
        assert!(System::from_checkpoint(&w.finish()).is_none());
    }

    #[test]
    fn apgd_and_legacy_solver_tags_round_trip() {
        // Construct the version-one payload independently of the current
        // solver encoder, including a valid checksum for unknown tags.
        let archive = |tag| {
            let mut w = Writer::new(TAG);
            w.f64(0.).unwrap();
            w.vec3(Vec3::ZERO).unwrap();
            for value in [1e4, 10., 0., 0.2] {
                w.f64(value).unwrap();
            }
            w.u8(tag).unwrap();
            for _ in 0..5 {
                w.usize(0).unwrap();
            }
            w.finish()
        };
        for (tag, solver) in [
            (0, Solver::Psor),
            (1, Solver::BarzilaiBorwein),
            (2, Solver::BarzilaiBorweinContact),
            (3, Solver::PJacobi),
            (4, Solver::Apgd),
            (5, Solver::ChronoPsor),
            (6, Solver::ChronoBb),
            (7, Solver::Krylov(crate::linear::IterativeLsMethod::Gmres)),
            (
                8,
                Solver::Krylov(crate::linear::IterativeLsMethod::Bicgstab),
            ),
            (9, Solver::Krylov(crate::linear::IterativeLsMethod::Minres)),
        ] {
            let bytes = archive(tag);
            let restored = System::from_checkpoint(&bytes).unwrap();
            assert_eq!(restored.joint_solver, solver);
            assert_eq!(restored.jacobi_settings(), PJacobi::default());
            assert_eq!(restored.chrono_psor_settings(), ChronoPsor::default());
            assert!(restored.chrono_psor_solve_stats().is_none());
            assert!(restored.apgd_solve_stats().is_none());
            assert_eq!(restored.checkpoint().unwrap(), bytes);
        }
        for tag in [10, u8::MAX] {
            assert!(System::from_checkpoint(&archive(tag)).is_none());
        }
    }

    #[test]
    fn custom_jacobi_settings_roundtrip_even_when_inactive() {
        let custom = PJacobi {
            max_iterations: 100_000,
            tolerance: 1e-9,
            omega: 0.875,
            sharpness: 0.625,
            warm_start: false,
        };
        for solver in [Solver::PJacobi, Solver::Psor, Solver::Apgd] {
            let mut world = System::new(Vec3::ZERO);
            world.joint_solver = solver;
            world.nsc = Some(MATERIAL);
            let legacy = world.checkpoint().unwrap();
            assert!(world.set_jacobi_settings(custom));
            let bytes = world.checkpoint().unwrap();
            let at = legacy.len() - 4;
            assert_eq!(&bytes[..at], &legacy[..at]);
            assert_eq!(&bytes[at..at + 4], b"PJ01");
            assert_eq!(bytes.len(), legacy.len() + 32);
            let mut restored = System::from_checkpoint(&bytes).unwrap();
            assert_eq!(restored.joint_solver, solver);
            assert_eq!(restored.jacobi_settings(), custom);
            assert_eq!(restored.checkpoint().unwrap(), bytes);
            assert!(restored.set_jacobi_settings(PJacobi::default()));
            assert_eq!(restored.checkpoint().unwrap(), legacy);
        }
    }

    #[test]
    fn chrono_psor_settings_are_independent_of_active_solver_and_other_sweeps() {
        let custom = ChronoPsor {
            max_iterations: 17,
            tolerance: 1e-8,
            omega: 1.25,
            sharpness: 0.75,
            warm_start: false,
        };
        for solver in [
            Solver::ChronoPsor,
            Solver::Psor,
            Solver::PJacobi,
            Solver::Apgd,
        ] {
            let mut world = System::new(Vec3::ZERO);
            world.joint_solver = solver;
            let jacobi = PJacobi {
                omega: 1.,
                ..PJacobi::default()
            };
            let apgd = Apgd {
                max_iterations: 7,
                ..Apgd::default()
            };
            assert!(world.set_jacobi_settings(jacobi));
            assert!(world.set_apgd_settings(apgd));
            let legacy = world.checkpoint().unwrap();
            assert!(world.set_chrono_psor_settings(custom));
            let bytes = world.checkpoint().unwrap();
            let at = legacy.len() - 4;
            assert_eq!(&bytes[..at], &legacy[..at]);
            assert_eq!(&bytes[at..at + 4], b"PS01");
            assert_eq!(bytes.len(), legacy.len() + 32);
            let mut restored = System::from_checkpoint(&bytes).unwrap();
            assert_eq!(restored.joint_solver, solver);
            assert_eq!(restored.jacobi_settings(), jacobi);
            assert_eq!(restored.apgd_settings(), apgd);
            assert_eq!(restored.chrono_psor_settings(), custom);
            assert!(!restored.set_chrono_psor_settings(ChronoPsor {
                warm_start: true,
                ..custom
            }));
            assert_eq!(restored.checkpoint().unwrap(), bytes);
            assert!(restored.set_chrono_psor_settings(ChronoPsor::default()));
            assert_eq!(restored.checkpoint().unwrap(), legacy);
        }
    }

    #[test]
    fn independent_apgd_settings_roundtrip_and_reject_invalid_changes() {
        let mut world = System::new(Vec3::ZERO);
        world.joint_solver = Solver::PJacobi;
        let jacobi = PJacobi {
            max_iterations: 7,
            ..PJacobi::default()
        };
        assert!(world.set_jacobi_settings(jacobi));
        let legacy = world.checkpoint().unwrap();
        let custom = Apgd {
            max_iterations: 100_000,
            tolerance: 1e-6,
            warm_start: false,
        };
        assert!(world.set_apgd_settings(custom));
        let saved = world.checkpoint().unwrap();
        let at = legacy.len() - 4;
        assert_eq!(&saved[..at], &legacy[..at]);
        assert_eq!(&saved[at..at + 4], b"AP01");
        assert_eq!(saved.len(), legacy.len() + 16);
        let mut restored = System::from_checkpoint(&saved).unwrap();
        assert_eq!(restored.joint_solver, Solver::PJacobi);
        assert_eq!(restored.jacobi_settings(), jacobi);
        assert_eq!(restored.apgd_settings(), custom);
        for bad in [
            Apgd {
                max_iterations: 0,
                ..custom
            },
            Apgd {
                max_iterations: 100_001,
                ..custom
            },
            Apgd {
                tolerance: -1.,
                ..custom
            },
            Apgd {
                tolerance: f64::INFINITY,
                ..custom
            },
            Apgd {
                tolerance: f64::NAN,
                ..custom
            },
            Apgd {
                warm_start: true,
                ..custom
            },
        ] {
            assert!(!restored.set_apgd_settings(bad));
            assert_eq!(restored.checkpoint().unwrap(), saved);
        }
        assert!(restored.set_apgd_settings(Apgd::default()));
        assert_eq!(restored.checkpoint().unwrap(), legacy);
    }

    #[test]
    fn rejects_invalid_or_redundant_projected_solver_sections() {
        let read = |tail: &[u8]| {
            let mut w = legacy_bodies(0);
            for &byte in tail {
                w.u8(byte).unwrap();
            }
            System::from_checkpoint(&w.finish())
        };
        let recovery = |speed: f64| {
            let mut bytes = RECOVERY_TAG.to_vec();
            bytes.extend(speed.to_le_bytes());
            bytes
        };
        let zero = recovery(0.);
        assert_eq!(
            read(&zero).unwrap().max_penetration_recovery_speed(),
            Some(0.)
        );
        for invalid in [
            recovery(-1.),
            recovery(f64::INFINITY),
            recovery(f64::NAN),
            zero.repeat(2),
            zero[..11].to_vec(),
        ] {
            assert!(read(&invalid).is_none());
        }
        let bb = |iterations: u32, record: u8| {
            let mut bytes = BB_CONTACT_TAG.to_vec();
            bytes.extend(iterations.to_le_bytes());
            bytes.push(record);
            bytes
        };
        let traced = bb(4096, 1);
        assert!(read(&traced).is_some());
        for end in 1..traced.len() {
            assert!(read(&traced[..end]).is_none());
        }
        for bad in [
            bb(0, 0),
            bb(4097, 1),
            bb(300, 0),
            bb(50, 2),
            traced.repeat(2),
        ] {
            assert!(read(&bad).is_none());
        }
        let apgd = |iterations: u32, tolerance: f64| {
            let mut bytes = APGD_TAG.to_vec();
            bytes.extend(iterations.to_le_bytes());
            bytes.extend(tolerance.to_le_bytes());
            bytes
        };
        let active = apgd(1, 0.);
        assert!(read(&active).is_some());
        for end in 1..active.len() {
            assert!(read(&active[..end]).is_none());
        }
        for invalid in [
            apgd(50, 0.),
            apgd(0, 0.),
            apgd(100_001, 0.),
            apgd(1, -1.),
            apgd(1, f64::NAN),
            active.repeat(2),
        ] {
            assert!(read(&invalid).is_none());
        }
        for (tag, default_omega) in [(PJACOBI_TAG, 0.2), (CHRONO_PSOR_TAG, 1.)] {
            let record = |iterations: u32, tolerance: f64, omega: f64, sharpness: f64| {
                let mut bytes = tag.to_vec();
                bytes.extend(iterations.to_le_bytes());
                for x in [tolerance, omega, sharpness] {
                    bytes.extend(x.to_le_bytes());
                }
                bytes
            };
            let valid = record(1, 0., 0.5, 1.);
            assert!(read(&valid).is_some());
            for end in 1..valid.len() {
                assert!(read(&valid[..end]).is_none());
            }
            for invalid in [
                if tag == PJACOBI_TAG {
                    [active.as_slice(), valid.as_slice()].concat()
                } else {
                    [valid.as_slice(), active.as_slice()].concat()
                },
                record(50, 0., default_omega, 1.), // Redundant defaults.
                record(0, 0., 0.5, 1.),
                record(100_001, 0., 0.5, 1.),
                record(1, -1., 0.5, 1.),
                record(1, f64::NAN, 0.5, 1.),
                record(1, 0., 0., 1.),
                record(1, 0., 2., 1.),
                record(1, 0., 0.5, 0.),
                record(1, 0., 0.5, 1.01),
                valid.repeat(2),
                [valid.as_slice(), b"MC01\x01"].concat(),
                [valid.as_slice(), &[1]].concat(), // No warm-start flag.
            ] {
                assert!(read(&invalid).is_none());
            }
        }
    }

    fn legacy_header(count: usize) -> Writer {
        let mut w = Writer::new(TAG);
        w.f64(0.0).unwrap();
        w.vec3(Vec3::ZERO).unwrap();
        for value in [1e4, 10.0, 0.0, 0.2] {
            w.f64(value).unwrap();
        }
        w.u8(0).unwrap();
        // Version 1 body, spring, torsion, joint and reaction counts.
        w.usize(count).unwrap();
        for _ in 0..count {
            Body::new(1.0, Vec3::ZERO).unwrap().write(&mut w).unwrap();
        }
        w
    }

    fn legacy_bodies(count: usize) -> Writer {
        let mut w = legacy_header(count);
        for _ in 0..4 {
            w.usize(0).unwrap();
        }
        w
    }

    fn legacy_springs(stiffness: f64, damping: f64) -> Writer {
        let mut w = legacy_header(2);
        w.usize(2).unwrap();
        for _ in 0..2 {
            w.usize(0).unwrap();
            w.usize(1).unwrap();
            w.vec3(Vec3::ZERO).unwrap();
            w.vec3(Vec3::X).unwrap();
            for value in [1., stiffness, damping] {
                w.f64(value).unwrap();
            }
        }
        for _ in 0..3 {
            w.usize(0).unwrap();
        }
        w
    }

    #[test]
    fn linear_spring_bytes_unchanged_and_sparse_tsda_laws_replay() {
        let legacy = legacy_springs(2., 0.5).finish();
        let mut system = System::from_checkpoint(&legacy).unwrap();
        assert_eq!(system.checkpoint().unwrap(), legacy);
        let curve = Response::Curve(vec![[-1., -10.], [0., 0.], [1., 20.]]);
        let law = ForceLaw {
            rest_length: 1.,
            spring: curve.clone(),
            damper: Response::Linear(0.5),
            stops: Some([0.5, 1.5]),
            preload: 4.,
            stop_curves: None,
        };
        let a = system
            .add_tsda(0, 1, Vec3::ZERO, Vec3::X, law.clone())
            .unwrap();
        system.add_spring(0, 1, 1., 2., 0.5).unwrap();
        let other = ForceLaw {
            rest_length: 0.75,
            spring: Response::Linear(2.),
            damper: curve,
            stops: None,
            preload: -1.,
            stop_curves: None,
        };
        let b = system
            .add_tsda(0, 1, Vec3::ZERO, Vec3::Y, other.clone())
            .unwrap();
        system.wheel_terrain = Terrain::flat(0.1, 0.4).unwrap();
        let bytes = system.checkpoint().unwrap();
        let mut restored = System::from_checkpoint(&bytes).unwrap();
        assert_eq!(restored.checkpoint().unwrap(), bytes);
        assert_eq!(restored.springs[a].law.as_ref(), Some(&law));
        assert!(restored.springs[a + 1].law.is_none());
        assert_eq!(restored.springs[b].law.as_ref(), Some(&other));
        for _ in 0..3 {
            system.step(0.001).unwrap();
            restored.step(0.001).unwrap();
            assert_eq!(restored.checkpoint().unwrap(), system.checkpoint().unwrap());
        }
        restored.springs[b].geometry.rest_length = 2.;
        assert!(restored.checkpoint().is_none());
    }

    #[test]
    fn rejects_noncanonical_or_invalid_tsda_records() {
        let record = |ids: &[usize], stiffness, damping, spring: Response| {
            let mut w = legacy_springs(stiffness, damping);
            for byte in TSDA_TAG {
                w.u8(byte).unwrap();
            }
            w.usize(ids.len()).unwrap();
            for &id in ids {
                w.usize(id).unwrap();
                write_response(&mut w, &spring).unwrap();
                write_response(&mut w, &Response::Linear(0.)).unwrap();
                w.bool(false).unwrap();
                w.f64(0.).unwrap();
            }
            w.finish()
        };
        let linear = Response::Linear(2.);
        assert!(System::from_checkpoint(&record(&[0, 1], 0., 0., linear.clone())).is_some());
        for ids in [&[][..], &[2], &[0, 0], &[1, 0]] {
            assert!(System::from_checkpoint(&record(ids, 0., 0., linear.clone())).is_none());
        }
        for bytes in [
            record(&[0], 1., 0., linear.clone()),
            record(&[0], 0., 1., linear),
            record(&[0], 0., 0., Response::Linear(-1.)),
            record(&[0], 0., 0., Response::Curve(vec![[0., 0.], [0., 1.]])),
        ] {
            assert!(System::from_checkpoint(&bytes).is_none());
        }
    }

    #[test]
    fn overlapping_stops_require_an_explicit_checkpoint_tag() {
        let record = |tag, min, max| {
            let mut w = legacy_springs(0., 0.);
            for byte in TSDA_TAG {
                w.u8(byte).unwrap();
            }
            w.usize(1).unwrap();
            w.usize(0).unwrap();
            write_response(&mut w, &Response::Linear(1.)).unwrap();
            write_response(&mut w, &Response::Linear(0.)).unwrap();
            w.u8(tag).unwrap();
            w.f64(min).unwrap();
            w.f64(max).unwrap();
            w.f64(0.).unwrap();
            System::from_checkpoint(&w.finish())
        };
        assert!(record(1, 0.1, 0.2).is_some());
        assert!(record(2, 0.2, 0.1).is_some());
        assert!(record(1, 0.2, 0.1).is_none());
        assert!(record(2, 0.1, 0.2).is_none());
        assert!(record(2, 0.2, -0.1).is_none());
        // Tags 3 and 4 need the two stop curves; 5 is unknown.
        assert!(record(3, 0.1, 0.2).is_none());
        assert!(record(5, 0.1, 0.2).is_none());
    }

    #[test]
    fn stop_curves_roundtrip_and_reject_bad_tables() {
        let mut system = System::from_checkpoint(&legacy_springs(0., 0.).finish()).unwrap();
        let curve = vec![[0., 0.], [0.05, 12500.]];
        let mut law = ForceLaw {
            rest_length: 1.,
            spring: Response::Linear(10.),
            damper: Response::Linear(0.),
            stops: Some([0.5, 1.5]),
            preload: 0.,
            stop_curves: Some([curve.clone(), vec![[0., 0.], [0.06, 2.]]]),
        };
        let a = system
            .add_tsda(0, 1, Vec3::ZERO, Vec3::X, law.clone())
            .unwrap();
        law.stops = Some([1.5, 0.5]);
        let b = system
            .add_tsda_allowing_overlap(0, 1, Vec3::ZERO, Vec3::Y, law.clone())
            .unwrap();
        let bytes = system.checkpoint().unwrap();
        let restored = System::from_checkpoint(&bytes).unwrap();
        assert_eq!(restored.checkpoint().unwrap(), bytes);
        assert_eq!(restored.springs[a].law, system.springs[a].law);
        assert_eq!(restored.springs[b].law.as_ref(), Some(&law));
        // A curve with a repeated travel fails validation on restore.
        let record = |points: &[[f64; 2]]| {
            let mut w = legacy_springs(0., 0.);
            for byte in TSDA_TAG {
                w.u8(byte).unwrap();
            }
            w.usize(1).unwrap();
            w.usize(0).unwrap();
            write_response(&mut w, &Response::Linear(1.)).unwrap();
            write_response(&mut w, &Response::Linear(0.)).unwrap();
            w.u8(3).unwrap();
            w.f64(0.1).unwrap();
            w.f64(0.2).unwrap();
            write_curve(&mut w, &curve).unwrap();
            write_curve(&mut w, points).unwrap();
            w.f64(0.).unwrap();
            System::from_checkpoint(&w.finish())
        };
        assert!(record(&curve).is_some());
        assert!(record(&[]).is_none());
        assert!(record(&[[0., 0.], [0., 1.]]).is_none());
    }

    fn damper_map() -> Response {
        Response::Map {
            deformation: vec![-0.2, 0., 0.4],
            rows: vec![vec![-1., -10., -8., -5.], vec![1., 3., 6., 9.]],
        }
    }

    #[test]
    fn map_and_degressive_dampers_roundtrip_and_replay() {
        let mut system = System::from_checkpoint(&legacy_springs(1., 0.).finish()).unwrap();
        system.body_mut(1).unwrap().velocity = 0.3 * Vec3::X;
        let dampers = [
            damper_map(),
            Response::Degressive {
                coefficients: [30.; 2],
                compression: 0.5,
                expansion: 0.25,
            },
            Response::Degressive {
                coefficients: [30., 70.],
                compression: 0.5,
                expansion: 0.25,
            },
            Response::Banded {
                window: [0.9, 1.1],
                midstroke: [12., 20.],
                bump: [5., 60.],
            },
        ];
        for damper in &dampers {
            let law = ForceLaw {
                rest_length: 1.,
                spring: Response::Linear(0.),
                damper: damper.clone(),
                stops: None,
                preload: 0.,
                stop_curves: None,
            };
            system.add_tsda(0, 1, Vec3::ZERO, Vec3::X, law).unwrap();
        }
        let bytes = system.checkpoint().unwrap();
        let mut copy = System::from_checkpoint(&bytes).unwrap();
        assert_eq!(copy.checkpoint().unwrap(), bytes);
        for (i, damper) in dampers.iter().enumerate() {
            assert_eq!(&copy.springs[i + 2].law.as_ref().unwrap().damper, damper);
        }
        for _ in 0..3 {
            system.step(0.001).unwrap();
            copy.step(0.001).unwrap();
            assert_eq!(copy.checkpoint().unwrap(), system.checkpoint().unwrap());
        }
    }

    #[test]
    fn quadratic_springs_roundtrip_and_replay() {
        let mut system = System::from_checkpoint(&legacy_springs(1., 0.).finish()).unwrap();
        system.body_mut(1).unwrap().velocity = 0.3 * Vec3::X;
        let spring = Response::Quadratic {
            linear: 30.,
            quadratic: 500.,
        };
        let law = ForceLaw {
            rest_length: 0.9,
            spring: spring.clone(),
            damper: Response::Linear(0.),
            stops: None,
            preload: 0.,
            stop_curves: None,
        };
        system.add_tsda(0, 1, Vec3::ZERO, Vec3::X, law).unwrap();
        let bytes = system.checkpoint().unwrap();
        let mut copy = System::from_checkpoint(&bytes).unwrap();
        assert_eq!(copy.checkpoint().unwrap(), bytes);
        assert_eq!(copy.springs[2].law.as_ref().unwrap().spring, spring);
        for _ in 0..3 {
            system.step(0.001).unwrap();
            copy.step(0.001).unwrap();
            assert_eq!(copy.checkpoint().unwrap(), system.checkpoint().unwrap());
        }
    }

    #[test]
    fn air_springs_roundtrip_and_a_closed_column_fails_the_step() {
        let mut system = System::from_checkpoint(&legacy_springs(1., 0.).finish()).unwrap();
        let mut law = ForceLaw {
            rest_length: 1.,
            spring: Response::AirCoil {
                rate: 100.,
                pressure: 1000.,
                radius: 0.1,
                height: 0.25,
                exponent: 1.3,
            },
            damper: Response::Linear(2.),
            stops: None,
            preload: 5.,
            stop_curves: None,
        };
        let length = (system.bodies[1].position + Vec3::X - system.bodies[0].position).norm();
        law.rest_length = length + 0.1;
        let id = system.add_tsda(0, 1, Vec3::ZERO, Vec3::X, law).unwrap();
        let bytes = system.checkpoint().unwrap();
        let mut copy = System::from_checkpoint(&bytes).unwrap();
        assert_eq!(copy.checkpoint().unwrap(), bytes);
        assert_eq!(copy.springs[id].law, system.springs[id].law);
        assert!(copy.spring_state(id).unwrap().force > 0.);
        copy.step(0.001).unwrap();
        // 0.25 m below the rest length the column of gas is closed.
        copy.springs[id].law.as_mut().unwrap().rest_length = length + 0.3;
        copy.springs[id].geometry.rest_length = length + 0.3;
        let before = copy.checkpoint().unwrap();
        assert!(copy.step(0.001).is_err());
        assert_eq!(copy.checkpoint().unwrap(), before);
        assert_eq!(copy.spring_state(id), None);
    }

    #[test]
    fn validates_mapped_stops_and_rejects_invalid_damper_laws_in_checked_records() {
        let record = |spring: Response, damper: Response, stops: Option<[f64; 2]>| {
            let mut w = legacy_springs(0., 0.);
            for byte in TSDA_TAG {
                w.u8(byte).unwrap();
            }
            w.usize(1).unwrap();
            w.usize(0).unwrap();
            write_response(&mut w, &spring).unwrap();
            write_response(&mut w, &damper).unwrap();
            w.bool(stops.is_some()).unwrap();
            if let Some([min, max]) = stops {
                w.f64(min).unwrap();
                w.f64(max).unwrap();
            }
            w.f64(0.).unwrap();
            w.finish()
        };
        let zero = Response::Linear(0.);
        let degressive = Response::Degressive {
            coefficients: [1.; 2],
            compression: 1.,
            expansion: 2.,
        };
        let mut duplicate = damper_map();
        if let Response::Map { rows, .. } = &mut duplicate {
            rows[1][0] = rows[0][0];
        }
        let mut descending = damper_map();
        if let Response::Map { deformation, .. } = &mut descending {
            deformation.reverse();
        }
        // TS01 stores the default travel stops alongside the damper map.
        // Verify both sides of the interval and preserve the original bytes.
        let bytes = record(zero.clone(), damper_map(), Some([0.5, 1.5]));
        let restored = System::from_checkpoint(&bytes).unwrap();
        assert_eq!(restored.checkpoint().unwrap(), bytes);
        let law = restored.springs[0].law.as_ref().unwrap();
        assert_eq!(law.damper, damper_map());
        assert_eq!(law.stops, Some([0.5, 1.5]));
        let mut free = law.clone();
        free.stops = None;
        for (length, stop) in [(0.49, 1000.), (1., 0.), (1.51, -1000.)] {
            let delta = law.force(length, 0.3) - free.force(length, 0.3);
            assert!((delta - stop).abs() < 1e-10);
        }
        for bytes in [
            record(damper_map(), zero.clone(), None),
            record(degressive, zero.clone(), None),
            record(Response::Linear(1.), damper_map(), None),
            record(zero.clone(), damper_map(), Some([-0.5, 1.5])),
            // A banded damper already has its own bump response.
            record(
                zero.clone(),
                Response::Banded {
                    window: [0.9, 1.1],
                    midstroke: [12., 20.],
                    bump: [5., 60.],
                },
                Some([0.5, 1.5]),
            ),
            record(zero.clone(), duplicate, None),
            record(zero.clone(), descending, None),
            record(
                Response::Quadratic {
                    linear: 1.,
                    quadratic: -1.,
                },
                zero.clone(),
                None,
            ),
            record(
                Response::AirCoil {
                    rate: 1.,
                    pressure: 1.,
                    radius: 1.,
                    height: 0.,
                    exponent: 1.,
                },
                zero.clone(),
                None,
            ),
            record(
                zero.clone(),
                Response::Quadratic {
                    linear: 1.,
                    quadratic: 1.,
                },
                None,
            ),
            record(
                zero,
                Response::Degressive {
                    coefficients: [1., -1.],
                    compression: 1.,
                    expansion: 1.,
                },
                None,
            ),
        ] {
            assert!(System::from_checkpoint(&bytes).is_none());
        }
    }

    #[test]
    fn response_reader_rejects_impossible_map_sizes_and_short_payloads() {
        for (columns, rows) in [
            (u32::MAX as usize, 2),
            (1, 2),
            (2, u32::MAX as usize),
            (2, 1),
            (2, 3),
        ] {
            let mut w = Writer::new(TAG);
            w.u8(2).unwrap();
            w.usize(columns).unwrap();
            for i in 0..columns.min(2) {
                w.f64(i as f64).unwrap();
            }
            w.usize(rows).unwrap();
            // At most two complete rows fit in this buffer.
            for value in [-1., -2., -3., 1., 2., 3.] {
                w.f64(value).unwrap();
            }
            let bytes = w.finish();
            let mut r = Reader::new(&bytes, TAG).unwrap();
            assert!(read_response(&mut r).is_none());
        }
        let mut w = Writer::new(TAG);
        w.u8(3).unwrap();
        w.f64(1.).unwrap();
        w.f64(0.5).unwrap();
        let bytes = w.finish();
        let mut r = Reader::new(&bytes, TAG).unwrap();
        assert!(read_response(&mut r).is_none());
    }

    #[test]
    fn auxiliary_references_are_sparse_and_follow_acceleration_records() {
        use crate::math::Quat;
        let legacy = legacy_bodies(3).finish();
        let mut world = System::from_checkpoint(&legacy).unwrap();
        assert!(world
            .bodies
            .iter()
            .all(|b| b.reference_to_com == Frame::IDENTITY));
        assert_eq!(world.checkpoint().unwrap(), legacy);
        world.bodies[0].angular_acceleration = Vec3::Z;
        let before = world.checkpoint().unwrap();
        world.bodies[0].reference_to_com = Frame::new(Vec3::new(-2., 4., 1.), Quat::IDENTITY);
        world.bodies[2].reference_to_com = Frame::new(
            Vec3::ZERO,
            Quat::from_axis_angle(Vec3::new(1., 2., 3.), 0.73),
        );
        let bytes = world.checkpoint().unwrap();
        assert_eq!(bytes.len(), before.len() + 8 + 2 * (4 + 7 * 8));
        let mut copy = System::from_checkpoint(&bytes).unwrap();
        assert_eq!(copy.checkpoint().unwrap(), bytes);
        for (body, original) in copy.bodies.iter_mut().zip(&world.bodies) {
            assert_eq!(body.reference_to_com, original.reference_to_com);
            body.reference_to_com = Frame::IDENTITY;
        }
        assert_eq!(copy.checkpoint().unwrap(), before);
        world.bodies[2].reference_to_com.position.x = f64::INFINITY;
        assert!(world.checkpoint().is_none());
    }

    #[test]
    fn compound_poses_are_sparse_and_checked() {
        use crate::math::Quat;
        let mut world = System::from_checkpoint(&legacy_bodies(3).finish()).unwrap();
        let before = world.checkpoint().unwrap();
        let pose = Frame::new(Vec3::new(1., -2., 3.), Quat::IDENTITY);
        world.bodies[0].compound = Some(Frame::IDENTITY);
        world.bodies[2].compound = Some(pose);
        let bytes = world.checkpoint().unwrap();
        assert_eq!(bytes.len(), before.len() + 8 + 2 * (4 + 7 * 8));
        let copy = System::from_checkpoint(&bytes).unwrap();
        let got: Vec<_> = copy.bodies.iter().map(|b| b.compound).collect();
        assert_eq!(got, [Some(Frame::IDENTITY), None, Some(pose)]);
        assert_eq!(copy.checkpoint().unwrap(), bytes);
        // A pose that is not finite, or whose rotation is not a unit one.
        for bad in [
            Frame::new(Vec3::new(f64::NAN, 0., 0.), Quat::IDENTITY),
            Frame {
                rotation: Quat::new(2., 0., 0., 0.),
                ..Frame::IDENTITY
            },
        ] {
            world.bodies[2].compound = Some(bad);
            let bytes = world.checkpoint();
            assert!(bytes.is_none_or(|b| System::from_checkpoint(&b).is_none()));
        }
    }

    #[test]
    fn invalid_or_redundant_auxiliary_references_are_rejected() {
        use crate::math::Quat;
        for (ids, rotation) in [
            (&[][..], Quat::IDENTITY),
            (&[0], Quat::IDENTITY),
            (&[0], Quat::new(0., 0., 0., 0.)),
            (&[0], Quat::new(2., 0., 0., 0.)),
            (&[2], Quat::new(0., 1., 0., 0.)),
            (&[1, 1], Quat::new(0., 1., 0., 0.)),
        ] {
            let mut w = legacy_bodies(2);
            for byte in REFERENCE_TAG {
                w.u8(byte).unwrap();
            }
            w.usize(ids.len()).unwrap();
            for &id in ids {
                w.usize(id).unwrap();
                w.vec3(Vec3::ZERO).unwrap();
                w.quat(rotation).unwrap();
            }
            assert!(System::from_checkpoint(&w.finish()).is_none());
        }
    }

    #[test]
    fn quaternion_derivatives_replay_exactly_and_stale_entries_are_omitted() {
        use crate::math::Quat;
        let legacy = legacy_bodies(3).finish();
        let mut world = System::from_checkpoint(&legacy).unwrap();
        assert_eq!(world.checkpoint().unwrap(), legacy);
        world.bodies[1].reference_to_com = Frame::new(Vec3::Y, Quat::IDENTITY);
        let before = world.checkpoint().unwrap();
        // Keep a one-ulp difference between the raw quaternion and the
        // public orientation. World spin is 2 * vector(qdot * conjugate(q)).
        let q = Quat::new(0., 1. + f64::EPSILON, 0., 0.);
        let qdot = Quat::new(0., 0., 1., 0.);
        for id in [0, 2] {
            let body = &mut world.bodies[id];
            body.orientation = q.normalized();
            body.angular_velocity = (2. * q.x) * Vec3::Z;
            body.rotation_state = Some((q, Some(qdot)));
        }
        let bytes = world.checkpoint().unwrap();
        assert_eq!(bytes.len(), before.len() + 8 + 2 * (4 + 8 * 8));
        let mut copy = System::from_checkpoint(&bytes).unwrap();
        assert_eq!(copy.checkpoint().unwrap(), bytes);
        assert_eq!(copy.bodies[0].rotation_state(), Some((q, qdot)));
        assert_eq!(copy.bodies[1].rotation_state(), None);
        assert_eq!(copy.bodies[2].rotation_state(), Some((q, qdot)));

        copy.bodies[0].orientation = Quat::IDENTITY;
        copy.bodies[2].angular_velocity = Vec3::ZERO;
        let edited = copy.checkpoint().unwrap();
        assert_eq!(edited.len(), before.len() + 8 + 4 + 4 * 8);
        let mut restored = System::from_checkpoint(&edited).unwrap();
        assert_eq!(restored.checkpoint().unwrap(), edited);
        assert_eq!(restored.bodies[0].raw_quaternion(), None);
        assert_eq!(restored.bodies[2].raw_quaternion(), Some(q));
        assert_eq!(restored.bodies[2].angular_velocity, Vec3::ZERO);
        assert_eq!(restored.bodies[2].rotation_state(), None);
        // Reinstating the previous velocity cannot revive the old derivative.
        restored.bodies[2].angular_velocity = (2. * q.x) * Vec3::Z;
        assert_eq!(restored.bodies[2].rotation_state(), None);
        restored.bodies[2].angular_velocity = Vec3::ZERO;
        let mut stopped = restored.bodies[2].clone();
        restored.bodies[2].continue_rotation(&mut stopped, 1. / 256.);
        let (pose, rate) = stopped.rotation_state().unwrap();
        assert_eq!(pose, q);
        assert_eq!(rate, Quat::new(0., 0., 0., 0.));
    }

    #[test]
    fn pose_only_records_are_ordered_valid_and_disjoint_from_derivatives() {
        use crate::math::Quat;
        fn section(w: &mut Writer, tag: [u8; 4], ids: &[usize], q: Quat) {
            for byte in tag {
                w.u8(byte).unwrap();
            }
            w.usize(ids.len()).unwrap();
            for &id in ids {
                w.usize(id).unwrap();
                w.quat(q).unwrap();
                if tag == ROTATION_STATE_TAG {
                    w.quat(Quat::new(0., 0., 0., 0.)).unwrap();
                }
            }
        }
        for (ids, q) in [
            (&[][..], Quat::IDENTITY),
            (&[0], Quat::new(2., 0., 0., 0.)),
            (&[0], Quat::new(0., 1., 0., 0.)),
            (&[2], Quat::IDENTITY),
            (&[1, 1], Quat::IDENTITY),
            (&[1, 0], Quat::IDENTITY),
        ] {
            let mut w = legacy_bodies(2);
            section(&mut w, ROTATION_POSE_TAG, ids, q);
            assert!(System::from_checkpoint(&w.finish()).is_none());
        }
        for (first, second, id, valid) in [
            (ROTATION_STATE_TAG, ROTATION_POSE_TAG, 1, true),
            (ROTATION_STATE_TAG, ROTATION_POSE_TAG, 0, false),
            (ROTATION_POSE_TAG, ROTATION_STATE_TAG, 1, false),
            (ROTATION_POSE_TAG, ROTATION_POSE_TAG, 1, false),
        ] {
            let mut w = legacy_bodies(2);
            section(&mut w, first, &[0], Quat::IDENTITY);
            section(&mut w, second, &[id], Quat::IDENTITY);
            let bytes = w.finish();
            let restored = System::from_checkpoint(&bytes);
            assert_eq!(restored.is_some(), valid);
            if let Some(world) = restored {
                assert_eq!(world.checkpoint().unwrap(), bytes);
            }
        }
    }

    #[test]
    fn malformed_or_inconsistent_quaternion_derivatives_are_rejected() {
        use crate::math::Quat;
        let zero = Quat::new(0., 0., 0., 0.);
        let x = Quat::new(0., 1., 0., 0.);
        for (ids, q, qdot) in [
            (&[][..], Quat::IDENTITY, zero),
            (&[0], zero, zero),
            (&[0], Quat::new(2., 0., 0., 0.), zero),
            (&[0], x, zero),                        // different orientation
            (&[0], Quat::IDENTITY, x),              // different angular velocity
            (&[0], Quat::IDENTITY, Quat::IDENTITY), // non-tangent derivative
            (&[2], Quat::IDENTITY, zero),
            (&[1, 1], Quat::IDENTITY, zero),
            (&[1, 0], Quat::IDENTITY, zero),
        ] {
            let mut w = legacy_bodies(2);
            for byte in ROTATION_STATE_TAG {
                w.u8(byte).unwrap();
            }
            w.usize(ids.len()).unwrap();
            for &id in ids {
                w.usize(id).unwrap();
                w.quat(q).unwrap();
                w.quat(qdot).unwrap();
            }
            assert!(System::from_checkpoint(&w.finish()).is_none());
        }
    }

    #[test]
    fn sparse_accelerations_preserve_legacy_layout() {
        let legacy = legacy_bodies(4).finish();
        let mut world = System::from_checkpoint(&legacy).unwrap();
        assert_eq!(world.checkpoint().unwrap(), legacy);
        world.bodies[0].acceleration = -Vec3::Z * 9.81;
        world.bodies[2].angular_acceleration = Vec3::Y;
        world.bodies[3].acceleration = Vec3::new(1., 2., 3.);
        world.bodies[3].angular_acceleration = -Vec3::X;
        let bytes = world.checkpoint().unwrap();
        assert_eq!(bytes.len(), legacy.len() + 8 + 3 * 5 + 4 * 24);
        let mut copy = System::from_checkpoint(&bytes).unwrap();
        for (actual, expected) in copy.bodies.iter_mut().zip(&world.bodies) {
            assert_eq!(actual.acceleration, expected.acceleration);
            assert_eq!(actual.angular_acceleration, expected.angular_acceleration);
            actual.acceleration = Vec3::ZERO;
            actual.angular_acceleration = Vec3::ZERO;
        }
        assert_eq!(copy.checkpoint().unwrap(), legacy);
        world.bodies[0].acceleration.x = f64::NAN;
        assert!(world.checkpoint().is_none());
        copy.bodies[2].angular_acceleration.z = f64::INFINITY;
        assert!(copy.checkpoint().is_none());
    }

    #[test]
    fn invalid_acceleration_masks_and_vectors_are_rejected() {
        for (mask, vector) in [
            (0, Vec3::X),
            (5, Vec3::X),
            (3, Vec3::X),
            (1, Vec3::ZERO),
            (2, Vec3::ZERO),
        ] {
            let mut w = legacy_bodies(1);
            for byte in ACCELERATION_TAG {
                w.u8(byte).unwrap();
            }
            w.usize(1).unwrap();
            w.usize(0).unwrap();
            w.u8(mask).unwrap();
            w.vec3(vector).unwrap();
            assert!(System::from_checkpoint(&w.finish()).is_none());
        }
    }

    #[test]
    fn accumulator_slots_preserve_indices_and_legacy_layout() {
        let legacy = legacy_bodies(3).finish();
        let mut world = System::from_checkpoint(&legacy).unwrap();
        assert_eq!(world.checkpoint().unwrap(), legacy);
        world.bodies[2].limit_speed = true;
        let before = world.checkpoint().unwrap();
        let empty = || BodyAccumulator {
            force: Vec3::ZERO,
            torque: Vec3::ZERO,
        };
        world.bodies[0].accumulators.push(empty());
        world.bodies[2].accumulators = vec![
            empty(),
            BodyAccumulator {
                force: Vec3::X,
                torque: -Vec3::Y,
            },
            empty(),
        ];
        let saved = world.checkpoint().unwrap();
        // AC01 header, two id/count records and four force/torque pairs.
        assert_eq!(saved.len(), before.len() + 8 + 2 * 8 + 4 * 48);
        let mut restored = System::from_checkpoint(&saved).unwrap();
        assert_eq!(restored.bodies[0].accumulators.len(), 1);
        assert!(restored.bodies[1].accumulators.is_empty());
        let slots = &restored.bodies[2].accumulators;
        assert_eq!(slots.len(), 3);
        assert_eq!(slots[0].force, Vec3::ZERO);
        assert_eq!(slots[1].force, Vec3::X);
        assert_eq!(slots[1].torque, -Vec3::Y);
        assert_eq!(slots[2].torque, Vec3::ZERO);
        assert_eq!(restored.checkpoint().unwrap(), saved);
        for body in &mut restored.bodies {
            body.accumulators.clear();
        }
        assert_eq!(restored.checkpoint().unwrap(), before);
    }

    #[test]
    fn accumulator_records_require_valid_counts_ids_and_finite_loads() {
        let record = |ids: &[usize], count: usize, value: f64| {
            let mut w = legacy_bodies(2);
            for byte in ACCUMULATOR_TAG {
                w.u8(byte).unwrap();
            }
            w.usize(ids.len()).unwrap();
            for &id in ids {
                w.usize(id).unwrap();
                w.usize(count).unwrap();
                w.vec3(Vec3::ZERO).unwrap();
                for byte in value.to_le_bytes() {
                    w.u8(byte).unwrap();
                }
                w.f64(0.).unwrap();
                w.f64(0.).unwrap();
            }
            w.finish()
        };
        for ids in [&[][..], &[2], &[0, 0], &[1, 0]] {
            assert!(System::from_checkpoint(&record(ids, 1, 0.)).is_none());
        }
        for count in [0, 2, Body::MAX_ACCUMULATORS + 1, u32::MAX as usize] {
            assert!(System::from_checkpoint(&record(&[0], count, 0.)).is_none());
        }
        let mut world = System::from_checkpoint(&record(&[0], 1, 0.)).unwrap();
        for bad in [f64::INFINITY, f64::NAN] {
            assert!(System::from_checkpoint(&record(&[0], 1, bad)).is_none());
            world.bodies[0].accumulators[0].force.x = bad;
            assert!(world.checkpoint().is_none());
        }
        world.bodies[0]
            .accumulators
            .resize_with(Body::MAX_ACCUMULATORS + 1, || BodyAccumulator {
                force: Vec3::ZERO,
                torque: Vec3::ZERO,
            });
        world.bodies[0].accumulators[0].force = Vec3::ZERO;
        assert!(world.checkpoint().is_none());
    }

    #[test]
    fn motion_overrides_preserve_legacy_bytes_and_dormant_limits() {
        let legacy = legacy_bodies(3).finish();
        let mut world = System::from_checkpoint(&legacy).unwrap();
        assert_eq!(world.checkpoint().unwrap(), legacy);
        for body in &world.bodies {
            assert!(!body.limit_speed && body.use_gyro_torque);
            assert_eq!(body.max_linear_speed, 0.5);
            assert_eq!(body.max_angular_speed, std::f32::consts::TAU);
        }
        world.bodies[0].limit_speed = true;
        world.bodies[2].use_gyro_torque = false;
        world.bodies[2].max_linear_speed = 0.;
        world.bodies[2].max_angular_speed = f32::from_bits(1);
        let bytes = world.checkpoint().unwrap();
        // Tag and count, two id/flags records, and two f32 limits.
        assert_eq!(bytes.len(), legacy.len() + 8 + 2 * 5 + 2 * 4);
        let mut restored = System::from_checkpoint(&bytes).unwrap();
        assert!(restored.bodies[0].limit_speed);
        assert_eq!(restored.bodies[1].motion_flags(), 0);
        let b = &restored.bodies[2];
        assert!(!b.limit_speed && !b.use_gyro_torque);
        assert_eq!(b.max_linear_speed, 0.);
        assert_eq!(b.max_angular_speed.to_bits(), 1);
        assert_eq!(restored.checkpoint().unwrap(), bytes);
        restored.bodies[0].limit_speed = false;
        restored.bodies[2] = restored.bodies[1].clone();
        assert_eq!(restored.checkpoint().unwrap(), legacy);
    }

    #[test]
    fn motion_overrides_reject_invalid_and_redundant_records() {
        let record = |ids: &[usize], flags: u8, limit: Option<f32>| {
            let mut w = legacy_bodies(2);
            for byte in MOTION_TAG {
                w.u8(byte).unwrap();
            }
            w.usize(ids.len()).unwrap();
            for &id in ids {
                w.usize(id).unwrap();
                w.u8(flags).unwrap();
                if let Some(value) = limit {
                    for byte in value.to_le_bytes() {
                        w.u8(byte).unwrap();
                    }
                }
            }
            w.finish()
        };
        for ids in [&[][..], &[2], &[1, 0], &[0, 0]] {
            assert!(System::from_checkpoint(&record(ids, 1, None)).is_none());
        }
        for (flags, limit) in [
            (0, None),
            (16, None),
            (4, None),
            (4, Some(0.5)),
            (8, Some(std::f32::consts::TAU)),
            (12, Some(1.)),
        ] {
            assert!(System::from_checkpoint(&record(&[0], flags, limit)).is_none());
        }
        for bad in [-1., f32::NAN, f32::INFINITY] {
            for flags in [4, 8] {
                assert!(System::from_checkpoint(&record(&[0], flags, Some(bad))).is_none());
            }
            let mut world = System::from_checkpoint(&legacy_bodies(1).finish()).unwrap();
            world.bodies[0].max_angular_speed = bad;
            assert!(world.checkpoint().is_none());
        }
    }

    #[test]
    fn mesh_contact_mode_is_sparse_and_independent_of_contact_material() {
        let legacy = legacy_bodies(1).finish();
        let mut system = System::from_checkpoint(&legacy).unwrap();
        assert_eq!(system.mesh_contact_mode, MeshContactMode::Auto);
        assert_eq!(system.checkpoint().unwrap(), legacy);
        for custom in [false, true] {
            if custom {
                system.bodies[0].smc_material.kn = 1200.;
                system.bodies[0].collision_envelope = 0.01;
            }
            let before = system.checkpoint().unwrap();
            for (mode, code) in [
                (MeshContactMode::Patch, 1),
                (MeshContactMode::PerTriangle, 2),
                (MeshContactMode::Scalar, 3),
            ] {
                system.mesh_contact_mode = mode;
                let bytes = system.checkpoint().unwrap();
                assert_eq!(bytes.len(), before.len() + 5);
                assert_eq!(bytes[bytes.len() - 5], code);
                let mut replay = System::from_checkpoint(&bytes).unwrap();
                assert_eq!(replay.mesh_contact_mode, mode);
                assert_eq!(replay.checkpoint().unwrap(), bytes);
                replay.mesh_contact_mode = MeshContactMode::Auto;
                assert_eq!(replay.checkpoint().unwrap(), before);
                system = replay;
            }
        }
    }

    #[test]
    fn invalid_mesh_contact_mode_trailers_are_rejected() {
        for tail in [
            &b"MC01"[..],
            b"MC01\x00",
            b"MC01\x04",
            b"MC01\x01MC01\x02",
            b"MC01\x02HZ01\x01\0\0\0\0",
        ] {
            let mut w = legacy_bodies(1);
            for &byte in tail {
                w.u8(byte).unwrap();
            }
            assert!(System::from_checkpoint(&w.finish()).is_none());
        }
    }

    fn child_pair_scene() -> System {
        let mut world = System {
            mesh_contact_mode: MeshContactMode::Scalar,
            ..System::default()
        };
        let mut plate = Body::new(1., Vec3::ZERO).unwrap();
        let mesh = TriangleMesh::new(
            vec![Vec3::ZERO, Vec3::X, Vec3::Y, Vec3::X + Vec3::Y],
            vec![[0, 1, 2], [1, 3, 2]],
        )
        .unwrap();
        plate.mesh = Some(CollisionMesh::new(mesh).unwrap());
        plate.mesh_sweep_radius = 0.01;
        for _ in 0..3 {
            world.add_body(plate.clone());
        }
        let single =
            TriangleMesh::new(vec![Vec3::ZERO, Vec3::X, Vec3::Y], vec![[0, 1, 2]]).unwrap();
        plate.mesh = Some(CollisionMesh::new(single).unwrap());
        world.add_body(plate);
        world.add_body(Body::new(1., Vec3::ZERO).unwrap());
        world
    }

    #[test]
    fn child_pairs_retain_slot_order_and_keep_replaced_meshes_until_a_step() {
        let mut world = child_pair_scene();
        let legacy = world.checkpoint().unwrap();
        assert!(System::from_checkpoint(&legacy)
            .unwrap()
            .child_pairs
            .is_empty());
        world.child_pairs.entry((1, 2)).or_default().order = vec![2];
        world.child_pairs.entry((0, 2)).or_default().order = vec![3, 0, 2, 1];
        world.child_pairs.entry((0, 1)).or_default().order = vec![1, 0];
        let saved = world.checkpoint().unwrap();
        assert_eq!(saved.len(), legacy.len() + 8 + 3 * 12 + 7);
        let mut replay = System::from_checkpoint(&saved).unwrap();
        assert_eq!(replay.child_pairs, world.child_pairs);
        assert_eq!(replay.checkpoint().unwrap(), saved);
        replay.child_pairs.clear();
        assert_eq!(replay.checkpoint().unwrap(), legacy);

        // A partial set of populated slots must follow child IDs, not the
        // dispatch order. Retain the previous depth even when poses changed.
        let point = |x: f64| CachedContact {
            point: ManifoldPoint {
                local_a: x * Vec3::X,
                local_b: x * Vec3::Y,
                normal_on_b: Vec3::Z,
            },
            distance: -x / 8.,
        };
        let full = [point(3.), point(1.), point(-2.), point(0.)];
        let pair = world.child_pairs.get_mut(&(0, 2)).unwrap();
        pair.manifolds[3] = ContactManifold::from_points(&full).unwrap();
        pair.manifolds[0] = ContactManifold::from_points(&full[1..2]).unwrap();
        let cached = world.checkpoint().unwrap();
        assert_eq!(cached[..saved.len() - 4], saved[..saved.len() - 4]);
        assert_eq!(cached.len(), saved.len() + 8 + 2 * 13 + 5 * 80);
        let replay = System::from_checkpoint(&cached).unwrap();
        assert_eq!(replay.child_pairs, world.child_pairs);
        assert_eq!(replay.checkpoint().unwrap(), cached);

        // Change one collider to a single face, then remove another.
        let single = world.body(3).unwrap().mesh.clone();
        world.body_mut(0).unwrap().mesh = single;
        // The next step releases the stale slots of (0, 1) and (0, 2).
        let partial = restores_live(&world);
        assert_eq!(partial.child_pairs, world.child_pairs);
        assert_eq!(partial.child_pairs[&(1, 2)].order, [2]);
        let body = world.body_mut(1).unwrap();
        body.mesh = None;
        body.mesh_sweep_radius = 0.;
        let stale = restores_live(&world).checkpoint().unwrap();
        world.child_pairs.clear();
        assert_ne!(world.checkpoint().unwrap(), stale);
    }

    // A restored system must keep every list and cache that the next step
    // reads, including entries made stale by a body edit, and save again
    // to the same bytes. When the live world can step, the restored world
    // steps to the same bodies and saves the same bytes after the step.
    // Some scenes hold entries that name no body, which only a restore
    // can drop, so a live step that panics is not compared.
    fn restores_live(world: &System) -> System {
        let bytes = world.checkpoint().unwrap();
        let restored = System::from_checkpoint(&bytes).unwrap();
        assert!(RawHistory::of(&restored) == RawHistory::of(world));
        assert_eq!(restored.checkpoint().unwrap(), bytes);
        let step = |system: &System| {
            let mut system = system.clone();
            let ok = system.step(0.005).is_ok();
            (ok, system)
        };
        let live = std::panic::catch_unwind(std::panic::AssertUnwindSafe(|| step(world)));
        if let Ok((ok, live)) = live {
            let (replay_ok, replay) = step(&restored);
            assert_eq!(replay_ok, ok);
            for (a, b) in live.bodies.iter().zip(&replay.bodies) {
                assert_eq!(a.position, b.position);
                assert_eq!(a.velocity, b.velocity);
                assert_eq!(a.orientation, b.orientation);
                assert_eq!(a.angular_velocity, b.angular_velocity);
            }
            assert!(live.checkpoint() == replay.checkpoint());
        }
        restored
    }

    #[test]
    fn raw_history_is_sparse_exact_and_rejects_invalid_records() {
        let mut world = child_pair_scene();
        world.child_pairs.entry((0, 1)).or_default().order = vec![1, 0];
        let filtered = world.checkpoint().unwrap();
        assert!(!filtered.windows(4).any(|tag| tag == RAW_HISTORY_TAG));
        // Replacing body 0 makes the (0, 1) history stale. Only the raw
        // record keeps it for the step that releases it.
        let single = world.body(3).unwrap().mesh.clone();
        world.body_mut(0).unwrap().mesh = single;
        let saved = restores_live(&world).checkpoint().unwrap();
        let at = saved
            .windows(4)
            .position(|tag| tag == RAW_HISTORY_TAG)
            .unwrap();
        // Rebuild the checkpoint up to the record with a fresh checksum.
        let header = Writer::new(TAG).finish().len() - 4;
        let prefix = || {
            let mut w = Writer::new(TAG);
            for &byte in &saved[header..at] {
                w.u8(byte).unwrap();
            }
            w
        };
        let record = |edit: &dyn Fn(&mut RawHistory)| {
            let mut raw = RawHistory::of(&world);
            edit(&mut raw);
            let mut w = prefix();
            for byte in RAW_HISTORY_TAG {
                w.u8(byte).unwrap();
            }
            raw.write(&mut w).unwrap();
            w.finish()
        };
        assert_eq!(record(&|_| {}), saved);
        // Truncation, and a record that the filtered sections reproduce.
        let mut short = saved.clone();
        short.truncate(short.len() - 5);
        assert!(System::from_checkpoint(&short).is_none());
        let filtered = System::from_checkpoint(&prefix().finish()).unwrap();
        assert!(RawHistory::of(&filtered) != RawHistory::of(&world));
        let same = |raw: &mut RawHistory| *raw = RawHistory::of(&filtered);
        assert!(System::from_checkpoint(&record(&same)).is_none());
        // Missing bodies, unsorted caches and repeated slots.
        let edits: [&dyn Fn(&mut RawHistory); 8] = [
            &|raw| raw.dispatch_order.push((0, 9)),
            &|raw| raw.dispatch_order.push((1, 1)),
            &|raw| raw.dispatch_order.extend([(2, 1), (2, 1)]),
            &|raw| raw.mesh_order.extend([(1, 0), (1, 0)]),
            &|raw| raw.manifold_order.extend([((1, 0), 0), ((1, 0), 0)]),
            &|raw| {
                let mut later = raw.child_pairs[0].clone();
                later.0 = (1, 2);
                raw.child_pairs.insert(0, later);
            },
            &|raw| raw.child_pairs[0].1.order = vec![1, 1],
            &|raw| raw.child_pairs[0].1.order = vec![4],
        ];
        for (i, edit) in edits.into_iter().enumerate() {
            assert!(System::from_checkpoint(&record(edit)).is_none(), "{i}");
        }
    }

    // A stepped world whose committed tree no longer fits the bodies, with
    // a filter edit queued on it.
    fn stale_tree_scene() -> System {
        let mut world = child_pair_scene();
        assert!(world.set_nsc(Some(Nsc::default())));
        world.joint_solver = Solver::ChronoPsor;
        world.step(0.005).unwrap();
        assert!(world.set_collision_filter(0, 1, 0xfffd));
        let body = world.body_mut(2).unwrap();
        body.mesh = None;
        body.mesh_sweep_radius = 0.;
        world
    }

    #[test]
    fn raw_history_keeps_a_stale_tree_and_its_filter_edits() {
        let mut world = stale_tree_scene();
        let stale = RawHistory::of(&world).stale_tree.unwrap();
        assert_eq!(stale.filter_edits, [(0, 1, 0xfffd)]);
        let mut restored = restores_live(&world);
        let tree = restored.sweep.mesh_tree.as_ref().unwrap();
        assert_eq!(StaleTree::of(tree), stale);
        // A tree that fits the bodies again belongs in the MT sections.
        let mut fits = world.clone();
        fits.bodies[2] = world.bodies[1].clone();
        assert!(stale.clone().build(&fits.bodies, 0).is_none());
        assert!(stale.build(&world.bodies, 0).is_some());
        world.step(0.005).unwrap();
        restored.step(0.005).unwrap();
        assert_eq!(restored.checkpoint(), world.checkpoint());
    }

    // Without contacts the stale tree is the only state that RH01 adds.
    // A later edit that restores the collider makes the tree fit again.
    #[test]
    fn raw_history_keeps_a_stale_tree_without_contacts() {
        let mut world = child_pair_scene();
        for (i, body) in world.bodies.iter_mut().enumerate() {
            body.position = Vec3::X * (10. * i as f64);
        }
        assert!(world.set_nsc(Some(Nsc::default())));
        world.joint_solver = Solver::ChronoPsor;
        world.step(0.005).unwrap();
        assert!(world.child_pairs.is_empty() && world.sweep.mesh_order.is_empty());
        let mesh = world.bodies[2].mesh.take();
        world.bodies[2].mesh_sweep_radius = 0.;
        let mut restored = restores_live(&world);
        assert!(restored.sweep.mesh_tree.is_some());
        for system in [&mut world, &mut restored] {
            system.bodies[2].mesh = mesh.clone();
            system.bodies[2].mesh_sweep_radius = 0.01;
        }
        assert_eq!(restored.checkpoint(), world.checkpoint());
    }

    // Mutated raw records either fail to load or load into a world that
    // saves and steps without a panic.
    #[test]
    fn raw_history_reader_survives_mutated_records() {
        let world = stale_tree_scene();
        let saved = world.checkpoint().unwrap();
        let at = saved
            .windows(4)
            .position(|tag| tag == RAW_HISTORY_TAG)
            .unwrap();
        let header = Writer::new(TAG).finish().len() - 4;
        let body = &saved[header..saved.len() - 4];
        let mut seed = 0x9E37_79B9_7F4A_7C15_u64;
        let mut next = || {
            seed ^= seed << 13;
            seed ^= seed >> 7;
            seed ^= seed << 17;
            seed
        };
        let mut loaded = 0;
        for _ in 0..3000 {
            let mut bytes = body.to_vec();
            for _ in 0..1 + next() % 3 {
                let i = at - header + 4 + (next() as usize) % (body.len() - (at - header) - 4);
                bytes[i] = match next() % 4 {
                    0 => 0,
                    1 => 0xff,
                    2 => bytes[i].wrapping_add(1),
                    _ => next() as u8,
                };
            }
            let mut w = Writer::new(TAG);
            bytes.iter().for_each(|&byte| w.u8(byte).unwrap());
            let bytes = w.finish();
            let outcome = std::panic::catch_unwind(|| {
                let Some(mut system) = System::from_checkpoint(&bytes) else {
                    return false;
                };
                let _ = system.checkpoint();
                let _ = system.step(0.005);
                let _ = system.checkpoint();
                true
            });
            loaded += usize::from(outcome.expect("mutated RH01 record panicked"));
        }
        assert!(loaded > 0);
    }

    // Recompute the checksum so each case exercises the trailer reader.
    fn append_to_checkpoint(base: &[u8]) -> Writer {
        let mut r = Reader::new(base, TAG).unwrap();
        let mut w = Writer::new(TAG);
        while !r.done() {
            w.u8(r.u8().unwrap()).unwrap();
        }
        w
    }

    #[test]
    fn invalid_child_pair_trailers_are_rejected() {
        let base = child_pair_scene().checkpoint().unwrap();
        let record = |pairs: &[(usize, usize, &[u8])]| {
            let mut w = append_to_checkpoint(&base);
            for byte in CHILD_PAIRS_TAG {
                w.u8(byte).unwrap();
            }
            w.usize(pairs.len()).unwrap();
            for &(a, b, order) in pairs {
                w.usize(a).unwrap();
                w.usize(b).unwrap();
                w.bytes(order).unwrap();
            }
            w.finish()
        };
        assert!(System::from_checkpoint(&record(&[(0, 1, &[3, 0])])).is_some());
        for bytes in [
            record(&[]),
            record(&[(0, 1, &[])]),
            record(&[(0, 1, &[4])]),
            record(&[(0, 1, &[3, 0, 3])]),
            record(&[(0, 1, &[0, 1, 2, 3, 0])]),
            record(&[(1, 1, &[0])]),
            record(&[(2, 0, &[0])]),
            record(&[(0, 3, &[0])]),
            record(&[(0, 4, &[0])]),
            record(&[(0, 5, &[0])]),
            record(&[(0, 1, &[0]), (0, 1, &[1])]),
            record(&[(1, 2, &[0]), (0, 2, &[1])]),
        ] {
            assert!(System::from_checkpoint(&bytes).is_none());
        }
    }

    #[test]
    fn child_manifolds_require_ordered_active_ids_and_canonical_scalar_points() {
        let mut world = child_pair_scene();
        let no_pairs = world.checkpoint().unwrap();
        world.child_pairs.entry((0, 1)).or_default().order = vec![2, 0];
        let base = world.checkpoint().unwrap();
        let point = [0., 0., 0., 0.5, 0., 0., 0., 0., 1., -0.25];
        let record = |prefix: &[u8], entries: &[(usize, usize, u8)], points: &[[f64; 10]]| {
            let mut w = append_to_checkpoint(prefix);
            for byte in CHILD_MANIFOLDS_TAG {
                w.u8(byte).unwrap();
            }
            w.usize(entries.len()).unwrap();
            for &(a, b, id) in entries {
                w.usize(a).unwrap();
                w.usize(b).unwrap();
                w.u8(id).unwrap();
                w.usize(points.len()).unwrap();
                for &value in points.iter().flatten() {
                    for byte in value.to_le_bytes() {
                        w.u8(byte).unwrap();
                    }
                }
            }
            w.finish()
        };
        let key = (0, 1, 0);
        let valid = record(&base, &[key], &[point]);
        let restored = System::from_checkpoint(&valid).unwrap();
        assert_eq!(restored.checkpoint().unwrap(), valid);
        for bytes in [
            record(&base, &[], &[point]),
            record(&no_pairs, &[key], &[point]),
            record(&base, &[(0, 2, 0)], &[point]),
            record(&base, &[(0, 1, 1)], &[point]),
            record(&base, &[(0, 1, 4)], &[point]),
            record(&base, &[key, key], &[point]),
            record(&base, &[(0, 1, 2), key], &[point]),
            record(&base, &[key], &[]),
            record(&base, &[key], &[point; 5]),
            record(&valid, &[key], &[point]),
        ] {
            assert!(System::from_checkpoint(&bytes).is_none());
        }
        for (i, value) in [
            (0, f64::NAN),
            (3, f64::MAX),
            (8, 0.),
            (9, f64::INFINITY),
            (9, 0.1),
        ] {
            let mut bad = point;
            bad[i] = value;
            assert!(System::from_checkpoint(&record(&base, &[key], &[bad])).is_none());
        }
    }

    fn fan_mesh(count: usize) -> CollisionMesh {
        let mut vertices = vec![Vec3::Y];
        vertices.extend((0..=count).map(|i| i as f64 * Vec3::X));
        let faces = (1..=count).map(|i| [0, i, i + 1]).collect();
        CollisionMesh::new(TriangleMesh::new(vertices, faces).unwrap()).unwrap()
    }

    #[test]
    fn single_child_history_preserves_dispatch_order_and_keeps_stale_meshes() {
        let mut world = child_pair_scene();
        // Body 3 is a single face. Add a compound after it, with IDs wider
        // than the one-byte indices in the two-by-two trailer.
        let mut compound = world.body(0).unwrap().clone();
        compound.mesh = Some(fan_mesh(257));
        let id = world.add_body(compound);
        let cache = ContactManifold::from_points(&[CachedContact {
            point: ManifoldPoint {
                local_a: Vec3::X,
                local_b: Vec3::Y,
                normal_on_b: Vec3::Z,
            },
            distance: -0.125,
        }])
        .unwrap();
        let pair = world.child_pairs.entry((0, 1)).or_default();
        pair.order = vec![2];
        pair.manifolds[2] = cache.clone();
        let old = world.checkpoint().unwrap();

        world.child_pairs.entry((0, 3)).or_default().single = vec![(1, ContactManifold::default())];
        world.child_pairs.entry((3, id)).or_default().single =
            vec![(256, cache), (0, ContactManifold::default())];
        let saved = world.checkpoint().unwrap();
        assert_eq!(saved[..old.len() - 4], old[..old.len() - 4]);
        assert_eq!(saved.len(), old.len() + 8 + 2 * 12 + 3 * 8 + 80);
        let replay = System::from_checkpoint(&saved).unwrap();
        assert_eq!(replay.child_pairs, world.child_pairs);
        assert_eq!(replay.checkpoint().unwrap(), saved);

        // Shrinking the compound invalidates the pair containing face 256.
        let smaller = world.body(0).unwrap().mesh.clone();
        // The stale slots stay until the next step releases them.
        world.body_mut(id).unwrap().mesh = smaller.clone();
        let saved = restores_live(&world).checkpoint().unwrap();
        world.child_pairs.remove(&(3, id));
        assert_ne!(world.checkpoint().unwrap(), saved);
        // A former single-triangle pair cannot become a CP01 entry.
        world.body_mut(3).unwrap().mesh = smaller;
        let saved = restores_live(&world).checkpoint().unwrap();
        world.child_pairs.remove(&(0, 3));
        assert_ne!(world.checkpoint().unwrap(), saved);
    }

    fn single_record(
        tag: [u8; 4],
        prefix: &[u8],
        entries: &[(usize, usize, &[usize])],
        n: usize,
        depth: f64,
    ) -> Vec<u8> {
        let mut w = append_to_checkpoint(prefix);
        for byte in tag {
            w.u8(byte).unwrap();
        }
        w.usize(entries.len()).unwrap();
        for &(a, b, ids) in entries {
            w.usize(a).unwrap();
            w.usize(b).unwrap();
            w.usize(ids.len()).unwrap();
            for &id in ids {
                w.usize(id).unwrap();
                w.usize(n).unwrap();
                for _ in 0..n {
                    w.vec3(Vec3::X).unwrap();
                    w.vec3(Vec3::Y).unwrap();
                    w.vec3(Vec3::Z).unwrap();
                    w.f64(depth).unwrap();
                }
            }
        }
        w.finish()
    }

    #[test]
    fn primitive_children_keep_order_and_invalidated_slots() {
        let mut world = child_pair_scene();
        let box_id = world.add_body(Body::cuboid(1., Vec3::ZERO, Vec3::new(1., 1., 1.)).unwrap());
        let cylinder = world.add_body(Body::cylinder(1., Vec3::ZERO, 0.2, 0.5).unwrap());
        let mut compound = world.body(0).unwrap().clone();
        compound.mesh = Some(fan_mesh(257));
        let mesh = world.add_body(compound);
        // Both older sections must retain their original byte layout.
        world.child_pairs.entry((0, 3)).or_default().single = vec![(0, Default::default())];
        world.child_pairs.entry((1, mesh)).or_default().multiple =
            vec![((0, 1), Default::default())];
        let old = world.checkpoint().unwrap();
        let point = CachedContact {
            point: ManifoldPoint {
                local_a: Vec3::X,
                local_b: Vec3::Y,
                normal_on_b: Vec3::Z,
            },
            distance: -0.125,
        };
        let cache = ContactManifold::from_points(&[point]).unwrap();
        let first = world.child_pairs.entry((0, box_id)).or_default();
        first.primitive = true;
        first.single = vec![(1, cache.clone()), (0, Default::default())];
        let second = world.child_pairs.entry((cylinder, mesh)).or_default();
        second.primitive = true;
        second.single = vec![(256, cache)];
        let saved = world.checkpoint().unwrap();
        assert_eq!(saved[..old.len() - 4], old[..old.len() - 4]);
        assert_eq!(&saved[old.len() - 4..old.len()], b"PC01");
        let replay = System::from_checkpoint(&saved).unwrap();
        assert_eq!(replay.child_pairs, world.child_pairs);
        assert_eq!(replay.checkpoint().unwrap(), saved);
        // CS01 and PC01 share the single-slot layout. Replacing a
        // primitive with a one-face mesh must not reinterpret the history.
        let mut swapped = replay;
        swapped.bodies.swap(3, box_id);
        let bytes = restores_live(&swapped).checkpoint().unwrap();
        swapped.child_pairs.remove(&(0, 3));
        swapped.child_pairs.remove(&(0, box_id));
        assert_ne!(swapped.checkpoint().unwrap(), bytes);
        // Direct shape changes make the affected history stale.
        world.bodies[mesh].mesh = Some(fan_mesh(4));
        world.bodies[box_id] = Body::new(1., Vec3::ZERO).unwrap();
        let saved = restores_live(&world).checkpoint().unwrap();
        world.child_pairs.remove(&(0, box_id));
        world.child_pairs.remove(&(cylinder, mesh));
        assert_ne!(world.checkpoint().unwrap(), saved);
    }

    #[test]
    fn primitive_child_trailer_requires_compound_and_one_point_at_most() {
        let mut world = child_pair_scene();
        let probe = world.add_body(Body::cylinder(1., Vec3::ZERO, 0.2, 0.5).unwrap());
        let capsule = world.add_body(Body::capsule(1., Vec3::ZERO, 0.25, 0.5).unwrap());
        let empty = world.add_body(Body::new(1., Vec3::ZERO).unwrap());
        world.bodies[4].radius = 0.1;
        let base = world.checkpoint().unwrap();
        let record = |entries: &[(usize, usize, &[usize])], n: usize| {
            single_record(PRIMITIVE_CHILD_TAG, &base, entries, n, -0.125)
        };
        let key: (usize, usize, &[usize]) = (0, probe, &[1, 0]);
        let valid = record(&[(0, 4, &[1]), key, (0, capsule, &[0])], 1);
        let replay = System::from_checkpoint(&valid).unwrap();
        assert_eq!(replay.checkpoint().unwrap(), valid);
        for bytes in [
            record(&[], 0),
            record(&[key], 2),
            record(&[key, key], 0),
            record(&[(0, probe, &[2])], 0),
            record(&[(0, probe, &[1, 1])], 1),
            record(&[(0, 3, &[1])], 0),
            record(&[(0, empty, &[1])], 0),
            record(&[(0, 4, &[1])], 2),
            record(&[(0, capsule, &[0])], 2),
            record(&[(3, probe, &[0])], 0),
            record(&[(probe, 0, &[0])], 0),
            single_record(SINGLE_CHILD_TAG, &base, &[key], 1, 0.),
            single_record(PRIMITIVE_CHILD_TAG, &valid, &[key], 1, 0.),
            single_record(PRIMITIVE_CHILD_TAG, &base, &[key], 1, 0.1),
        ] {
            assert!(System::from_checkpoint(&bytes).is_none());
        }
    }

    #[test]
    fn single_child_trailer_requires_sorted_pairs_unique_faces_and_valid_points() {
        let mut world = child_pair_scene();
        let single = world.body(3).unwrap().clone();
        world.add_body(single);
        let base = world.checkpoint().unwrap();
        let record = |prefix: &[u8], entries: &[(usize, usize, &[usize])], n: usize, depth: f64| {
            single_record(SINGLE_CHILD_TAG, prefix, entries, n, depth)
        };
        let key: (usize, usize, &[usize]) = (0, 3, &[1, 0]);
        let valid = record(&base, &[key], 0, 0.);
        let replay = System::from_checkpoint(&valid).unwrap();
        assert_eq!(replay.checkpoint().unwrap(), valid);
        for bytes in [
            record(&base, &[], 0, 0.),
            record(&base, &[(0, 3, &[])], 0, 0.),
            record(&base, &[(0, 3, &[2])], 0, 0.),
            record(&base, &[(0, 3, &[1, 1])], 0, 0.),
            record(&base, &[(0, 1, &[0])], 0, 0.),
            record(&base, &[(3, 5, &[0])], 0, 0.),
            record(&base, &[(3, 0, &[0])], 0, 0.),
            record(&base, &[(3, 4, &[0])], 0, 0.),
            record(&base, &[(3, 6, &[0])], 0, 0.),
            record(&base, &[key, key], 0, 0.),
            record(&base, &[(1, 3, &[0]), key], 0, 0.),
            record(&base, &[key], 5, 0.),
            record(&base, &[key], 1, 0.1),
            record(&valid, &[key], 0, 0.),
        ] {
            assert!(System::from_checkpoint(&bytes).is_none());
        }
    }

    #[test]
    fn multiple_child_history_preserves_order_and_keeps_stale_pairs() {
        let mut world = child_pair_scene();
        let plate = world.body(0).unwrap().clone();
        let mut compound = plate.clone();
        compound.mesh = Some(fan_mesh(257));
        let a = world.add_body(compound);
        let b = world.add_body(plate);
        let empty = ContactManifold::default();
        let cache = ContactManifold::from_points(&[CachedContact {
            point: ManifoldPoint {
                local_a: Vec3::Y,
                local_b: Vec3::X,
                normal_on_b: Vec3::Z,
            },
            distance: -0.125,
        }])
        .unwrap();
        world.child_pairs.entry((0, 3)).or_default().single = vec![(1, cache.clone())];
        let old = world.checkpoint().unwrap();
        world.child_pairs.entry((0, a)).or_default().multiple = vec![
            ((1, 256), cache),
            ((1, 0), empty.clone()),
            ((0, 0), empty.clone()),
        ];
        world.child_pairs.entry((a, b)).or_default().multiple = vec![((2, 1), empty)];
        let saved = world.checkpoint().unwrap();
        assert_eq!(saved[..old.len() - 4], old[..old.len() - 4]);
        assert_eq!(saved.len(), old.len() + 8 + 2 * 12 + 4 * 12 + 80);
        let replay = System::from_checkpoint(&saved).unwrap();
        assert_eq!(replay.child_pairs, world.child_pairs);
        assert_eq!(replay.checkpoint().unwrap(), saved);

        // Face 256 no longer exists, but (2, 1) remains in range.
        world.body_mut(a).unwrap().mesh = Some(fan_mesh(3));
        let saved = restores_live(&world).checkpoint().unwrap();
        world.child_pairs.remove(&(0, a));
        assert_ne!(world.checkpoint().unwrap(), saved);
        world.body_mut(a).unwrap().mesh = Some(fan_mesh(2));
        let saved = restores_live(&world).checkpoint().unwrap();
        world.child_pairs.remove(&(a, b));
        assert_ne!(world.checkpoint().unwrap(), saved);
    }

    #[test]
    fn multiple_child_trailer_checks_both_indices_and_slot_limit() {
        let mut world = child_pair_scene();
        let mut fan = world.body(0).unwrap().clone();
        fan.mesh = Some(fan_mesh(257));
        let a = world.add_body(fan.clone());
        let b = world.add_body(fan);
        let base = world.checkpoint().unwrap();
        let record = |pairs: &[(usize, usize)], slots: &[(usize, usize)], distance: Option<f64>| {
            let mut w = append_to_checkpoint(&base);
            for byte in MULTIPLE_CHILD_TAG {
                w.u8(byte).unwrap();
            }
            w.usize(pairs.len()).unwrap();
            for &(i, j) in pairs {
                w.usize(i).unwrap();
                w.usize(j).unwrap();
                w.usize(slots.len()).unwrap();
                for &(m, n) in slots {
                    w.usize(m).unwrap();
                    w.usize(n).unwrap();
                    w.usize(usize::from(distance.is_some())).unwrap();
                    if let Some(depth) = distance {
                        w.vec3(Vec3::X).unwrap();
                        w.vec3(Vec3::Y).unwrap();
                        w.vec3(Vec3::Z).unwrap();
                        w.f64(depth).unwrap();
                    }
                }
            }
            w.finish()
        };
        let key = (0, a);
        let valid = record(&[key], &[(1, 256), (0, 1)], Some(-0.5));
        let replay = System::from_checkpoint(&valid).unwrap();
        assert_eq!(replay.checkpoint().unwrap(), valid);
        for bytes in [
            record(&[], &[(0, 0)], None),
            record(&[key], &[], None),
            record(&[key], &[(2, 0)], None),
            record(&[key], &[(0, 257)], None),
            record(&[key], &[(1, 1), (1, 1)], None),
            record(&[(0, 1)], &[(0, 0)], None),
            record(&[(3, a)], &[(0, 0)], None),
            record(&[(4, a)], &[(0, 0)], None),
            record(&[(a, 0)], &[(0, 0)], None),
            record(&[key, key], &[(0, 0)], None),
            record(&[(1, a), key], &[(0, 0)], None),
            record(&[key], &[(0, 0)], Some(0.1)),
        ] {
            assert!(System::from_checkpoint(&bytes).is_none());
        }
        // All face pairs are unique and in range, but their count is too high.
        let slots: Vec<_> = (0..=CollisionMesh::MAX_ELEMENTS)
            .map(|i| (i / 257, i % 257))
            .collect();
        let oversized = record(&[(a, b)], &slots, None);
        assert!(System::from_checkpoint(&oversized).is_none());
    }

    fn mesh_tree_scene() -> System {
        let mut world = System {
            mesh_contact_mode: MeshContactMode::Scalar,
            joint_solver: Solver::BarzilaiBorweinContact,
            ..System::default()
        };
        assert!(world.set_nsc(Some(Nsc::default())));
        let mut plate = Body::new(1., Vec3::ZERO).unwrap();
        plate.mesh = Some(fan_mesh(1));
        plate.mesh_sweep_radius = 0.01;
        for fixed in [true, false, true] {
            plate.fixed = fixed;
            world.add_body(plate.clone());
        }
        world
    }

    fn mesh_order_scene() -> System {
        let mut world = mesh_tree_scene();
        let mut plate = world.body(1).unwrap().clone();
        world.add_body(plate.clone());
        plate.fixed = true;
        plate.mesh = Some(fan_mesh(2));
        world.add_body(plate);
        world.add_body(Body::new(1., Vec3::ZERO).unwrap());
        world
    }

    #[test]
    fn mesh_order_keeps_dispatch_sequence_and_skips_invalidated_pairs() {
        let mut world = mesh_order_scene();
        let old = world.checkpoint().unwrap();
        assert!(System::from_checkpoint(&old)
            .unwrap()
            .sweep
            .mesh_order
            .is_empty());
        world.sweep.mesh_order = vec![(3, 2), (1, 0), (1, 2), (3, 0)];
        let saved = world.checkpoint().unwrap();
        assert_eq!(saved[..old.len() - 4], old[..old.len() - 4]);
        assert_eq!(saved.len(), old.len() + 8 + 4 * 8);
        let replay = System::from_checkpoint(&saved).unwrap();
        assert_eq!(replay.sweep.mesh_order, world.sweep.mesh_order);
        assert_eq!(replay.checkpoint().unwrap(), saved);

        world.body_mut(0).unwrap().mesh = None;
        world.body_mut(0).unwrap().mesh_sweep_radius = 0.;
        world.sweep.mesh_order.push((usize::MAX, 2));
        let partial = System::from_checkpoint(&world.checkpoint().unwrap()).unwrap();
        assert_eq!(partial.sweep.mesh_order, [(3, 2), (1, 2)]);
        world.body_mut(2).unwrap().mesh = None;
        world.body_mut(2).unwrap().mesh_sweep_radius = 0.;
        let stale = world.checkpoint().unwrap();
        world.sweep.mesh_order.clear();
        assert_eq!(world.checkpoint().unwrap(), stale);
    }

    #[test]
    fn mesh_order_switches_tags_without_regrouping_pairs() {
        let mut world = mesh_tree_scene();
        let at = world.checkpoint().unwrap().len() - 4;
        world.sweep.mesh_order = vec![(1, 2), (1, 0)];
        let original = world.checkpoint().unwrap();
        assert_eq!(&original[at..at + 4], b"MP01");

        world.body_mut(0).unwrap().fixed = false;
        world.sweep.mesh_order.push((0, 2));
        let mixed = world.checkpoint().unwrap();
        assert_eq!(&mixed[at..at + 4], b"MP02");
        let mut replay = System::from_checkpoint(&mixed).unwrap();
        assert_eq!(replay.sweep.mesh_order, [(1, 2), (1, 0), (0, 2)]);
        assert_eq!(replay.checkpoint().unwrap(), mixed);

        // A now-fixed first endpoint invalidates (0, 2) for the filtered
        // sections. Until a step drops it, the restore keeps the live list.
        replay.body_mut(0).unwrap().fixed = true;
        let fixed = restores_live(&replay).checkpoint().unwrap();
        assert_eq!(fixed[..original.len() - 4], original[..original.len() - 4]);
    }

    #[test]
    fn compound_pairs_keep_separate_dispatch_order_and_stale_slots() {
        let mut world = mesh_tree_scene();
        world.body_mut(0).unwrap().mesh = Some(fan_mesh(2));
        world.body_mut(0).unwrap().fixed = false;
        world.sweep.mesh_order = vec![(1, 0), (0, 2), (1, 2)];
        world.sweep.dispatch_order = vec![(1, 2), (1, 0)];
        let saved = world.checkpoint().unwrap();
        let mut restored = System::from_checkpoint(&saved).unwrap();
        assert_eq!(restored.sweep.mesh_order, world.sweep.mesh_order);
        assert_eq!(restored.sweep.dispatch_order, world.sweep.dispatch_order);
        assert_eq!(restored.checkpoint().unwrap(), saved);

        restored.sweep.dispatch_order.push((0, usize::MAX));
        restored.sweep.mesh_order.remove(0);
        restored.body_mut(2).unwrap().mesh = Some(fan_mesh(2));
        let partial = restores_live(&restored);
        assert_eq!(partial.sweep.mesh_order, restored.sweep.mesh_order);
        // The record omits the entry that names no body.
        assert_eq!(
            partial.sweep.dispatch_order,
            restored.sweep.dispatch_order[..2]
        );

        restored.body_mut(0).unwrap().mesh = Some(fan_mesh(1));
        restored.body_mut(2).unwrap().mesh = Some(fan_mesh(1));
        let stale = restores_live(&restored).checkpoint().unwrap();
        restored.sweep.dispatch_order.clear();
        assert_ne!(restored.checkpoint().unwrap(), stale);
    }

    #[test]
    fn mesh_order_rejects_empty_duplicate_or_invalid_pairs() {
        let base = mesh_order_scene().checkpoint().unwrap();
        let section = |prefix: &[u8], tag: [u8; 4], pairs: &[(usize, usize)]| {
            let mut w = append_to_checkpoint(prefix);
            for byte in tag {
                w.u8(byte).unwrap();
            }
            w.usize(pairs.len()).unwrap();
            for &(moving, fixed) in pairs {
                w.usize(moving).unwrap();
                w.usize(fixed).unwrap();
            }
            w.finish()
        };
        let record =
            |prefix: &[u8], pairs: &[(usize, usize)]| section(prefix, MESH_ORDER_TAG, pairs);
        let extended =
            |prefix: &[u8], pairs: &[(usize, usize)]| section(prefix, MOVING_MESH_ORDER_TAG, pairs);
        let compound = |prefix: &[u8], pairs: &[(usize, usize)]| {
            section(prefix, COMPOUND_MESH_ORDER_TAG, pairs)
        };
        let dispatch =
            |prefix: &[u8], pairs: &[(usize, usize)]| section(prefix, DISPATCH_ORDER_TAG, pairs);
        let moving = extended(&base, &[(3, 1)]);
        let valid = record(&base, &[(1, 2)]);
        let mixed = compound(&base, &[(1, 4), (3, 1), (3, 2)]);
        let slots = dispatch(&mixed, &[(3, 2), (1, 4)]);
        for bytes in [
            mixed.clone(),
            slots.clone(),
            dispatch(&valid, &[(1, 2)]),
            dispatch(&moving, &[(3, 1)]),
        ] {
            assert_eq!(
                System::from_checkpoint(&bytes)
                    .unwrap()
                    .checkpoint()
                    .unwrap(),
                bytes
            );
        }
        let direct_only = record(&mesh_tree_scene().checkpoint().unwrap(), &[(1, 0)]);
        assert_eq!(
            System::from_checkpoint(&moving)
                .unwrap()
                .checkpoint()
                .unwrap(),
            moving
        );
        assert_eq!(
            System::from_checkpoint(&valid)
                .unwrap()
                .checkpoint()
                .unwrap(),
            valid
        );
        for bytes in [
            record(&base, &[]),
            record(&base, &[(1, 2), (3, 2), (1, 2)]),
            record(&base, &[(1, 1)]),
            record(&base, &[(2, 1)]),
            record(&base, &[(2, 0)]),
            record(&base, &[(1, 3)]),
            record(&base, &[(1, 4)]),
            record(&base, &[(5, 0)]),
            record(&base, &[(6, 0)]),
            record(&base, &[(1, 6)]),
            record(&valid, &[(3, 0)]),
            record(&base, &[(3, 1)]),
            extended(&base, &[]),
            extended(&base, &[(3, 2)]),
            extended(&base, &[(1, 3)]),
            extended(&base, &[(3, 1), (3, 1)]),
            extended(&base, &[(3, 1), (1, 1)]),
            extended(&base, &[(3, 1), (0, 1)]),
            extended(&base, &[(3, 1), (3, 4)]),
            extended(&base, &[(3, 1), (3, 6)]),
            extended(&valid, &[(3, 1)]),
            extended(&moving, &[(3, 1)]),
            record(&moving, &[(3, 0)]),
            compound(&base, &[]),
            compound(&base, &[(1, 2), (3, 1)]),
            compound(&base, &[(4, 1)]),
            compound(&base, &[(1, 4), (1, 4)]),
            compound(&moving, &[(1, 4)]),
            compound(&valid, &[(1, 4)]),
            dispatch(&base, &[(1, 4)]),
            dispatch(&direct_only, &[(1, 0)]),
            dispatch(&mixed, &[]),
            dispatch(&mixed, &[(1, 4), (1, 4)]),
            dispatch(&mixed, &[(1, 2)]),
            dispatch(&mixed, &[(1, 3)]),
            dispatch(&mixed, &[(3, 1), (1, 4), (3, 2), (1, 0)]),
            dispatch(&slots, &[(3, 1)]),
        ] {
            assert!(System::from_checkpoint(&bytes).is_none());
        }
    }

    #[test]
    fn manifold_order_tracks_each_child_and_survives_mesh_edits() {
        let mut world = mesh_order_scene();
        world.body_mut(0).unwrap().mesh = Some(fan_mesh(2));
        world.body_mut(4).unwrap().fixed = false;
        world.sweep.mesh_order = vec![(1, 2), (4, 0), (4, 3), (3, 0)];
        world.sweep.dispatch_order = vec![(4, 0), (3, 0), (1, 2)];
        world.child_pairs.entry((0, 4)).or_default().order = vec![3, 1];
        world.child_pairs.entry((0, 3)).or_default().single =
            vec![(1, Default::default()), (0, Default::default())];
        let legacy = world.checkpoint().unwrap();
        let old = System::from_checkpoint(&legacy).unwrap();
        assert!(old.sweep.manifold_order.is_empty());
        assert_eq!(old.checkpoint().unwrap(), legacy);

        let slots = [
            ((4, 0), 1),
            ((3, 0), 0),
            ((1, 2), 0),
            ((4, 0), 3),
            ((3, 0), 1),
        ];
        world.sweep.manifold_order = slots.to_vec();
        let saved = world.checkpoint().unwrap();
        assert_eq!(saved.len(), legacy.len() + 8 + 9 * slots.len());
        let mut restored = System::from_checkpoint(&saved).unwrap();
        assert_eq!(restored.sweep.manifold_order, slots);
        assert_eq!(restored.checkpoint().unwrap(), saved);

        restored.body_mut(4).unwrap().mesh = Some(fan_mesh(3));
        restored
            .sweep
            .manifold_order
            .push(((usize::MAX, 0), u64::MAX));
        // Slots 0 and 3 stay until the next step releases them, so the
        // restore keeps them and the order of the survivors.
        let edited = restores_live(&restored);
        assert_eq!(
            edited.sweep.manifold_order,
            restored.sweep.manifold_order[..5]
        );
        assert_eq!(edited.sweep.dispatch_order, restored.sweep.dispatch_order);

        let section = |base: &[u8], slots: &[ManifoldSlot]| {
            let mut w = append_to_checkpoint(base);
            for byte in MANIFOLD_ORDER_TAG {
                w.u8(byte).unwrap();
            }
            w.usize(slots.len()).unwrap();
            for &((a, b), id) in slots {
                w.usize(a).unwrap();
                w.usize(b).unwrap();
                w.u8(u8::try_from(id).unwrap()).unwrap();
            }
            w.finish()
        };
        assert_eq!(section(&legacy, &slots), saved);
        for (i, bad) in [
            (0, slots[3]),
            (0, ((4, 0), 2)),
            (0, ((4, 0), 255)),
            (1, ((3, 0), 2)),
            (2, ((1, 2), 1)),
            (2, ((4, 3), 0)),
            (2, ((2, 1), 0)),
        ] {
            let mut malformed = slots;
            malformed[i] = bad;
            assert!(System::from_checkpoint(&section(&legacy, &malformed)).is_none());
        }
        assert!(System::from_checkpoint(&section(&legacy, &[])).is_none());
        assert!(System::from_checkpoint(&section(&legacy, &slots[..4])).is_none());
        assert!(System::from_checkpoint(&section(&saved, &slots)).is_none());
        world.sweep.manifold_order.clear();
        world.child_pairs.clear();
        assert!(System::from_checkpoint(&section(&world.checkpoint().unwrap(), &slots)).is_none());
        world.sweep.dispatch_order.clear();
        assert!(System::from_checkpoint(&section(&world.checkpoint().unwrap(), &slots)).is_none());
    }

    #[test]
    fn large_mesh_slots_use_both_face_indices_and_keep_stale_histories() {
        let mut world = mesh_order_scene();
        world.body_mut(0).unwrap().mesh = Some(fan_mesh(257));
        world.body_mut(4).unwrap().fixed = false;
        world.sweep.mesh_order = vec![(4, 0), (1, 0), (1, 2), (4, 3)];
        world.sweep.dispatch_order = vec![(4, 0), (1, 2), (1, 0), (4, 3)];
        world.child_pairs.entry((0, 4)).or_default().multiple =
            vec![((256, 1), Default::default()), ((0, 1), Default::default())];
        world.child_pairs.entry((0, 1)).or_default().single =
            vec![(0, Default::default()), (256, Default::default())];
        world.child_pairs.entry((3, 4)).or_default().single = vec![(1, Default::default())];
        let base = world.checkpoint().unwrap();
        let proxies = base.len() - 4 - 2 * (8 + 8 * 4);
        assert_eq!(&base[proxies..proxies + 4], b"MP04");
        assert_eq!(
            System::from_checkpoint(&base)
                .unwrap()
                .checkpoint()
                .unwrap(),
            base
        );

        let packed = (256_u64 << 32) | 1;
        let slots = [
            ((4, 0), packed),
            ((1, 2), 0),
            ((1, 0), 256),
            ((4, 3), 1),
            ((4, 0), 1),
            ((1, 0), 0),
        ];
        world.sweep.manifold_order = slots.to_vec();
        let saved = world.checkpoint().unwrap();
        let trailer = base.len() - 4;
        assert_eq!(&saved[trailer..trailer + 4], b"MD03");
        assert_eq!(saved.len(), base.len() + 8 + 16 * slots.len());
        let mut restored = System::from_checkpoint(&saved).unwrap();
        assert_eq!(restored.sweep.manifold_order, slots);
        assert_eq!(restored.checkpoint().unwrap(), saved);

        // The mesh remains a large proxy, but neither history referencing
        // face 256 can be saved. The surviving slots fit MD02 again.
        restored.body_mut(0).unwrap().mesh = Some(fan_mesh(3));
        // The stale wide slots stay in the restore until a step.
        let replay = restores_live(&restored);
        assert_eq!(replay.sweep.mesh_order, world.sweep.mesh_order);
        assert_eq!(replay.sweep.manifold_order, restored.sweep.manifold_order);

        let wide = |base: &[u8], records: &[ManifoldSlot]| {
            let mut w = append_to_checkpoint(base);
            for byte in WIDE_MANIFOLD_ORDER_TAG {
                w.u8(byte).unwrap();
            }
            w.usize(records.len()).unwrap();
            for &((a, b), id) in records {
                w.usize(a).unwrap();
                w.usize(b).unwrap();
                w.i64(id as i64).unwrap();
            }
            w.finish()
        };
        assert_eq!(wide(&base, &slots), saved);
        for id in [0, 1, 256, (1 << 32) | 256, packed + 1, u64::MAX] {
            let mut bad = slots;
            bad[0].1 = id;
            assert!(System::from_checkpoint(&wide(&base, &bad)).is_none());
        }
        assert!(System::from_checkpoint(&wide(&base, &slots[..5])).is_none());
        assert!(System::from_checkpoint(&wide(&saved, &slots)).is_none());
        let mut small = replay;
        let old_slots = std::mem::take(&mut small.sweep.manifold_order);
        assert!(System::from_checkpoint(&wide(&small.checkpoint().unwrap(), &old_slots)).is_none());
    }

    #[test]
    fn inactive_large_mesh_does_not_widen_direct_slots() {
        let mut world = mesh_tree_scene();
        world.body_mut(0).unwrap().mesh = Some(fan_mesh(4));
        let prefix = world.checkpoint().unwrap();
        let at = prefix.len() - 4;
        world.sweep.mesh_order = vec![(1, 2)];
        world.sweep.dispatch_order = vec![(1, 2)];
        world.sweep.manifold_order = vec![((1, 2), 0)];
        let saved = world.checkpoint().unwrap();
        assert_eq!(&saved[at..at + 4], b"MP01");
        assert_eq!(&saved[at + 16..at + 20], b"MD01");
        assert_eq!(&saved[at + 32..at + 36], b"MD02");
        assert_eq!(
            System::from_checkpoint(&saved)
                .unwrap()
                .checkpoint()
                .unwrap(),
            saved
        );

        let section = |tag: [u8; 4], b| {
            let mut w = append_to_checkpoint(&prefix);
            write_order(&mut w, tag, [(1, b)].into_iter()).unwrap();
            w.finish()
        };
        assert!(System::from_checkpoint(&section(COMPOUND_MESH_ORDER_TAG, 0)).is_none());
        assert!(System::from_checkpoint(&section(LARGE_MESH_ORDER_TAG, 2)).is_none());
    }

    #[test]
    fn two_leaf_tree_replays_through_pending_third_mesh() {
        let mut world = mesh_tree_scene();
        let third = world.bodies.pop().unwrap();
        world.gravity = Vec3::ZERO;
        let dt = 1. / 256.;
        world.step(dt).unwrap();
        assert_eq!(world.sweep.mesh_order, [(1, 0)]);
        let tree = world.sweep.mesh_tree.as_ref().unwrap();
        let snapshot = tree.snapshot();
        assert_eq!(tree.leaf_count(), 2);
        assert_eq!(tree.cleanup, 0);
        let saved = world.checkpoint().unwrap();
        // Tag, path, cursor, node count, three node flags and two leaves.
        let tree_bytes = 16 + 3 + 2 * (4 + 6 * 8);
        let start = saved.len() - 4 - tree_bytes;
        assert_eq!(&saved[start..start + 4], b"MT01");
        let mut replay = System::from_checkpoint(&saved).unwrap();
        assert_eq!(replay.checkpoint().unwrap(), saved);
        assert_eq!(
            replay.sweep.mesh_tree.as_ref().unwrap().snapshot(),
            snapshot
        );

        world.add_body(third.clone());
        replay.add_body(third);
        let pending = world.checkpoint().unwrap();
        let at = pending.len() - 4 - tree_bytes - 4;
        assert_eq!(&pending[at..at + 4], b"MT03");
        assert_eq!(
            &pending[at + 4..pending.len() - 8],
            &saved[start + 4..saved.len() - 4]
        );
        assert_eq!(&pending[pending.len() - 8..pending.len() - 4], &[0; 4]);
        assert_eq!(replay.checkpoint().unwrap(), pending);
        let mut resumed = System::from_checkpoint(&pending).unwrap();
        assert_eq!(resumed.checkpoint().unwrap(), pending);
        world.step(dt).unwrap();
        resumed.step(dt).unwrap();
        assert_eq!(resumed.sweep.mesh_tree.as_ref().unwrap().leaf_count(), 3);
        assert_eq!(resumed.checkpoint().unwrap(), world.checkpoint().unwrap());
    }

    #[test]
    fn fixed_compounds_refresh_child_slots_after_filter_edits() {
        let mut world = mesh_tree_scene();
        world.gravity = Vec3::ZERO;
        for body in &mut world.bodies {
            body.fixed = true;
            body.mesh = Some(fan_mesh(2));
        }
        let dt = 1. / 256.;
        world.step(dt).unwrap();
        assert_eq!(world.child_pairs.len(), 3);
        for (family, mask, count) in [(0, 0, 1), (0, u16::MAX, 3), (1, u16::MAX, 3)] {
            world.bodies[1].family = family;
            world.bodies[1].mask = mask;
            let mut replay = System::from_checkpoint(&world.checkpoint().unwrap()).unwrap();
            world.step(dt).unwrap();
            replay.step(dt).unwrap();
            assert_eq!(world.checkpoint().unwrap(), replay.checkpoint().unwrap());
            assert_eq!(world.child_pairs.len(), count);
            assert_eq!(world.sweep.dispatch_order.len(), count);
            assert_eq!(world.sweep.manifold_order.len(), 4 * count);
            assert!(world.contacts().unwrap().is_empty());
            if mask == 0 {
                assert_eq!(world.sweep.dispatch_order, [(0, 2)]);
            }
        }
    }

    fn tangent_supports() -> System {
        let mut world = mesh_tree_scene();
        world.gravity = Vec3::ZERO;
        let mesh = CollisionMesh::new(
            TriangleMesh::new(vec![Vec3::ZERO, Vec3::X, Vec3::Y], vec![[0, 1, 2]]).unwrap(),
        )
        .unwrap();
        for (id, body) in world.bodies.iter_mut().enumerate() {
            body.fixed = id != 2;
            body.mesh = Some(mesh.clone());
            body.mesh_sweep_radius = 1. / 32.;
            // Tangent at the sweep only: no envelope.
            body.collision_envelope = 0.;
        }
        world.bodies[2].position.z = 1. / 16.;
        let dt = 1. / 256.;
        world.step(dt).unwrap();
        assert_eq!(world.sweep.mesh_order, [(2, 1), (2, 0)]);
        world
    }

    #[test]
    fn ordered_filter_setters_survive_restore_between_calls() {
        for (edits, expected) in [
            ([(0, 1), (1, 1)], [0, 0, 0, 1, 1, 1]),
            ([(1, 1), (0, 1)], [1, 1, 1, 0, 0, 0]),
            ([(1, 0), (1, u16::MAX)], [0, 0, 0, 1, 1, 1]),
        ] {
            let mut world = tangent_supports();
            let initial = world.checkpoint().unwrap();
            assert!(!world.set_collision_filter(3, 0, 1));
            assert!(!world.set_collision_filter(0, 16, 1));
            assert_eq!(world.checkpoint().unwrap(), initial);
            let mut replay = System::from_checkpoint(&initial).unwrap();
            for (id, mask) in edits {
                assert!(world.set_collision_filter(id, 0, mask));
                assert!(replay.set_collision_filter(id, 0, mask));
                replay = System::from_checkpoint(&replay.checkpoint().unwrap()).unwrap();
                assert_eq!(world.checkpoint().unwrap(), replay.checkpoint().unwrap());
            }
            for scene in [&mut world, &mut replay] {
                scene.bodies[2].position.z = 3. / 64.;
                let pending = scene.checkpoint().unwrap();
                let hits = scene.contacts().unwrap();
                assert_eq!(hits.iter().map(|h| h.b).collect::<Vec<_>>(), expected);
                assert_eq!(scene.checkpoint().unwrap(), pending);
                scene.step(1. / 256.).unwrap();
                assert!(scene
                    .sweep
                    .mesh_tree
                    .as_ref()
                    .unwrap()
                    .filter_edits
                    .is_empty());
            }
            assert_eq!(world.checkpoint().unwrap(), replay.checkpoint().unwrap());
        }
    }

    #[test]
    fn mask_rebind_reorders_supports_even_after_pending_restore() {
        let mut world = tangent_supports();
        let dt = 1. / 256.;
        for (mask, expected) in [(0, &[(2, 0)][..]), (u16::MAX, &[(2, 0), (2, 1)])] {
            world.bodies[1].mask = mask;
            let pending = world.checkpoint().unwrap();
            assert!(world.contacts().unwrap().is_empty());
            assert_eq!(world.checkpoint().unwrap(), pending);
            let mut restored = System::from_checkpoint(&pending).unwrap();
            world.step(dt).unwrap();
            restored.step(dt).unwrap();
            assert_eq!(world.sweep.mesh_order, expected);
            assert_eq!(world.checkpoint().unwrap(), restored.checkpoint().unwrap());
        }
        world.bodies[2].position.z = 3. / 64.;
        let hits = world.contacts().unwrap();
        assert_eq!(
            hits.iter().map(|h| h.b).collect::<Vec<_>>(),
            [0, 0, 0, 1, 1, 1]
        );
        assert!(hits
            .iter()
            .all(|h| h.a == 2 && h.contact.depth == -1. / 64.));
    }

    #[test]
    fn zero_mask_mesh_changes_tree_order_without_generating_hits() {
        use crate::geometry::CollisionMesh;
        use crate::surface::TriangleMesh;
        let mesh = CollisionMesh::new(
            TriangleMesh::new(vec![Vec3::ZERO, Vec3::X, Vec3::Y], vec![[0, 1, 2]]).unwrap(),
        )
        .unwrap();
        for masked in [false, true] {
            let mut world = mesh_tree_scene();
            world.bodies.clear();
            world.gravity = Vec3::ZERO;
            let offset = usize::from(masked);
            // mesh-proxies.sh inserts an optional masked copy of the
            // right support first. The two real supports then trade ranks.
            let right = Vec3::X / 8.;
            for (id, pos) in [right, Vec3::ZERO, right, right * 0.5 + Vec3::Z / 64.]
                .into_iter()
                .enumerate()
                .skip(1 - offset)
            {
                let mut body = Body::new(1., pos).unwrap();
                body.fixed = id != 3;
                body.mesh = Some(mesh.clone());
                body.mesh_sweep_radius = 1. / 32.;
                if id == 0 {
                    body.mask = 0;
                }
                world.add_body(body);
            }
            let expected = if masked {
                [(3, 1), (3, 2)]
            } else {
                [(2, 1), (2, 0)]
            };
            let hits = world.contacts().unwrap();
            assert_eq!(
                hits.iter().map(|h| (h.a, h.b)).collect::<Vec<_>>(),
                expected
            );
            world.step(1. / 256.).unwrap();
            assert_eq!(world.sweep.mesh_order, expected);
            let saved = world.checkpoint().unwrap();
            let mut replay = System::from_checkpoint(&saved).unwrap();
            assert_eq!(replay.checkpoint().unwrap(), saved);
            assert_eq!(
                replay.sweep.mesh_tree.as_ref().unwrap().leaf_count(),
                3 + offset
            );
            world.step(1. / 256.).unwrap();
            replay.step(1. / 256.).unwrap();
            assert_eq!(world.checkpoint().unwrap(), replay.checkpoint().unwrap());
        }
    }

    #[test]
    fn masked_mesh_tree_survives_empty_sweeps_and_pending_appends() {
        let mut world = mesh_tree_scene();
        world.gravity = Vec3::ZERO;
        let mover = world.bodies.remove(1);
        for body in &mut world.bodies {
            body.mask = 0;
        }
        world.step(1. / 256.).unwrap();
        assert!(world.sweep.mesh_order.is_empty());
        let saved = world.checkpoint().unwrap();
        let mut replay = System::from_checkpoint(&saved).unwrap();
        assert_eq!(replay.sweep.mesh_tree.as_ref().unwrap().leaf_count(), 2);
        replay.add_body(mover);
        let pending = replay.checkpoint().unwrap();
        let mut restored = System::from_checkpoint(&pending).unwrap();
        assert_eq!(restored.checkpoint().unwrap(), pending);
        restored.step(1. / 256.).unwrap();
        assert_eq!(restored.sweep.mesh_tree.as_ref().unwrap().leaf_count(), 3);
        assert!(restored.sweep.mesh_order.is_empty());
        assert!(restored.contacts().unwrap().is_empty());
    }

    #[test]
    fn fixed_only_tree_keeps_its_slot_before_appending_the_first_mover() {
        let mut world = mesh_tree_scene();
        let mover = world.bodies.swap_remove(1);
        world.gravity = Vec3::ZERO;
        let dt = 1. / 256.;
        world.step(dt).unwrap();
        assert!(world.sweep.mesh_order.is_empty());
        let tree = world.sweep.mesh_tree.as_ref().unwrap();
        assert_eq!(tree.fixed_slots, [(0, 0, 1)]);
        let snapshot = tree.snapshot();
        assert_eq!(snapshot.0, 1);

        let saved = world.checkpoint().unwrap();
        // Tree header, one tag per node, leaf records and a single fixed slot.
        let tree_bytes = |n: usize| 16 + (2 * n - 1) + n * (4 + 6 * 8) + 4 + 12;
        let start = saved.len() - 4 - tree_bytes(2);
        assert_eq!(&saved[start..start + 4], b"MT02");
        let mut replay = System::from_checkpoint(&saved).unwrap();
        assert_eq!(replay.checkpoint().unwrap(), saved);
        assert!(replay.sweep.mesh_order.is_empty());

        world.add_body(mover.clone());
        replay.add_body(mover);
        let pending = replay.checkpoint().unwrap();
        let at = pending.len() - 4 - tree_bytes(2);
        assert_eq!(&pending[at..at + 4], b"MT03");
        assert_eq!(
            pending[at + 4..pending.len() - 4],
            saved[start + 4..saved.len() - 4]
        );
        assert_eq!(world.checkpoint().unwrap(), pending);
        let mut resumed = System::from_checkpoint(&pending).unwrap();
        let prior = resumed.sweep.mesh_tree.as_ref().unwrap();
        assert_eq!(prior.snapshot(), snapshot);
        assert_eq!(prior.fixed_slots, [(0, 0, 1)]);

        // Optimization on the fixed-only step reinserted leaf 0 to the
        // right of leaf 1. The new mover therefore visits 0 before 1.
        world.step(dt).unwrap();
        resumed.step(dt).unwrap();
        assert_eq!(resumed.sweep.mesh_order, [(2, 0), (2, 1)]);
        let grown = resumed.sweep.mesh_tree.as_ref().unwrap();
        assert_eq!(grown.leaf_count(), 3);
        assert_eq!(grown.fixed_slots, [(0, 0, 1)]);
        let after = resumed.checkpoint().unwrap();
        let order = after.len() - 4 - tree_bytes(3) - (8 + 2 * 8);
        assert_eq!(&after[order..order + 4], b"MP01");
        assert_eq!(after, world.checkpoint().unwrap());
    }

    #[test]
    fn two_leaf_tree_rejects_nonzero_cursor_and_one_leaf_prefix() {
        let mut world = mesh_tree_scene();
        let third = world.bodies.pop().unwrap();
        let two = world.checkpoint().unwrap();
        world.add_body(third);
        let three = world.checkpoint().unwrap();
        let record = |prefix: &[u8], tag: [u8; 4], leaves, cleanup| {
            let mut w = append_to_checkpoint(prefix);
            for byte in tag {
                w.u8(byte).unwrap();
            }
            w.usize(0).unwrap();
            w.usize(cleanup).unwrap();
            w.usize(2 * leaves - 1).unwrap();
            if leaves == 2 {
                w.bool(false).unwrap();
            }
            for id in 0..leaves {
                w.bool(true).unwrap();
                w.usize(id).unwrap();
                w.vec3(Vec3::ZERO).unwrap();
                w.vec3(Vec3::X + Vec3::Y).unwrap();
            }
            if tag == PARTIAL_MESH_TREE_TAG {
                w.usize(0).unwrap();
            }
            w.finish()
        };
        for (prefix, tag) in [(&two, MESH_TREE_TAG), (&three, PARTIAL_MESH_TREE_TAG)] {
            assert!(System::from_checkpoint(&record(prefix, tag, 2, 0)).is_some());
            assert!(System::from_checkpoint(&record(prefix, tag, 2, 1)).is_none());
        }
        assert!(System::from_checkpoint(&record(&two, PARTIAL_MESH_TREE_TAG, 1, 0)).is_none());
    }

    #[test]
    fn mesh_tree_retains_preorder_path_and_leaf_bounds_after_mesh_order() {
        let mut world = mesh_tree_scene();
        world.sweep.mesh_order = vec![(1, 2), (1, 0)];
        let old = world.checkpoint().unwrap();
        let legacy = System::from_checkpoint(&old).unwrap();
        assert!(legacy.sweep.mesh_tree.is_none());
        assert_eq!(legacy.checkpoint().unwrap(), old);

        let leaf = |id: usize| {
            Some((
                id,
                Aabb {
                    min: Vec3::new(-1., -2., -0.25),
                    max: Vec3::new(2. + id as f64, 2., 0.25),
                },
            ))
        };
        let nodes = vec![None, leaf(2), None, leaf(0), leaf(1)];
        world.sweep.mesh_tree = Some(MeshTree::restore(u32::MAX, nodes.clone()).unwrap());
        let saved = world.checkpoint().unwrap();
        assert_eq!(saved[..old.len() - 4], old[..old.len() - 4]);
        assert_eq!(saved.len(), old.len() + 16 + 5 + 3 * (4 + 6 * 8));
        let replay = System::from_checkpoint(&saved).unwrap();
        assert_eq!(replay.sweep.mesh_order, world.sweep.mesh_order);
        assert_eq!(
            replay.sweep.mesh_tree.as_ref().unwrap().snapshot(),
            (u32::MAX, nodes)
        );
        assert_eq!(replay.checkpoint().unwrap(), saved);

        world.add_body(Body::new(1., Vec3::ZERO).unwrap());
        let sparse = world.checkpoint().unwrap();
        let replay = System::from_checkpoint(&sparse).unwrap();
        assert_eq!(
            replay.sweep.mesh_tree.as_ref().unwrap().snapshot(),
            world.sweep.mesh_tree.as_ref().unwrap().snapshot()
        );
        assert_eq!(replay.checkpoint().unwrap(), sparse);
    }

    fn fixed_proxy_scene() -> System {
        let mut world = mesh_tree_scene();
        world.add_body(world.body(0).unwrap().clone());
        world.sweep.mesh_order = vec![(1, 0), (1, 2), (1, 3)];
        let leaf = |id| {
            Some((
                id,
                Aabb {
                    min: Vec3::ZERO,
                    max: Vec3::X + Vec3::Y,
                },
            ))
        };
        let mut tree = MeshTree::restore(
            9,
            vec![None, None, leaf(1), leaf(0), None, leaf(3), leaf(2)],
        )
        .unwrap();
        tree.cleanup = 5;
        world.sweep.mesh_tree = Some(tree);
        world
    }

    fn mixed_proxy_scene() -> System {
        let mut world = fixed_proxy_scene();
        world.bodies[1] = Body::cylinder(1., Vec3::ZERO, 0.25, 0.5).unwrap();
        world.bodies[2] = Body::cuboid(1., Vec3::ZERO, Vec3::X + Vec3::Y + Vec3::Z).unwrap();
        world.bodies[2].fixed = true;
        for body in &mut world.bodies[1..=2] {
            body.family = 1;
            body.mask = !2;
        }
        world.sweep.mesh_order = vec![(1, 0), (1, 3)];
        world.sweep.mesh_tree.as_mut().unwrap().fixed_slots = vec![(1, 0, 2)];
        world
    }

    #[test]
    fn mixed_tree_keeps_direct_and_primitive_child_slots() {
        for (faces, mp, md) in [(2, b"MP03", b"MD02"), (257, b"MP04", b"MD03")] {
            let mut world = mixed_proxy_scene();
            world.bodies[0].mesh = Some(fan_mesh(faces));
            for id in [1, 2] {
                let history = world.child_pairs.entry((0, id)).or_default();
                history.primitive = true;
                history.single = vec![(faces - 1, Default::default())];
            }
            world.sweep.dispatch_order = vec![(0, 2), (1, 3), (1, 0)];
            world.sweep.manifold_order = vec![
                ((1, 0), (faces - 1) as u64),
                ((0, 2), (faces - 1) as u64),
                ((1, 3), 0),
            ];
            let bytes = world.checkpoint().unwrap();
            for tag in [mp, md, b"MT02", b"PC01"] {
                assert!(bytes.windows(4).any(|w| w == tag));
            }
            let restored = System::from_checkpoint(&bytes).unwrap();
            assert_eq!(restored.checkpoint().unwrap(), bytes);
            assert_eq!(restored.sweep.manifold_order, world.sweep.manifold_order);
            assert_eq!(restored.child_pairs, world.child_pairs);
            // Releasing a fixed primitive changes the proxy key, but
            // child history still uses ascending body IDs.
            world.body_mut(2).unwrap().fixed = false;
            let bytes = world.checkpoint().unwrap();
            let restored = System::from_checkpoint(&bytes).unwrap();
            assert_eq!(restored.sweep.mesh_order, [(1, 0), (2, 0), (1, 3)]);
            assert_eq!(
                restored.sweep.manifold_order[1],
                ((2, 0), (faces - 1) as u64)
            );
            assert_eq!(restored.checkpoint().unwrap(), bytes);
        }
    }

    #[test]
    fn sphere_and_capsule_slots_survive_pending_filter_changes() {
        let mut world = mixed_proxy_scene();
        world.bodies[0].mesh = Some(fan_mesh(2));
        world.bodies[1] = Body::new(1., Vec3::ZERO).unwrap();
        world.bodies[1].radius = 0.25;
        world.bodies[2] = Body::capsule(1., Vec3::ZERO, 0.25, 0.5).unwrap();
        world.bodies[2].fixed = true;
        for id in [1, 2] {
            world.bodies[id].family = 1;
            world.bodies[id].mask = !2;
            let h = world.child_pairs.entry((0, id)).or_default();
            h.primitive = true;
            h.single = vec![(id - 1, Default::default())];
        }
        world.sweep.dispatch_order = vec![(1, 0), (0, 2), (1, 3)];
        world.sweep.manifold_order = vec![((1, 0), 0), ((0, 2), 1), ((1, 3), 0)];
        let saved = world.checkpoint().unwrap();
        let restored = System::from_checkpoint(&saved).unwrap();
        assert_eq!(restored.checkpoint().unwrap(), saved);
        assert_eq!(restored.child_pairs, world.child_pairs);
        assert_eq!(restored.sweep.manifold_order, world.sweep.manifold_order);
        assert_eq!(restored.sweep.mesh_tree.unwrap().fixed_slots, [(1, 0, 2)]);

        // Pending filter changes must preserve the previous dispatcher
        // even when the two probes now accept one another.
        let tree = world.sweep.mesh_tree.as_mut().unwrap();
        tree.filters = world.bodies.iter().map(|b| (b.family, b.mask)).collect();
        let old = tree.filters.clone();
        for id in [1, 2] {
            world.bodies[id].mask = u16::MAX;
        }
        let bytes = world.checkpoint().unwrap();
        let restored = System::from_checkpoint(&bytes).unwrap();
        assert_eq!(restored.checkpoint().unwrap(), bytes);
        assert_eq!(restored.sweep.mesh_tree.unwrap().filters, old);
        assert_eq!(restored.sweep.mesh_order, world.sweep.mesh_order);
        assert_eq!(restored.sweep.dispatch_order, world.sweep.dispatch_order);
        assert_eq!(restored.child_pairs, world.child_pairs);

        let mut invalid = append_to_checkpoint(&saved);
        for byte in MESH_FILTER_TAG {
            invalid.u8(byte).unwrap();
        }
        invalid.usize(1).unwrap();
        invalid.usize(1).unwrap();
        invalid.u8(16).unwrap();
        invalid.u8(255).unwrap();
        invalid.u8(255).unwrap();
        assert!(System::from_checkpoint(&invalid.finish()).is_none());
    }

    fn direct_scene() -> System {
        let mut world = mixed_proxy_scene();
        world.bodies[1].mask = u16::MAX;
        world.bodies[2].mask = u16::MAX;
        world.sweep.mesh_order = vec![(1, 2)];
        let tree = world.sweep.mesh_tree.as_mut().unwrap();
        tree.fixed_slots.clear();
        tree.binding_ranks = vec![0, 2, 1, 3];
        world
    }

    fn direct_points() -> [CachedContact; 4] {
        std::array::from_fn(|i| CachedContact {
            point: ManifoldPoint {
                local_a: Vec3::X * (i as f64 + 1.),
                local_b: Vec3::Y,
                normal_on_b: Vec3::Z,
            },
            distance: -0.125,
        })
    }

    #[test]
    fn direct_manifold_keeps_binding_order_across_role_changes() {
        for (moving, fixed) in [(1, 2), (1, 1), (2, 2)] {
            let mut world = direct_scene();
            world.bodies[1] = world.bodies[moving].clone();
            world.bodies[2] = world.bodies[fixed].clone();
            world.bodies[1].fixed = false;
            world.bodies[2].fixed = true;
            check_direct_manifold(world);
        }
    }

    fn check_direct_manifold(mut world: System) {
        world.child_pairs.entry((1, 2)).or_default();
        let legacy = world.checkpoint().unwrap();
        let direct = ContactManifold::from_points(&direct_points()).unwrap();
        world.child_pairs.get_mut(&(1, 2)).unwrap().direct = direct;
        let saved = world.checkpoint().unwrap();
        let end = legacy.len() - 4;
        assert_eq!(saved[..end], legacy[..end]);
        assert_eq!(&saved[end..end + 4], b"PD01");
        world = System::from_checkpoint(&saved).unwrap();
        assert_eq!(world.checkpoint().unwrap(), saved);
        world.bodies[0].mesh = Some(fan_mesh(2));
        world.sweep.dispatch_order = vec![(1, 2)];
        world.sweep.manifold_order = vec![((1, 2), 0)];
        for fixed in [true, false] {
            world.bodies[1].fixed = fixed;
            world.bodies[2].fixed = fixed;
            let bytes = world.checkpoint().unwrap();
            world = System::from_checkpoint(&bytes).unwrap();
            assert_eq!(world.checkpoint().unwrap(), bytes);
            let key = if fixed { (1, 2) } else { (2, 1) };
            assert_eq!(world.sweep.manifold_order, [(key, 0)]);
            assert_eq!(world.child_pairs[&(1, 2)].direct.points(), direct_points());
        }
        world.sweep.mesh_order.clear();
        assert_eq!(restores_live(&world).child_pairs, world.child_pairs);
    }

    #[test]
    fn direct_manifolds_require_matching_proxies_and_canonical_points() {
        let mut world = direct_scene();
        let record = |base: &[u8], pair: (usize, usize), points: &[CachedContact]| {
            let mut w = append_to_checkpoint(base);
            for b in DIRECT_PAIR_TAG {
                w.u8(b).unwrap();
            }
            for v in [1, pair.0, pair.1] {
                w.usize(v).unwrap();
            }
            write_manifold(&mut w, points).unwrap();
            w.finish()
        };
        let base = world.checkpoint().unwrap();
        let points = direct_points();
        let key = (1, 2);
        let valid = record(&base, key, &points[..1]);
        assert_eq!(
            System::from_checkpoint(&valid)
                .unwrap()
                .checkpoint()
                .unwrap(),
            valid
        );
        let mut bad = points;
        bad[0].distance = 0.1;
        for bytes in [
            record(&base, (2, 1), &points),
            record(&base, (0, 1), &points),
            record(&base, key, &[]),
            record(&base, key, &[points[0]; 5]),
            record(&base, key, &bad),
            record(&valid, key, &points),
        ] {
            assert!(System::from_checkpoint(&bytes).is_none());
        }
        world.sweep.mesh_order.clear();
        let missing = world.checkpoint().unwrap();
        assert!(System::from_checkpoint(&record(&missing, key, &points)).is_none());
    }

    #[test]
    fn mixed_tree_accepts_same_shape_proxies_across_pending_filter_changes() {
        let mut world = mixed_proxy_scene();
        world.bodies[2] = world.bodies[1].clone();
        world.bodies[2].fixed = true;
        world.sweep.mesh_order.push((1, 2));
        let bytes = world.checkpoint().unwrap();
        let restored = System::from_checkpoint(&bytes).unwrap();
        assert_eq!(restored.sweep.mesh_order, [(1, 0), (1, 3), (1, 2)]);
        assert_eq!(restored.checkpoint().unwrap(), bytes);
        // The current masks exclude cylinder pairs but a cached proxy may
        // have been created under different filters before the next rebind.
        let record_filters = |family: u8, mask: u16| {
            let mut w = append_to_checkpoint(&bytes);
            for byte in MESH_FILTER_TAG {
                w.u8(byte).unwrap();
            }
            w.usize(2).unwrap();
            for id in [1, 2] {
                w.usize(id).unwrap();
                w.u8(family).unwrap();
                for byte in mask.to_le_bytes() {
                    w.u8(byte).unwrap();
                }
            }
            w.finish()
        };
        let pending = record_filters(1, u16::MAX);
        let replay = System::from_checkpoint(&pending).unwrap();
        assert_eq!(replay.checkpoint().unwrap(), pending);
        assert!(System::from_checkpoint(&record_filters(16, u16::MAX)).is_none());
        assert!(System::from_checkpoint(&record_filters(1, !2)).is_none());

        world.sweep.mesh_tree = None;
        world.sweep.mesh_order.clear();
        let record = |system: &System, pair| {
            let mut w = append_to_checkpoint(&system.checkpoint().unwrap());
            write_order(&mut w, MESH_ORDER_TAG, std::iter::once(pair)).unwrap();
            System::from_checkpoint(&w.finish())
        };
        assert!(record(&world, (1, 0)).is_some());
        assert!(record(&world, (1, 2)).is_some());
        world.bodies[1].mask = u16::MAX;
        world.bodies[2].mask = u16::MAX;
        assert!(record(&world, (1, 2)).is_some());
        // A body without a collider has no leaf but does not exclude other pairs.
        world.bodies.truncate(3);
        assert!(record(&world, (1, 2)).is_some());
        let mesh = world.bodies[0].clone();
        world.bodies[0] = world.bodies[2].clone();
        assert!(record(&world, (1, 2)).is_some());
        world.bodies[0] = Body::new(1., Vec3::ZERO).unwrap();
        assert!(record(&world, (1, 2)).is_some());
        assert!(record(&world, (1, 0)).is_none());
        // A single mesh and cylinder also retain their scalar tree.
        world.bodies[0] = mesh;
        world.bodies.truncate(2);
        assert!(record(&world, (1, 0)).is_some());
    }

    #[test]
    fn scalar_mesh_primitive_tree_survives_restart_before_appending_a_collider() {
        let dt = 1. / 256.;
        let center = Vec3::new(0.25, 0.125, 0.125 + 1. / 32. - 1. / 1024.);
        for probe in [
            Body::cuboid(2., center, Vec3::new(0.25, 0.25, 0.25)).unwrap(),
            Body::cylinder(2., center, 0.125, 0.25).unwrap(),
        ] {
            let mut world = System::new(Vec3::ZERO);
            world.mesh_contact_mode = MeshContactMode::Scalar;
            world.joint_solver = Solver::BarzilaiBorweinContact;
            assert!(world.set_nsc(Some(Nsc {
                recovery: 0.,
                ..Nsc::default()
            })));
            let mut floor = Body::new(1., Vec3::ZERO).unwrap();
            floor.fixed = true;
            floor.mesh = Some(fan_mesh(2));
            floor.mesh_sweep_radius = 1. / 32.;
            world.add_body(floor);
            world.add_body(probe.clone());
            world.step(dt).unwrap();
            assert_eq!(world.sweep.mesh_order, [(1, 0)]);
            assert_eq!(world.sweep.mesh_tree.as_ref().unwrap().leaf_count(), 2);
            assert!(world.child_pairs[&(0, 1)].primitive);

            let saved = world.checkpoint().unwrap();
            let mut replay = System::from_checkpoint(&saved).unwrap();
            assert_eq!(replay.checkpoint().unwrap(), saved);
            assert_eq!(replay.sweep.mesh_tree.as_ref().unwrap().leaf_count(), 2);
            assert_eq!(replay.child_pairs, world.child_pairs);

            // The new body contacts the other triangle. The two old proxies
            // must survive both the restart and the pending insertion.
            for scene in [&mut world, &mut replay] {
                let mut other = probe.clone();
                other.position += Vec3::X;
                scene.add_body(other);
            }
            let pending = replay.checkpoint().unwrap();
            replay = System::from_checkpoint(&pending).unwrap();
            assert_eq!(replay.sweep.mesh_tree.as_ref().unwrap().leaf_count(), 2);
            for scene in [&mut world, &mut replay] {
                scene.step(dt).unwrap();
                assert_eq!(scene.sweep.mesh_tree.as_ref().unwrap().leaf_count(), 3);
                assert!(scene.sweep.mesh_order.contains(&(1, 0)));
                assert!(scene.sweep.mesh_order.contains(&(2, 0)));
                assert!(scene.child_pairs[&(0, 1)].primitive);
                assert!(scene.child_pairs[&(0, 2)].primitive);
            }
            assert_eq!(replay.checkpoint().unwrap(), world.checkpoint().unwrap());
        }
    }

    #[test]
    fn sparse_tree_replays_logical_filter_edits_and_appended_colliders() {
        let mut world = System::new(Vec3::ZERO);
        world.mesh_contact_mode = MeshContactMode::Scalar;
        world.joint_solver = Solver::BarzilaiBorweinContact;
        assert!(world.set_nsc(Some(Nsc::default())));
        let mut empty = Body::new(1., Vec3::ZERO).unwrap();
        empty.fixed = true;
        let mut ball = empty.clone();
        ball.radius = 0.25;
        for x in [0., 0.25] {
            world.add_body(empty.clone());
            ball.position = x * Vec3::X;
            world.add_body(ball.clone());
        }
        let dt = 1. / 256.;
        world.step(dt).unwrap();
        let bytes = world.checkpoint().unwrap();
        assert!(bytes.windows(4).any(|w| w == b"MT04"));
        let restored = System::from_checkpoint(&bytes).unwrap();
        let tree = restored.sweep.mesh_tree.as_ref().unwrap();
        assert_eq!(tree.body_ids, [1, 3]);
        assert_eq!(tree.fixed_slots, [(0, 1, 3)]);
        assert_eq!(restored.checkpoint().unwrap(), bytes);

        // Keep the checksum valid while substituting an incompatible tag,
        // a non-collider endpoint or a filter edit on a missing leaf.
        let corrupt = |tag: &[u8; 4], offset: usize, replacement: [u8; 4], source: &[u8]| {
            let index = source.windows(4).position(|w| w == tag).unwrap() + offset;
            let mut w = Writer::new(TAG);
            for &byte in &source[12..index] {
                w.u8(byte).unwrap();
            }
            for byte in replacement {
                w.u8(byte).unwrap();
            }
            for &byte in &source[index + 4..source.len() - 4] {
                w.u8(byte).unwrap();
            }
            assert!(System::from_checkpoint(&w.finish()).is_none());
        };
        corrupt(b"MT04", 0, PARTIAL_MESH_TREE_TAG, &bytes);
        // MT04 header, one internal node, two leaf records, fixed count,
        // index and first endpoint. The second endpoint must be body 3.
        corrupt(b"MT04", 16 + 1 + 2 * 53 + 12, 2u32.to_le_bytes(), &bytes);

        assert!(world.set_collision_filter(3, 1, 1));
        world.add_body(empty);
        ball.fixed = false;
        ball.position = 0.75 * Vec3::X;
        world.add_body(ball);
        let pending = world.checkpoint().unwrap();
        for tag in [b"MF01", b"MF02"] {
            for id in [2u32, 5] {
                corrupt(tag, 8, id.to_le_bytes(), &pending);
            }
        }
        let mut replay = System::from_checkpoint(&pending).unwrap();
        assert_eq!(replay.checkpoint().unwrap(), pending);
        let tree = replay.sweep.mesh_tree.as_ref().unwrap();
        assert_eq!(tree.body_ids, [1, 3]);
        assert_eq!(tree.filter_edits, [(3, 1, 1)]);
        assert_eq!(
            tree.filters,
            world.sweep.mesh_tree.as_ref().unwrap().filters
        );
        for scene in [&mut world, &mut replay] {
            scene.step(dt).unwrap();
            let tree = scene.sweep.mesh_tree.as_ref().unwrap();
            assert_eq!(tree.body_ids, [1, 3, 5]);
            assert_eq!(tree.filters[1], (1, 1));
            assert!(tree.filter_edits.is_empty());
        }
        assert_eq!(world.checkpoint().unwrap(), replay.checkpoint().unwrap());
    }

    #[test]
    fn primitive_only_tree_restores_direct_slots_across_fixed_and_moving_roles() {
        let mut world = System::new(Vec3::ZERO);
        world.mesh_contact_mode = MeshContactMode::Scalar;
        world.joint_solver = Solver::BarzilaiBorweinContact;
        assert!(world.set_nsc(Some(Nsc::default())));
        for center in [Vec3::ZERO, Vec3::X * 0.5] {
            let mut body = Body::capsule(1., center, 0.25, 0.5).unwrap();
            body.fixed = true;
            world.add_body(body);
        }
        let dt = 1. / 256.;
        world.step(dt).unwrap();
        // Tangency creates a stable cached anchor even for two fixed bodies.
        let anchor = world.child_pairs[&(0, 1)].direct.clone();
        assert_eq!(anchor.points().len(), 1);
        for (fixed, key) in [
            ([true, true], None),
            ([false, true], Some((0, 1))),
            ([true, false], Some((1, 0))),
            ([false, false], Some((1, 0))),
        ] {
            // Change roles immediately before saving, while committed
            // proxy slots still reflect the previous roles.
            for (body, value) in world.bodies.iter_mut().zip(fixed) {
                body.fixed = value;
            }
            let bytes = world.checkpoint().unwrap();
            let mut replay = System::from_checkpoint(&bytes).unwrap();
            assert_eq!(replay.checkpoint().unwrap(), bytes);
            let tree = replay.sweep.mesh_tree.as_ref().unwrap();
            assert_eq!(tree.leaf_count(), 2);
            assert_eq!(tree.fixed_slots.len(), usize::from(key.is_none()));
            assert_eq!(replay.sweep.mesh_order.as_slice(), key.as_slice());
            assert_eq!(replay.child_pairs[&(0, 1)].direct, anchor);
            assert_eq!(replay.contacts().unwrap().len(), usize::from(key.is_some()));
            replay.step(dt).unwrap();
            world.step(dt).unwrap();
            assert_eq!(replay.checkpoint().unwrap(), world.checkpoint().unwrap());
        }

        // Rebind an old leaf before growing the tree. The previous direct
        // contact must survive the save, then disappear on the masked step.
        assert!(world.set_collision_filter(0, 15, 0));
        let mut third = Body::new(1., Vec3::Z * 4.).unwrap();
        third.radius = 0.25;
        world.add_body(third);
        let pending = world.checkpoint().unwrap();
        let mut replay = System::from_checkpoint(&pending).unwrap();
        assert_eq!(replay.checkpoint().unwrap(), pending);
        let tree = replay.sweep.mesh_tree.as_ref().unwrap();
        assert_eq!(tree.leaf_count(), 2);
        assert_eq!(tree.filter_edits, [(0, 15, 0)]);
        assert_eq!(replay.child_pairs[&(0, 1)].direct, anchor);
        for scene in [&mut world, &mut replay] {
            scene.step(dt).unwrap();
            let grown = scene.sweep.mesh_tree.as_ref().unwrap();
            assert_eq!(grown.leaf_count(), 3);
            assert!(scene.sweep.mesh_order.is_empty());
            assert!(scene.child_pairs.is_empty());
            assert!(scene.set_collision_filter(0, 15, u16::MAX));
            scene.step(dt).unwrap();
            assert_eq!(scene.contacts().unwrap().len(), 1);
        }
        assert_eq!(replay.checkpoint().unwrap(), world.checkpoint().unwrap());
    }

    #[test]
    fn pending_mesh_filters_preserve_proxy_and_child_order() {
        let mut world = fixed_proxy_scene();
        world.body_mut(0).unwrap().mesh = Some(fan_mesh(2));
        world.sweep.mesh_tree.as_mut().unwrap().fixed_slots = vec![(1, 0, 2)];
        world.child_pairs.entry((0, 2)).or_default().single = vec![(1, Default::default())];
        world.sweep.dispatch_order = vec![(0, 2), (1, 3)];
        world.sweep.manifold_order = vec![((0, 2), 1), ((1, 3), 0)];
        world.body_mut(1).unwrap().family = 15;
        world.body_mut(1).unwrap().mask = 0xab12;
        let legacy = world.checkpoint().unwrap();
        let mut pending = System::from_checkpoint(&legacy).unwrap();
        assert_eq!(pending.checkpoint().unwrap(), legacy);
        let previous = pending.sweep.mesh_tree.as_ref().unwrap().filters.clone();
        assert_eq!(previous[1], (15, 0xab12));
        pending.body_mut(0).unwrap().mask = 0;
        pending.body_mut(1).unwrap().family = 2;
        for partial in [false, true] {
            if partial {
                pending.add_body(pending.body(0).unwrap().clone());
            }
            let bytes = pending.checkpoint().unwrap();
            let mut replay = System::from_checkpoint(&bytes).unwrap();
            assert_eq!(replay.checkpoint().unwrap(), bytes);
            assert_eq!(replay.body(0).unwrap().mask, 0);
            assert_eq!(replay.body(1).unwrap().family, 2);
            assert_eq!(replay.sweep.mesh_order, world.sweep.mesh_order);
            assert_eq!(replay.sweep.manifold_order, world.sweep.manifold_order);
            assert_eq!(replay.child_pairs, world.child_pairs);
            let tree = replay.sweep.mesh_tree.as_mut().unwrap();
            assert_eq!(tree.fixed_slots, [(1, 0, 2)]);
            assert_eq!(tree.filters, previous);
            tree.filters.clear();
            assert_eq!(bytes.len(), replay.checkpoint().unwrap().len() + 8 + 2 * 7);
        }
    }

    fn append_filters(base: &[u8], tag: [u8; 4], entries: &[(usize, u8, u16)]) -> Vec<u8> {
        let mut w = append_to_checkpoint(base);
        for byte in tag {
            w.u8(byte).unwrap();
        }
        w.usize(entries.len()).unwrap();
        for &(id, family, mask) in entries {
            w.usize(id).unwrap();
            w.u8(family).unwrap();
            for byte in mask.to_le_bytes() {
                w.u8(byte).unwrap();
            }
        }
        w.finish()
    }

    #[test]
    fn ordered_filter_edits_preserve_each_call() {
        let original = fixed_proxy_scene().checkpoint().unwrap();
        let mut world = System::from_checkpoint(&original).unwrap();
        let same = (2, 0, u16::MAX);
        let changed = (2, 0, 0);
        let other = (0, 15, 0x0123);
        for (mask, edits) in [
            (u16::MAX, vec![same]),
            (u16::MAX, vec![changed, same]),
            (0, vec![same]),
            (0, vec![changed, other, changed]),
        ] {
            world.bodies[2].mask = mask;
            world.sweep.mesh_tree.as_mut().unwrap().filter_edits.clear();
            let base = world.checkpoint().unwrap();
            world.sweep.mesh_tree.as_mut().unwrap().filter_edits = edits.clone();
            let saved = world.checkpoint().unwrap();
            assert_eq!(saved, append_filters(&base, MESH_FILTER_EDITS_TAG, &edits));
            let restored = System::from_checkpoint(&saved).unwrap();
            assert_eq!(
                restored.sweep.mesh_tree.as_ref().unwrap().filter_edits,
                edits
            );
            assert_eq!(restored.checkpoint().unwrap(), saved);
        }
        world.sweep.mesh_tree.as_mut().unwrap().filter_edits.clear();
        let delta_only = world.checkpoint().unwrap();
        world.sweep.mesh_tree.as_mut().unwrap().filter_edits = vec![changed];
        assert_ne!(world.checkpoint().unwrap(), delta_only);

        // A direct edit on an earlier leaf must not run before the setter.
        world.bodies[0].family = 1;
        let saved = world.checkpoint().unwrap();
        let replay = System::from_checkpoint(&saved).unwrap();
        assert_eq!(
            replay.sweep.mesh_tree.as_ref().unwrap().filter_edits,
            [changed]
        );
        assert_eq!(replay.checkpoint().unwrap(), saved);
    }

    #[test]
    fn ordered_filter_edits_require_bound_leaves_and_canonical_records() {
        let append = |base: &[u8], entries: &[(usize, u8, u16)]| {
            append_filters(base, MESH_FILTER_EDITS_TAG, entries)
        };
        let mut world = fixed_proxy_scene();
        world.add_body(world.body(0).unwrap().clone());
        let partial = world.checkpoint().unwrap();
        let same = (0, 0, u16::MAX);
        let valid = append(&partial, &[same]);
        assert!(System::from_checkpoint(&valid).is_some());
        world.sweep.mesh_tree = None;
        let missing = world.checkpoint().unwrap();
        for bytes in [
            append(&missing, &[same]),
            append(&valid, &[same]),
            append(&partial, &[]),
            append(&partial, &[(4, 1, 0)]),
            append(&partial, &[same, (0, 16, 1)]),
            append(&partial, &vec![same; MeshTree::MAX_FILTER_EDITS + 1]),
        ] {
            assert!(System::from_checkpoint(&bytes).is_none());
        }
    }

    fn append_binding_ranks(base: &[u8], count: usize, ranks: &[usize]) -> Vec<u8> {
        let mut w = append_to_checkpoint(base);
        for byte in MESH_BINDING_TAG {
            w.u8(byte).unwrap();
        }
        w.usize(count).unwrap();
        for &rank in ranks {
            w.usize(rank).unwrap();
        }
        w.finish()
    }

    #[test]
    fn binding_ranks_follow_filter_edits_and_ignore_pending_appends() {
        for partial in [false, true] {
            let mut world = fixed_proxy_scene();
            if partial {
                world.add_body(world.body(0).unwrap().clone());
            }
            let edits = vec![(2, 0, 0), (2, 0, u16::MAX)];
            world.sweep.mesh_tree.as_mut().unwrap().filter_edits = edits.clone();
            let base = world.checkpoint().unwrap();
            let ranks = vec![2, 0, 3, 1];
            world.sweep.mesh_tree.as_mut().unwrap().binding_ranks = ranks.clone();
            let saved = world.checkpoint().unwrap();
            assert_eq!(saved, append_binding_ranks(&base, 4, &ranks));
            let mut restored = System::from_checkpoint(&saved).unwrap();
            let tree = restored.sweep.mesh_tree.as_ref().unwrap();
            assert_eq!(tree.binding_ranks, ranks);
            assert_eq!(tree.filter_edits, edits);
            assert_eq!(restored.checkpoint().unwrap(), saved);
            restored
                .sweep
                .mesh_tree
                .as_mut()
                .unwrap()
                .binding_ranks
                .clear();
            assert_eq!(restored.checkpoint().unwrap(), base);
        }
    }

    #[test]
    fn binding_ranks_require_nonidentity_permutation_of_bound_leaves() {
        for partial in [false, true] {
            let mut world = fixed_proxy_scene();
            if partial {
                world.add_body(world.body(0).unwrap().clone());
            }
            let base = world.checkpoint().unwrap();
            let valid = [1, 0, 2, 3];
            let saved = append_binding_ranks(&base, 4, &valid);
            assert!(System::from_checkpoint(&saved).is_some());
            for ranks in [
                vec![0, 1, 2, 3],
                vec![1, 0, 2],
                vec![1, 0, 2, 3, 4],
                vec![1, 0, 2, 1],
                vec![1, 0, 2, 4],
            ] {
                let bytes = append_binding_ranks(&base, ranks.len(), &ranks);
                assert!(System::from_checkpoint(&bytes).is_none());
                world.sweep.mesh_tree.as_mut().unwrap().binding_ranks = ranks;
                assert!(world.checkpoint().is_none());
            }
            world.sweep.mesh_tree = None;
            let missing = world.checkpoint().unwrap();
            for bytes in [
                append_binding_ranks(&missing, 4, &valid),
                append_binding_ranks(&saved, 4, &valid),
                append_binding_ranks(&base, 0, &[]),
                append_binding_ranks(&base, 4, &valid[..3]),
                append_binding_ranks(&base, u32::MAX as usize, &valid),
                append_filters(&saved, MESH_FILTER_EDITS_TAG, &[(0, 0, 0)]),
            ] {
                assert!(System::from_checkpoint(&bytes).is_none());
            }
        }
    }

    #[test]
    fn pending_mesh_filters_require_unique_changed_leaves() {
        let append = |base: &[u8], entries: &[(usize, u8, u16)]| {
            append_filters(base, MESH_FILTER_TAG, entries)
        };
        let mut world = fixed_proxy_scene();
        world.add_body(world.body(0).unwrap().clone());
        let base = world.checkpoint().unwrap();
        let first = (0, 15, 0);
        let last = (3, 0, 0x1234);
        let valid = append(&base, &[first, last]);
        let restored = System::from_checkpoint(&valid).unwrap();
        assert_eq!(restored.checkpoint().unwrap(), valid);
        world.sweep.mesh_tree = None;
        let missing = world.checkpoint().unwrap();
        for bytes in [
            append(&missing, &[first]),
            append(&valid, &[first]),
            append(&base, &[]),
            append(&base, &[first, (0, 1, 0)]),
            append(&base, &[last, first]),
            append(&base, &[(0, 0, u16::MAX)]),
            append(&base, &[(0, 16, 1)]),
            append(&base, &[(4, 1, 0)]),
            append(&base, &[first; 5]),
        ] {
            assert!(System::from_checkpoint(&bytes).is_none());
        }
    }

    #[test]
    fn fixed_dispatch_interleaves_children_and_survives_release() {
        for faces in [2, 3] {
            let mut world = fixed_proxy_scene();
            world.body_mut(0).unwrap().mesh = Some(fan_mesh(faces));
            world.sweep.mesh_tree.as_mut().unwrap().fixed_slots = vec![(1, 0, 2)];
            world.child_pairs.entry((0, 2)).or_default().single =
                vec![(1, Default::default()), (0, Default::default())];
            world.sweep.dispatch_order = vec![(0, 2), (1, 3)];
            world.sweep.manifold_order = vec![((0, 2), 1), ((1, 3), 0), ((0, 2), 0)];
            let saved = world.checkpoint().unwrap();
            let mut replay = System::from_checkpoint(&saved).unwrap();
            assert_eq!(replay.sweep.dispatch_order, world.sweep.dispatch_order);
            assert_eq!(replay.sweep.manifold_order, world.sweep.manifold_order);
            assert_eq!(replay.checkpoint().unwrap(), saved);

            // The fixed tree alone can account for every dispatcher slot.
            replay.body_mut(1).unwrap().fixed = true;
            replay.add_body(replay.body(0).unwrap().clone());
            let mut partial = System::from_checkpoint(&replay.checkpoint().unwrap()).unwrap();
            assert!(partial.sweep.mesh_order.is_empty());
            assert_eq!(partial.sweep.manifold_order, world.sweep.manifold_order);
            partial.body_mut(2).unwrap().fixed = false;
            let released = System::from_checkpoint(&partial.checkpoint().unwrap()).unwrap();
            assert_eq!(released.sweep.dispatch_order, [(2, 0), (1, 3)]);
            assert_eq!(
                released.sweep.manifold_order,
                [((2, 0), 1), ((1, 3), 0), ((2, 0), 0)]
            );
        }
    }

    #[test]
    fn fixed_dispatch_requires_unique_canonical_tree_proxies() {
        let mut world = fixed_proxy_scene();
        world.body_mut(0).unwrap().mesh = Some(fan_mesh(2));
        let tree = world.sweep.mesh_tree.take().unwrap();
        let base = world.checkpoint().unwrap();
        world.sweep.mesh_tree = Some(tree);
        world.sweep.mesh_tree.as_mut().unwrap().fixed_slots = vec![(1, 0, 2)];
        let section = |pairs: &[(usize, usize)], include_tree| {
            let mut w = append_to_checkpoint(&base);
            write_order(&mut w, DISPATCH_ORDER_TAG, pairs.iter().copied()).unwrap();
            if include_tree {
                write_mesh_tree(&mut w, &world).unwrap();
            }
            System::from_checkpoint(&w.finish())
        };
        assert!(section(&[(0, 2)], true).is_some());
        assert!(section(&[(0, 2)], false).is_none());
        assert!(section(&[(0, 2), (0, 2)], true).is_none());
        for pair in [(2, 3), (2, 0), (0, 0), (0, 1), (0, 99)] {
            assert!(section(&[pair], true).is_none(), "{pair:?}");
        }
    }

    #[test]
    fn partial_mesh_tree_roundtrips_pending_appends_with_or_without_fixed_slots() {
        for fixed in [vec![], vec![(1, 0, 2), (4, 2, 3)]] {
            let mut world = fixed_proxy_scene();
            let mut tree = world.sweep.mesh_tree.take().unwrap();
            tree.fixed_slots = fixed.clone();
            let old = tree.snapshot();
            world.add_body(world.body(0).unwrap().clone());
            world.add_body(world.body(1).unwrap().clone());
            let base = world.checkpoint().unwrap();
            world.sweep.mesh_tree = Some(tree);
            let saved = world.checkpoint().unwrap();
            assert_eq!(&saved[base.len() - 4..base.len()], b"MT03");
            let restored = System::from_checkpoint(&saved).unwrap();
            assert_eq!(restored.checkpoint().unwrap(), saved);
            let tree = restored.sweep.mesh_tree.as_ref().unwrap();
            assert_eq!(tree.leaf_count(), 4);
            assert_eq!(restored.bodies.len(), 6);
            assert_eq!(tree.snapshot(), old);
            assert_eq!(tree.fixed_slots, fixed);
            assert_eq!(tree.cleanup, 5);
        }
    }

    #[test]
    fn partial_mesh_tree_rejects_references_to_pending_bodies() {
        let mut world = fixed_proxy_scene();
        let tree = world.sweep.mesh_tree.take().unwrap();
        let full = world.checkpoint().unwrap();
        let id = world.add_body(world.body(0).unwrap().clone());
        let prefix = world.checkpoint().unwrap();
        world.sweep.mesh_tree = Some(tree);
        let valid = world.checkpoint().unwrap();
        let record = |base: &[u8], tag: [u8; 4], cleanup: usize, pair: Option<(usize, usize)>| {
            let mut w = append_to_checkpoint(base);
            for byte in tag {
                w.u8(byte).unwrap();
            }
            w.usize(9).unwrap();
            w.usize(cleanup).unwrap();
            // Copy just the node count and nodes, excluding path, cursor,
            // and trailing empty fixed-slot count and checksum.
            for &byte in &valid[prefix.len() + 8..valid.len() - 8] {
                w.u8(byte).unwrap();
            }
            w.usize(usize::from(pair.is_some())).unwrap();
            if let Some((a, b)) = pair {
                w.usize(0).unwrap();
                w.usize(a).unwrap();
                w.usize(b).unwrap();
            }
            w.finish()
        };
        let partial = PARTIAL_MESH_TREE_TAG;
        assert_eq!(valid, record(&prefix, partial, 5, None));
        world.sweep.mesh_tree = None;
        world.sweep.mesh_order.push((1, id));
        let bad_proxy = world.checkpoint().unwrap();
        world.sweep.mesh_order.pop();
        world.body_mut(id).unwrap().mesh = Some(fan_mesh(2));
        world.child_pairs.entry((1, id)).or_default().single = vec![(0, Default::default())];
        let bad_history = world.checkpoint().unwrap();
        for bytes in [
            record(&full, partial, 5, None),
            record(&prefix, FIXED_MESH_TREE_TAG, 5, Some((0, 2))),
            record(&prefix, partial, 6, None),
            record(&prefix, partial, 5, Some((0, id))),
            record(&bad_proxy, partial, 5, None),
            record(&bad_history, partial, 5, None),
            record(&valid, partial, 5, None),
        ] {
            assert!(System::from_checkpoint(&bytes).is_none());
        }
    }

    #[test]
    fn fixed_slots_preserve_global_indices_after_role_edits() {
        let mut world = fixed_proxy_scene();
        let old = world.checkpoint().unwrap();
        let fixed = vec![(0, 2, 3), (2, 0, 2), (5, 0, 3)];
        world.sweep.mesh_tree.as_mut().unwrap().fixed_slots = fixed.clone();
        let saved = world.checkpoint().unwrap();
        assert_eq!(saved.len(), old.len() + 4 + 12 * fixed.len());
        let mut replay = System::from_checkpoint(&saved).unwrap();
        let tree = replay.sweep.mesh_tree.as_ref().unwrap();
        assert_eq!(tree.fixed_slots, fixed);
        assert_eq!(tree.cleanup, 5);
        assert_eq!(replay.checkpoint().unwrap(), saved);

        // Keep delayed mask changes until the broadphase cleanup pass.
        replay.body_mut(0).unwrap().mask = 2;
        let masked = System::from_checkpoint(&replay.checkpoint().unwrap()).unwrap();
        assert_eq!(masked.sweep.mesh_tree.unwrap().fixed_slots, fixed);

        // Releasing body 2 promotes two pairs and reverses (1, 2).
        replay.body_mut(2).unwrap().fixed = false;
        let partial = System::from_checkpoint(&replay.checkpoint().unwrap()).unwrap();
        assert_eq!(
            partial.sweep.mesh_order,
            [(2, 3), (1, 0), (2, 0), (2, 1), (1, 3)]
        );
        let tree = partial.sweep.mesh_tree.as_ref().unwrap();
        assert_eq!(tree.fixed_slots, [(5, 0, 3)]);
        assert_eq!(tree.cleanup, 5);

        replay.body_mut(0).unwrap().fixed = false;
        let saved = replay.checkpoint().unwrap();
        let restored = System::from_checkpoint(&saved).unwrap();
        assert_eq!(restored.checkpoint().unwrap(), saved);
        assert_eq!(restored.sweep.mesh_order.last(), Some(&(0, 3)));
        assert!(restored.sweep.mesh_tree.unwrap().fixed_slots.is_empty());
    }

    #[test]
    fn release_fixed_meshes_preserves_bullet_slots_across_checkpoints() {
        let mut world = mesh_tree_scene();
        world.gravity = Vec3::ZERO;
        world.body_mut(1).unwrap().fixed = true;
        let dt = 1. / 256.;
        world.step(dt).unwrap();
        // mesh-proxies.sh records cache slots 01, 12, 02 on every pass.
        for (id, expected) in [
            (2, &[(2, 1), (2, 0)][..]),
            (0, &[(0, 1), (2, 1), (2, 0)]),
            (1, &[(1, 0), (2, 1), (2, 0)]),
        ] {
            world.body_mut(id).unwrap().fixed = false;
            let saved = world.checkpoint().unwrap();
            let mut restored = System::from_checkpoint(&saved).unwrap();
            assert_eq!(restored.sweep.mesh_order, expected);
            assert_eq!(restored.checkpoint().unwrap(), saved);
            world.step(dt).unwrap();
            restored.step(dt).unwrap();
            assert_eq!(world.sweep.mesh_order, expected);
            assert_eq!(world.checkpoint().unwrap(), restored.checkpoint().unwrap());
        }
    }

    #[test]
    fn fixed_slots_reject_noncanonical_or_incomplete_cache_records() {
        let mut world = fixed_proxy_scene();
        let old = world.checkpoint().unwrap();
        let tree = world.sweep.mesh_tree.take().unwrap();
        let base = world.checkpoint().unwrap();
        let section = |prefix: &[u8], count, slots: &[(usize, usize, usize)]| {
            let mut w = append_to_checkpoint(prefix);
            for byte in FIXED_MESH_TREE_TAG {
                w.u8(byte).unwrap();
            }
            // Copy the unmodified MT01 tree fields, excluding tag and checksum.
            for &byte in &old[base.len()..old.len() - 4] {
                w.u8(byte).unwrap();
            }
            w.usize(count).unwrap();
            for &(index, a, b) in slots {
                w.usize(index).unwrap();
                w.usize(a).unwrap();
                w.usize(b).unwrap();
            }
            w.finish()
        };
        let good = [(0, 2, 3), (4, 0, 2)];
        let saved = section(&base, 2, &good);
        let replay = System::from_checkpoint(&saved).unwrap();
        assert_eq!(
            replay.sweep.mesh_tree.as_ref().unwrap().snapshot(),
            tree.snapshot()
        );
        assert_eq!(replay.checkpoint().unwrap(), saved);
        for bytes in [
            section(&base, 0, &[]),
            section(&base, 1, &[(4, 0, 2)]),
            section(&base, 1, &[(0, 2, 0)]),
            section(&base, 1, &[(0, 2, 2)]),
            section(&base, 1, &[(0, 1, 2)]),
            section(&base, 1, &[(0, 0, 1)]),
            section(&base, 1, &[(0, 0, 4)]),
            section(&base, 2, &[(0, 0, 3), (1, 0, 3)]),
            section(&base, 2, &[(2, 0, 3), (2, 0, 2)]),
            section(&base, 2, &[(2, 0, 3), (1, 0, 2)]),
            section(&base, 3, &good),
            section(&base, MeshTree::MAX_FIXED_SLOTS + 1, &good),
            section(&old, 2, &good),
            section(&saved, 2, &good),
        ] {
            assert!(System::from_checkpoint(&bytes).is_none());
        }
    }

    #[test]
    fn mesh_tree_requires_complete_compatible_topology_and_valid_leaves() {
        let mut world = mesh_tree_scene();
        let base = world.checkpoint().unwrap();
        let record = |prefix: &[u8], tags: &[u8], ids: &[usize], max: f64| {
            let mut w = append_to_checkpoint(prefix);
            for byte in MESH_TREE_TAG {
                w.u8(byte).unwrap();
            }
            w.usize(7).unwrap();
            w.usize(0).unwrap();
            w.usize(tags.len()).unwrap();
            let mut leaves = ids.iter();
            for &tag in tags {
                w.u8(tag).unwrap();
                if tag == 1 {
                    w.usize(*leaves.next().unwrap()).unwrap();
                    w.vec3(Vec3::new(-1., -1., -1.)).unwrap();
                    w.vec3(Vec3::new(max, 2., 1.)).unwrap();
                }
            }
            w.finish()
        };
        let tags = &[0, 0, 1, 1, 1];
        let ids = &[1, 0, 2];
        let valid = record(&base, tags, ids, 2.);
        let restored = System::from_checkpoint(&valid).unwrap();
        assert_eq!(restored.checkpoint().unwrap(), valid);
        // Same body count, but the moving collider is no longer a triangle.
        let body = world.body_mut(1).unwrap();
        body.mesh = None;
        body.mesh_sweep_radius = 0.;
        let incompatible = world.checkpoint().unwrap();
        for bytes in [
            record(&base, &[], &[], 2.),
            record(&base, &[0, 1, 1], ids, 2.),
            record(&base, &[2, 0, 1, 1, 1], ids, 2.),
            record(&base, &[0, 1, 1, 0, 1], ids, 2.),
            record(&base, tags, &[0, 1, 1], 2.),
            record(&base, tags, &[0, 1, 3], 2.),
            record(&base, tags, ids, -2.),
            record(&base, tags, ids, f64::MAX),
            record(&incompatible, tags, ids, 2.),
            record(&valid, tags, ids, 2.),
        ] {
            assert!(System::from_checkpoint(&bytes).is_none());
        }
    }

    #[test]
    fn legacy_layout_and_loader_reject_unknown_or_partial_trailers() {
        let bytes = legacy_bodies(0).finish();
        // The legacy layout has no mesh mode record: the automatic mode.
        let mut automatic = System::new(Vec3::ZERO);
        automatic.set_spring_damper();
        automatic.joint_solver = Solver::Psor;
        automatic.mesh_contact_mode = MeshContactMode::Auto;
        assert_eq!(automatic.checkpoint().unwrap(), bytes);
        assert_eq!(
            System::from_checkpoint(&bytes)
                .unwrap()
                .checkpoint()
                .unwrap(),
            bytes
        );
        for (tag, loads, mounts) in [
            (*b"LD02", 0, 0),
            (LOAD_TAG, 0, 0),
            (LOAD_TAG, 1, 0),
            (LOAD_TAG, 0, 1),
        ] {
            let mut w = legacy_bodies(0);
            for byte in tag {
                w.u8(byte).unwrap();
            }
            w.usize(loads).unwrap();
            w.usize(mounts).unwrap();
            assert!(System::from_checkpoint(&w.finish()).is_none());
        }
    }

    #[test]
    fn rejects_empty_or_truncated_hydraulic_records() {
        for count in [0, 1, u32::MAX as usize] {
            let mut w = legacy_bodies(0);
            for byte in HYDRAULIC_TAG {
                w.u8(byte).unwrap();
            }
            w.usize(count).unwrap();
            assert!(System::from_checkpoint(&w.finish()).is_none());
        }
    }

    const MATERIAL: Nsc = Nsc {
        friction: 0.35,
        restitution: 0.8,
        bounce_threshold: 0.1,
        recovery: 0.2,
        max_recovery_speed: 1.5,
    };

    fn attach_load(system: &mut System) {
        system
            .add_load(BodyLoad {
                body: 0,
                vector: Vec3::Z,
                local: false,
                point: Some(Vec3::ZERO),
                point_local: true,
                reaction: None,
                modulation: crate::loads::Modulation::Constant(1.0),
                compiled_frame: None,
            })
            .unwrap();
    }

    #[test]
    fn sparse_body_settings_preserve_defaults_loads_and_nsc() {
        let legacy = legacy_bodies(3).finish();
        let mut system = System::from_checkpoint(&legacy).unwrap();
        assert_eq!(system.checkpoint().unwrap(), legacy);
        for enabled in [false, true] {
            if enabled {
                system.nsc = Some(MATERIAL);
                attach_load(&mut system);
            }
            let original = system.checkpoint().unwrap();
            let mut modified = System::from_checkpoint(&original).unwrap();
            modified.bodies[0].material = Material {
                friction: Some(0.0),
                restitution: Some(0.6),
                stiffness: Some(125.0),
                damping: Some(1.5),
            };
            modified.bodies[2].family = 15;
            modified.bodies[2].mask = 0xa501;
            modified.bodies[2].material.damping = Some(0.0);
            let saved = modified.checkpoint().unwrap();
            let prefix = original.len() - 4;
            assert_eq!(&saved[..prefix], &original[..prefix]);
            assert_eq!(&saved[prefix..prefix + 8], b"BM01\x02\x00\x00\x00");
            let restored = System::from_checkpoint(&saved).unwrap();
            for (actual, expected) in restored.bodies.iter().zip(&modified.bodies) {
                assert_eq!(actual.material, expected.material);
                assert_eq!(actual.family, expected.family);
                assert_eq!(actual.mask, expected.mask);
            }
            assert_eq!(restored.nsc, system.nsc);
            assert_eq!(restored.loads, system.loads);
            assert_eq!(restored.checkpoint().unwrap(), saved);
        }
    }

    #[test]
    fn sparse_resistance_persists_with_or_without_nsc() {
        let mut system = System::from_checkpoint(&legacy_bodies(3).finish()).unwrap();
        system.bodies[2].material.friction = Some(0.);
        system.bodies[2].family = 7;
        for nsc in [None, Some(MATERIAL)] {
            system.nsc = nsc;
            let original = system.checkpoint().unwrap();
            system.bodies[0].resistance.rolling = 0.002;
            system.bodies[1].resistance.spinning = 0.003;
            system.bodies[2].resistance.rolling = 0.004;
            system.bodies[2].resistance.spinning = 0.005;
            let saved = system.checkpoint().unwrap();
            let restored = System::from_checkpoint(&saved).unwrap();
            assert_eq!(restored.nsc, nsc);
            for (actual, expected) in restored.bodies.iter().zip(&system.bodies) {
                assert_eq!(actual.resistance.rolling, expected.resistance.rolling);
                assert_eq!(actual.resistance.spinning, expected.resistance.spinning);
            }
            assert_eq!(restored.checkpoint().unwrap(), saved);
            for body in &mut system.bodies {
                body.resistance = Default::default();
            }
            assert_eq!(system.checkpoint().unwrap(), original);
        }
        for invalid in [-0.1, f64::NAN, f64::INFINITY] {
            system.bodies[0].resistance.rolling = invalid;
            assert!(system.checkpoint().is_none());
        }
    }

    #[test]
    fn compliant_contacts_replay_and_failed_steps_preserve_the_checkpoint() {
        let mut world = System::new(-Vec3::Z);
        assert!(world.set_nsc(Some(MATERIAL)));
        for (i, z) in [0., 0.99].into_iter().enumerate() {
            let mut body = Body::new(1., Vec3::Z * z).unwrap();
            body.fixed = i == 0;
            body.radius = 0.5;
            body.resistance.rolling = 0.02;
            body.resistance.spinning = 0.01;
            body.material.friction = Some(0.4);
            world.add_body(body);
        }
        let before = world.checkpoint().unwrap();
        world.bodies[0].compliance.normal = 1e-6;
        world.bodies[1].compliance = ContactCompliance {
            normal: 2e-6,
            tangential: 3e-6,
            rolling: 4e-6,
            spinning: 5e-6,
            damping: 0.001,
        };
        let saved = world.checkpoint().unwrap();
        let mut replay = System::from_checkpoint(&saved).unwrap();
        assert_eq!(replay.checkpoint().unwrap(), saved);
        assert_eq!(replay.bodies[1].compliance, world.bodies[1].compliance);
        for b in &mut replay.bodies {
            b.compliance = ContactCompliance::default();
        }
        assert_eq!(replay.checkpoint().unwrap(), before);
        replay = System::from_checkpoint(&saved).unwrap();
        replay.body_mut(1).unwrap().apply_force(Vec3::X * f64::MAX);
        let pending = replay.checkpoint().unwrap();
        assert!(replay.step(2.).is_err());
        assert_eq!(replay.checkpoint().unwrap(), pending);
        replay.body_mut(1).unwrap().clear_loads();
        for _ in 0..3 {
            world.step(0.001).unwrap();
            replay.step(0.001).unwrap();
            assert_eq!(world.checkpoint().unwrap(), replay.checkpoint().unwrap());
            assert_eq!(world.contact_load(1), replay.contact_load(1));
        }
    }

    #[test]
    fn compliance_and_envelope_mask_is_sparse_and_canonical() {
        let archive = |mask: u8, values: &[f64]| {
            let mut w = legacy_bodies(1);
            for byte in BODY_TAG {
                w.u8(byte).unwrap();
            }
            w.usize(1).unwrap();
            w.usize(0).unwrap();
            for byte in [0, 0xff, 0xff, 0x40, mask] {
                w.u8(byte).unwrap();
            }
            for &v in values {
                for byte in v.to_le_bytes() {
                    w.u8(byte).unwrap();
                }
            }
            w.finish()
        };
        let bytes = archive(0x12, &[0.01, 0.002]);
        let mut world = System::from_checkpoint(&bytes).unwrap();
        assert_eq!(
            world.bodies[0].compliance,
            ContactCompliance {
                tangential: 0.01,
                damping: 0.002,
                ..ContactCompliance::default()
            }
        );
        assert_eq!(world.checkpoint().unwrap(), bytes);
        world.bodies[0].compliance.normal = -1.;
        assert!(world.checkpoint().is_none());
        for value in [f64::from_bits(1), 0.01, f64::MAX] {
            let bytes = archive(0x20, &[value]);
            let mut restored = System::from_checkpoint(&bytes).unwrap();
            assert_eq!(restored.bodies[0].collision_envelope, value);
            assert_eq!(restored.checkpoint().unwrap(), bytes);
            restored.bodies[0].collision_envelope = 0.;
            assert_eq!(restored.checkpoint().unwrap(), legacy_bodies(1).finish());
        }
        for value in [0., -0., -1., f64::NAN, f64::INFINITY] {
            assert!(System::from_checkpoint(&archive(0x20, &[value])).is_none());
        }
        for bytes in [
            archive(0, &[]),
            archive(0x40, &[1.]), // Box rounding on a non-box.
            archive(0x80, &[1.]), // Cylinder rounding on a non-cylinder.
            archive(0x20, &[]),
            archive(0x21, &[1.]),
            archive(0x11, &[1.]),
            archive(1, &[0.]),
            archive(2, &[-0.]),
            archive(4, &[-0.1]),
            archive(8, &[f64::NAN]),
            archive(16, &[f64::INFINITY]),
        ] {
            assert!(System::from_checkpoint(&bytes).is_none());
        }
    }

    #[test]
    fn mesh_box_margin_is_sparse_and_preserves_other_contact_settings() {
        let mut world = System::default();
        // A legacy record has neither margin nor envelope.
        let mut sharp = Body::cuboid(1., Vec3::ZERO, Vec3::new(3., 1., 2.)).unwrap();
        (sharp.mesh_box_margin, sharp.collision_envelope) = (0., 0.);
        world.add_body(sharp);
        let legacy = world.checkpoint().unwrap();
        assert_eq!(
            System::from_checkpoint(&legacy).unwrap().bodies[0].mesh_box_margin,
            0.
        );
        for mixed in [false, true] {
            if mixed {
                world.bodies[0].compliance.normal = 0.001;
                world.bodies[0].collision_envelope = 0.02;
                world.bodies[0].cohesion_impulse = 0.125;
            }
            let before = world.checkpoint().unwrap();
            world.bodies[0].mesh_box_margin = 0.25;
            let saved = world.checkpoint().unwrap();
            // Only a new override adds a BM01 header, count, body ID,
            // family, mask, flags and extension mask before the double.
            assert_eq!(saved.len(), before.len() + if mixed { 8 } else { 25 });
            let mut replay = System::from_checkpoint(&saved).unwrap();
            assert_eq!(replay.bodies[0].mesh_box_margin, 0.25);
            assert_eq!(replay.checkpoint().unwrap(), saved);
            replay.bodies[0].mesh_box_margin = 0.;
            assert_eq!(replay.checkpoint().unwrap(), before);
            world = replay;
        }
    }

    #[test]
    fn mesh_box_margin_rejects_non_boxes_and_invalid_or_collapsed_cores() {
        let mut world = System::default();
        world.add_body(Body::cuboid(1., Vec3::ZERO, Vec3::new(3., 1., 2.)).unwrap());
        for margin in [-0.1, 0.5, 0.75, f64::NAN, f64::INFINITY] {
            world.bodies[0].mesh_box_margin = margin;
            assert!(world.bodies[0].validate().is_err());
            assert!(world.checkpoint().is_none());
        }
        let mut body = Body::new(1., Vec3::ZERO).unwrap();
        body.radius = 1.;
        body.mesh_box_margin = 0.01;
        assert!(body.validate().is_err());
        world.bodies[0] = body;
        assert!(world.checkpoint().is_none());

        // Exercise malformed BM01 extensions independently of the writer.
        for margin in [0., -0.1, 0.5, 0.75] {
            let mut w = Writer::new(TAG);
            for byte in [0, 0xff, 0xff, 0x40, 0x40] {
                w.u8(byte).unwrap();
            }
            w.f64(margin).unwrap();
            let bytes = w.finish();
            let mut r = Reader::new(&bytes, TAG).unwrap();
            let mut b = Body::cuboid(1., Vec3::ZERO, Vec3::new(3., 1., 2.)).unwrap();
            assert!(b.read_contact(&mut r).is_none());
        }
    }

    #[test]
    fn mesh_cylinder_margin_round_trips_and_zero_restores_legacy_bytes() {
        let mut world = System::default();
        // A legacy record has neither margin nor envelope.
        let mut sharp = Body::cylinder(1., Vec3::ZERO, 0.5, 3.).unwrap();
        (sharp.mesh_cylinder_margin, sharp.collision_envelope) = (0., 0.);
        world.add_body(sharp);
        for mixed in [false, true] {
            if mixed {
                world.bodies[0].collision_envelope = 0.02;
                world.bodies[0].cohesion_impulse = 0.125;
            }
            let legacy = world.checkpoint().unwrap();
            let mut replay = System::from_checkpoint(&legacy).unwrap();
            assert_eq!(replay.bodies[0].mesh_cylinder_margin, 0.);
            replay.bodies[0].mesh_cylinder_margin = 0.25;
            let saved = replay.checkpoint().unwrap();
            assert_eq!(saved.len(), legacy.len() + if mixed { 8 } else { 25 });
            let mut restored = System::from_checkpoint(&saved).unwrap();
            assert_eq!(restored.bodies[0].mesh_cylinder_margin, 0.25);
            assert_eq!(restored.checkpoint().unwrap(), saved);
            restored.bodies[0].mesh_cylinder_margin = 0.;
            assert_eq!(restored.checkpoint().unwrap(), legacy);
        }
    }

    #[test]
    fn mesh_cylinder_margin_requires_a_positive_core_in_both_dimensions() {
        // The radius limits the first cylinder and half-height limits the second.
        for (radius, height) in [(0.5, 3.), (2., 1.)] {
            let mut world = System::default();
            world.add_body(Body::cylinder(1., Vec3::ZERO, radius, height).unwrap());
            assert!(world.bodies[0].valid_mesh_cylinder_margin(0.49));
            for margin in [-0.1, 0.5, 0.75, f64::NAN, f64::INFINITY] {
                world.bodies[0].mesh_cylinder_margin = margin;
                assert!(world.bodies[0].validate().is_err());
                assert!(world.checkpoint().is_none());
            }
            for margin in [0., -0.1, 0.5, 0.75] {
                let mut w = Writer::new(TAG);
                for byte in [0, 0xff, 0xff, 0x40, 0x80] {
                    w.u8(byte).unwrap();
                }
                w.f64(margin).unwrap();
                let bytes = w.finish();
                let mut r = Reader::new(&bytes, TAG).unwrap();
                let mut b = Body::cylinder(1., Vec3::ZERO, radius, height).unwrap();
                assert!(b.read_contact(&mut r).is_none());
            }
        }
        let mut capsule = Body::capsule(1., Vec3::ZERO, 1., 2.).unwrap();
        capsule.mesh_cylinder_margin = 0.01;
        assert!(capsule.validate().is_err());
        let mut world = System::default();
        world.add_body(capsule);
        assert!(world.checkpoint().is_none());
    }

    #[test]
    fn envelope_persists_between_compliance_and_cohesion() {
        let mut world = System::from_checkpoint(&legacy_bodies(1).finish()).unwrap();
        world.bodies[0].compliance.damping = 0.001;
        world.bodies[0].cohesion_impulse = 0.25;
        let legacy = world.checkpoint().unwrap();
        world.bodies[0].collision_envelope = 0.0125;
        let bytes = world.checkpoint().unwrap();
        assert_eq!(bytes.len(), legacy.len() + 8);
        let mut restored = System::from_checkpoint(&bytes).unwrap();
        assert_eq!(restored.bodies[0].compliance.damping, 0.001);
        assert_eq!(restored.bodies[0].collision_envelope, 0.0125);
        assert_eq!(restored.bodies[0].cohesion_impulse, 0.25);
        assert_eq!(restored.checkpoint().unwrap(), bytes);
        restored.bodies[0].collision_envelope = 0.;
        assert_eq!(restored.checkpoint().unwrap(), legacy);
        for value in [-1., f64::NAN, f64::INFINITY] {
            restored.bodies[0].collision_envelope = value;
            assert!(restored.checkpoint().is_none());
        }
    }

    #[test]
    fn cohesion_follows_compliance_without_changing_default_records() {
        let mut system = System::from_checkpoint(&legacy_bodies(2).finish()).unwrap();
        system.bodies[1].material.friction = Some(0.);
        system.bodies[1].resistance.rolling = 0.02;
        system.bodies[1].compliance.normal = 1e-6;
        for mode in [None, Some(MATERIAL)] {
            system.nsc = mode;
            let original = system.checkpoint().unwrap();
            system.bodies[0].cohesion_impulse = 0.0123456789;
            system.bodies[1].cohesion_impulse = 0.25;
            let bytes = system.checkpoint().unwrap();
            // One new body ID/family/mask/flags header plus two doubles.
            assert_eq!(bytes.len(), original.len() + 8 + 16);
            let restored = System::from_checkpoint(&bytes).unwrap();
            assert_eq!(restored.bodies[0].cohesion_impulse, 0.0123456789);
            assert_eq!(restored.bodies[1].cohesion_impulse, 0.25);
            assert_eq!(restored.bodies[1].compliance.normal, 1e-6);
            assert_eq!(restored.checkpoint().unwrap(), bytes);
            for body in &mut system.bodies {
                body.cohesion_impulse = 0.;
            }
            assert_eq!(system.checkpoint().unwrap(), original);
        }
    }

    #[test]
    fn cohesion_records_require_positive_finite_single_precision_values() {
        let archive = |impulse: f64| {
            let mut w = legacy_bodies(1);
            for byte in BODY_TAG {
                w.u8(byte).unwrap();
            }
            w.usize(1).unwrap();
            w.usize(0).unwrap();
            for byte in [0, 0xff, 0xff, 0x80] {
                w.u8(byte).unwrap();
            }
            for byte in impulse.to_le_bytes() {
                w.u8(byte).unwrap();
            }
            w.finish()
        };
        for value in [f64::from(f32::from_bits(1)), f64::from(f32::MAX)] {
            let bytes = archive(value);
            let system = System::from_checkpoint(&bytes).unwrap();
            assert_eq!(system.bodies[0].cohesion_impulse, value);
            assert_eq!(system.checkpoint().unwrap(), bytes);
        }
        for value in [
            0.,
            -0.,
            -1.,
            f64::NAN,
            f64::INFINITY,
            f64::MIN_POSITIVE,
            f64::MAX,
        ] {
            assert!(System::from_checkpoint(&archive(value)).is_none());
        }
    }

    #[test]
    fn rejects_noncanonical_or_invalid_body_settings() {
        let archive = |ids: &[usize], family, flags, values: &[f64]| {
            let mut w = legacy_bodies(2);
            for byte in BODY_TAG {
                w.u8(byte).unwrap();
            }
            w.usize(ids.len()).unwrap();
            for &id in ids {
                w.usize(id).unwrap();
                for byte in [family, 0xff, 0xff, flags] {
                    w.u8(byte).unwrap();
                }
                for &v in values {
                    w.f64(v).unwrap();
                }
            }
            w.finish()
        };
        assert!(System::from_checkpoint(&archive(&[0, 1], 1, 0, &[])).is_some());
        // Old BM01 records cannot acquire extra fields on restore.
        let legacy = archive(&[0], 1, 0x0f, &[0., 0.4, 100., 5.]);
        let world = System::from_checkpoint(&legacy).unwrap();
        assert_eq!(world.bodies[0].resistance.rolling, 0.);
        assert_eq!(world.bodies[0].resistance.spinning, 0.);
        assert_eq!(world.checkpoint().unwrap(), legacy);
        let combined = archive(&[1], 0, 0x31, &[0.25, 0.01, 0.02]);
        let world = System::from_checkpoint(&combined).unwrap();
        assert_eq!(world.bodies[1].material.friction, Some(0.25));
        assert_eq!(world.bodies[1].resistance.rolling, 0.01);
        assert_eq!(world.bodies[1].resistance.spinning, 0.02);
        assert_eq!(world.checkpoint().unwrap(), combined);
        for bytes in [
            archive(&[], 1, 0, &[]),
            archive(&[1, 1], 1, 0, &[]),
            archive(&[1, 0], 1, 0, &[]),
            archive(&[2], 1, 0, &[]),
            archive(&[0], 0, 0, &[]),
            archive(&[0], 16, 0, &[]),
            archive(&[0], 1, 0x10, &[]),
            archive(&[0], 1, 0x10, &[0.]),
            archive(&[0], 1, 0x20, &[-0.]),
            archive(&[0], 1, 0x20, &[-0.1]),
            archive(&[0], 1, 0x30, &[0.1]),
            archive(&[0], 1, 0x40, &[]),
            archive(&[0], 1, 0x80, &[]),
            archive(&[0], 1, 1, &[]),
            archive(&[0], 1, 1, &[-0.1]),
            archive(&[0], 1, 2, &[1.1]),
            archive(&[0], 1, 4, &[-0.1]),
            archive(&[0], 1, 8, &[-0.1]),
        ] {
            assert!(System::from_checkpoint(&bytes).is_none());
        }
    }

    #[test]
    fn legacy_hertz_keeps_f64_bytes_with_f32_material_limits() {
        // HZ01 stores f64 inputs, but the original solver checked each
        // coefficient after conversion to the precision of Chrono materials.
        let archive = |enabled, young, poisson| {
            let mut w = legacy_bodies(1);
            for byte in *b"HZ01" {
                w.u8(byte).unwrap();
            }
            w.bool(enabled).unwrap();
            w.usize(1).unwrap();
            w.usize(0).unwrap();
            w.f64(young).unwrap();
            w.f64(poisson).unwrap();
            w.finish()
        };
        for enabled in [false, true] {
            for (young, poisson) in [
                (123_456.789_123, 0.499_999_97),
                (f64::from(f32::MAX), -0.999_999_94),
                (f64::from(f32::from_bits(1)), 0.125),
            ] {
                let bytes = archive(enabled, young, poisson);
                let restored = System::from_checkpoint(&bytes).unwrap();
                assert_eq!(restored.hertz(), enabled);
                assert_eq!(restored.checkpoint().unwrap(), bytes);
            }
            for (young, poisson) in [
                (f64::MAX, 0.3),
                (f64::MIN_POSITIVE, 0.3),
                (1e5, 0.5 - f64::EPSILON),
                (1e5, -1. + f64::EPSILON),
            ] {
                assert!(System::from_checkpoint(&archive(enabled, young, poisson)).is_none());
            }
        }
    }

    #[test]
    fn hertz_preserves_legacy_layout_and_dormant_materials() {
        let legacy = legacy_bodies(3).finish();
        let mut world = System::from_checkpoint(&legacy).unwrap();
        assert_eq!(world.smc, None);
        assert!(world
            .bodies
            .iter()
            .all(|b| b.hertz_material == HertzMaterial::default()));
        assert_eq!(world.checkpoint().unwrap(), legacy);

        world.smc = Some(Smc::default());
        let enabled = world.checkpoint().unwrap();
        let end = legacy.len() - 4;
        assert_eq!(&enabled[..end], &legacy[..end]);
        assert_eq!(&enabled[end..end + 9], b"HZ01\x01\0\0\0\0");
        assert_eq!(
            System::from_checkpoint(&enabled).unwrap().smc,
            Some(Smc::default())
        );

        world.bodies[0].hertz_material.young = 6e5;
        world.bodies[1].material.friction = Some(0.4);
        world.bodies[2].hertz_material.poisson = 0.17;
        for (enabled, nsc) in [(true, None), (false, None), (false, Some(MATERIAL))] {
            world.smc = enabled.then(Smc::default);
            world.nsc = nsc;
            let saved = world.checkpoint().unwrap();
            let restored = System::from_checkpoint(&saved).unwrap();
            assert_eq!(restored.smc, world.smc);
            assert_eq!(restored.nsc, nsc);
            assert_eq!(restored.checkpoint().unwrap(), saved);
            for (a, b) in world.bodies.iter().zip(&restored.bodies) {
                assert_eq!(a.hertz_material, b.hertz_material);
            }
        }
        world.smc = Some(Smc::default());
        assert!(world.checkpoint().is_none());
    }

    #[test]
    fn names_and_tags_persist_without_identifiers() {
        let seal = |mut bytes: Vec<u8>| {
            bytes.truncate(bytes.len() - 4);
            bytes.extend(crate::archive::crc32(&bytes).to_le_bytes());
            bytes
        };
        let legacy = legacy_bodies(3).finish();
        let mut world = System::from_checkpoint(&legacy).unwrap();
        // Default names and tags write nothing, so older files stay byte for byte.
        assert_eq!(world.checkpoint().unwrap(), legacy);
        world.bodies[0].set_tag(7);
        assert!(world.bodies[2].set_name("wheel"));
        let saved = world.checkpoint().unwrap();
        let restored = System::from_checkpoint(&saved).unwrap();
        assert_eq!(restored.checkpoint().unwrap(), saved);
        assert_eq!(
            (restored.bodies[0].tag(), restored.bodies[2].tag()),
            (7, -1)
        );
        assert_eq!(restored.bodies[2].name(), "wheel");
        assert_eq!(
            restored.bodies[1].name(),
            format!("_obj_{}", restored.bodies[1].identifier())
        );
        assert_ne!(
            restored.bodies[0].identifier(),
            world.bodies[0].identifier()
        );
        assert_eq!(restored.search_body("wheel"), Some(2));
        // A record of the defaults is not canonical; an unknown body and a long name are rejected.
        let end = saved.windows(4).position(|w| w == b"OB01").unwrap();
        let record = |id: u32, tag: i64| {
            let mut bytes = saved[..end + 4].to_vec();
            bytes.extend(1u32.to_le_bytes());
            bytes.extend(id.to_le_bytes());
            bytes.extend(tag.to_le_bytes());
            bytes.push(0);
            bytes.extend([0; 4]);
            seal(bytes)
        };
        assert_eq!(
            System::from_checkpoint(&record(1, 5)).unwrap().bodies[1].tag(),
            5
        );
        assert!(System::from_checkpoint(&record(1, -1)).is_none());
        assert!(System::from_checkpoint(&record(9, 5)).is_none());
        assert!(System::from_checkpoint(&record(1, i64::from(i32::MAX) + 1)).is_none());
        assert!(world.bodies[1].set_name(&"x".repeat(super::super::object::MAX_NAME)));
        let long = world.checkpoint().unwrap();
        assert!(System::from_checkpoint(&long).is_some());
        let position = long.windows(4).position(|w| w == b"xxxx").unwrap();
        let mut longer = long[..position].to_vec();
        longer.push(b'x');
        longer.extend_from_slice(&long[position..]);
        let size = position - 4;
        let n = u32::from_le_bytes(longer[size..size + 4].try_into().unwrap());
        longer[size..size + 4].copy_from_slice(&(n + 1).to_le_bytes());
        assert!(System::from_checkpoint(&seal(longer)).is_none());
    }

    #[test]
    fn timestepper_section_holds_a_stored_type() {
        use crate::timestepper::Type;
        let seal = |mut bytes: Vec<u8>| {
            bytes.truncate(bytes.len() - 4);
            bytes.extend(crate::archive::crc32(&bytes).to_le_bytes());
            bytes
        };
        let mut world = System::from_checkpoint(&legacy_bodies(2).finish()).unwrap();
        world.set_timestepper_type(Type::Heun).unwrap();
        let saved = world.checkpoint().unwrap();
        let at = saved.windows(4).position(|w| w == TIMESTEPPER_TAG).unwrap();
        assert_eq!(saved[at + 4], Type::Heun.id() as u8);
        assert_eq!(
            System::from_checkpoint(&saved).unwrap().timestepper_type(),
            Type::Heun
        );
        let with = |id: u8| {
            let mut bytes = saved.clone();
            bytes[at + 4] = id;
            System::from_checkpoint(&seal(bytes)).map(|s| s.timestepper_type())
        };
        assert_eq!(with(Type::Hht.id() as u8), Some(Type::Hht));
        // The default is stored by omission, CUSTOM is never stored, C++ refuses the first-order explicit and the
        // semi-implicit types, and 14 is no type.
        for id in [7, 13, 0, 2, 14, 255] {
            assert_eq!(with(id), None, "{id}");
        }
    }

    #[test]
    fn smc_force_law_section_needs_smc_and_a_known_law() {
        // Replace the checksum after an edit of the content.
        let seal = |mut bytes: Vec<u8>| {
            bytes.truncate(bytes.len() - 4);
            bytes.extend(crate::archive::crc32(&bytes).to_le_bytes());
            bytes
        };
        let legacy = legacy_bodies(3).finish();
        let mut world = System::from_checkpoint(&legacy).unwrap();
        world.smc = Some(Smc::default());
        assert!(world.set_smc_force_law(Some(PhysicalSmcLaw::Hooke)));
        let saved = world.checkpoint().unwrap();
        let end = saved.windows(4).position(|w| w == b"SP01").unwrap();
        assert_eq!(&saved[end..end + 5], b"SP01\0");
        let restored = System::from_checkpoint(&saved).unwrap();
        assert_eq!(restored.smc_force_law(), Some(PhysicalSmcLaw::Hooke));
        assert_eq!(restored.checkpoint().unwrap(), saved);
        let mut hertz = saved.clone();
        hertz[end + 4] = 1;
        assert_eq!(
            System::from_checkpoint(&seal(hertz))
                .unwrap()
                .smc_force_law(),
            Some(PhysicalSmcLaw::Hertz)
        );
        let mut unknown = saved.clone();
        unknown[end + 4] = 2;
        assert!(System::from_checkpoint(&seal(unknown)).is_none());
        // Without SMC the law has no system to belong to: the same file with SMC disabled.
        // The sections after the law and the checksum make the same number of bytes in each file.
        let tail = saved.len() - end - 5;
        let insert = |bytes: Vec<u8>| {
            let at = bytes.len() - tail;
            assert_eq!(bytes[at..bytes.len() - 4], saved[end + 5..saved.len() - 4]);
            seal([&bytes[..at], b"SP01\0", &bytes[at..]].concat())
        };
        world.smc_force = None;
        world.smc = None;
        let plain = world.checkpoint().unwrap();
        assert!(plain.windows(4).all(|w| w != b"SP01"));
        assert!(System::from_checkpoint(&insert(plain)).is_none());
        // The same insertion with SMC enabled loads, so the rejection above is the missing SMC.
        world.smc = Some(Smc::default());
        let with_law = insert(world.checkpoint().unwrap());
        assert_eq!(
            System::from_checkpoint(&with_law).unwrap().smc_force_law(),
            Some(PhysicalSmcLaw::Hooke)
        );
    }

    #[test]
    fn smc_coefficients_are_independent_of_the_active_model() {
        let legacy = legacy_bodies(3).finish();
        let mut world = System::from_checkpoint(&legacy).unwrap();
        let hooke = Smc {
            model: SmcModel::Hooke,
            use_material_properties: false,
            one_step: false,
            adhesion: SmcAdhesion::Dmt,
            slip_threshold: 0.001,
            impact_velocity: 3.,
            effective_radius: Some(0.025),
        };
        world.bodies[0].hertz_material.young = 4e5;
        world.bodies[1].material.restitution = Some(0.1);
        world.bodies[0].smc_material = SmcMaterial {
            kn: 1e5,
            kt: 9e4,
            gn: 2.,
            gt: 1.,
            adhesion: 1.5,
            adhesion_dmt: 0.75,
        };
        world.bodies[2].smc_material.adhesion = 3.;
        for settings in [
            None,
            Some(Smc::default()),
            Some(hooke),
            Some(Smc {
                model: SmcModel::Hertz,
                ..hooke
            }),
            Some(Smc {
                model: SmcModel::PlainCoulomb,
                ..Smc::default()
            }),
        ] {
            world.smc = settings;
            let bytes = world.checkpoint().unwrap();
            let restored = System::from_checkpoint(&bytes).unwrap();
            assert_eq!(restored.smc, settings);
            for (a, b) in world.bodies.iter().zip(&restored.bodies) {
                assert_eq!(a.smc_material, b.smc_material);
                assert_eq!(a.hertz_material, b.hertz_material);
            }
            assert_eq!(restored.checkpoint().unwrap(), bytes);
        }
        world.nsc = Some(MATERIAL);
        assert!(world.checkpoint().is_none());
        world.smc = None;
        let saved = world.checkpoint().unwrap();
        assert_eq!(
            System::from_checkpoint(&saved)
                .unwrap()
                .checkpoint()
                .unwrap(),
            saved
        );
    }

    #[test]
    fn smc_rejects_noncanonical_or_conflicting_settings() {
        let record = |hertz: bool, flags: [u8; 4], threshold: f64, radius: Option<f64>| {
            let mut w = legacy_bodies(0);
            if hertz {
                for byte in HERTZ_TAG {
                    w.u8(byte).unwrap();
                }
                w.bool(true).unwrap();
                w.usize(0).unwrap();
            }
            for byte in SMC_TAG {
                w.u8(byte).unwrap();
            }
            w.bool(true).unwrap();
            for byte in flags {
                w.u8(byte).unwrap();
            }
            w.f64(threshold).unwrap();
            w.f64(1.).unwrap();
            w.bool(radius.is_some()).unwrap();
            if let Some(radius) = radius {
                w.f64(radius).unwrap();
            }
            w.usize(0).unwrap();
            w.finish()
        };
        let hooke = [0, 1, 1, 0];
        // Check wire codes directly. Use a nondefault threshold so that
        // Hertz with constant adhesion also belongs in SM01.
        for (model_id, model) in [
            (0, SmcModel::Hooke),
            (1, SmcModel::Hertz),
            (2, SmcModel::PlainCoulomb),
            (3, SmcModel::Flores),
        ] {
            for (adhesion_id, adhesion) in [
                (0, SmcAdhesion::Constant),
                (1, SmcAdhesion::Dmt),
                (2, SmcAdhesion::Perko),
            ] {
                let bytes = record(false, [model_id, 1, 1, adhesion_id], 0.001, None);
                let restored = System::from_checkpoint(&bytes).unwrap();
                assert_eq!(
                    restored.smc,
                    Some(Smc {
                        model,
                        adhesion,
                        slip_threshold: 0.001,
                        ..Smc::default()
                    })
                );
                assert_eq!(restored.checkpoint().unwrap(), bytes);
            }
        }
        for bytes in [
            record(true, hooke, 1e-4, None),
            record(false, [1, 1, 1, 0], 1e-4, None), // Hertz defaults belong in HZ01
            record(false, [4, 1, 1, 0], 1e-4, None),
            record(false, [0, 2, 1, 0], 1e-4, None),
            record(false, [0, 1, 1, 3], 1e-4, None),
            record(false, hooke, 0., None),
            record(false, hooke, 1e-4, Some(-1.)),
        ] {
            assert!(System::from_checkpoint(&bytes).is_none());
        }
    }

    #[test]
    fn smc_rejects_invalid_sparse_coefficients() {
        let record = |count, ids: &[usize], kn: f64| {
            let mut w = legacy_bodies(2);
            for byte in SMC_TAG {
                w.u8(byte).unwrap();
            }
            w.bool(false).unwrap();
            w.usize(count).unwrap();
            for &id in ids {
                w.usize(id).unwrap();
                for value in [kn, 2e5, 40., 20., 0., 0.] {
                    w.f64(value).unwrap();
                }
            }
            w.finish()
        };
        for bytes in [
            record(0, &[], 1.),
            record(1, &[], 1.),
            record(1, &[2], 1.),
            record(1, &[0], 2e5),
            record(1, &[0], -1.),
            record(1, &[0], f64::MAX),
            record(2, &[0, 0], 1.),
            record(2, &[1, 0], 1.),
        ] {
            assert!(System::from_checkpoint(&bytes).is_none());
        }
    }

    #[test]
    fn hertz_contact_replays_with_two_distinct_materials() {
        let mut world = System::new(Vec3::ZERO);
        assert!(world.set_hertz(true));
        for (x, young) in [(0., 1e5), (0.99, 3e5)] {
            let mut body = Body::new(1., Vec3::X * x).unwrap();
            body.radius = 0.5;
            body.hertz_material.young = young;
            world.add_body(body);
        }
        let mut replay = System::from_checkpoint(&world.checkpoint().unwrap()).unwrap();
        for _ in 0..4 {
            world.step(1e-4).unwrap();
            replay.step(1e-4).unwrap();
            assert!(world.contact_load(1).unwrap().force.x > 0.);
            assert_eq!(world.contact_load(1), replay.contact_load(1));
            assert_eq!(world.checkpoint().unwrap(), replay.checkpoint().unwrap());
        }
    }

    #[test]
    fn malformed_hertz_sections_fail_even_with_valid_checksums() {
        let record = |mode: u8, count: usize, entries: &[(usize, f64, f64)]| {
            let mut w = legacy_bodies(2);
            for byte in HERTZ_TAG {
                w.u8(byte).unwrap();
            }
            w.u8(mode).unwrap();
            w.usize(count).unwrap();
            for &(id, young, poisson) in entries {
                w.usize(id).unwrap();
                w.f64(young).unwrap();
                w.f64(poisson).unwrap();
            }
            w.finish()
        };
        let first = (0, 1e5, 0.25);
        for bytes in [
            record(2, 0, &[]),
            record(0, 0, &[]),
            record(1, 1, &[]),
            record(1, 2, &[first]),
            record(1, 1, &[(2, 1e5, 0.25)]),
            record(1, 1, &[(0, 2e5, 0.3)]),
            record(1, 1, &[(0, -1., 0.2)]),
            record(1, 1, &[(0, 1e5, 1.)]),
            record(1, 2, &[first, first]),
            record(1, 2, &[(1, 1e5, 0.25), first]),
        ] {
            assert!(System::from_checkpoint(&bytes).is_none());
        }
    }

    #[test]
    fn nsc_trailer_is_independent_of_persistent_loads() {
        let mut system = System::new(Vec3::ZERO);
        system.set_spring_damper();
        system.joint_solver = Solver::Psor;
        // The legacy layout has no mesh mode record.
        system.mesh_contact_mode = MeshContactMode::Auto;
        let mut body = Body::new(2.0, Vec3::ZERO).unwrap();
        // The legacy layout has no contact record.
        body.collision_envelope = 0.;
        system.add_body(body);
        for with_load in [false, true] {
            if with_load {
                attach_load(&mut system);
            }
            let legacy = system.checkpoint().unwrap();
            assert_eq!(System::from_checkpoint(&legacy).unwrap().nsc, None);
            system.nsc = Some(MATERIAL);
            let saved = system.checkpoint().unwrap();
            // The NSC record is appended immediately before the CRC.
            let prefix = legacy.len() - 4;
            assert_eq!(saved.len(), legacy.len() + 44);
            assert_eq!(&saved[..prefix], &legacy[..prefix]);
            assert_eq!(&saved[prefix..prefix + 4], b"NS01");
            let mut restored = System::from_checkpoint(&saved).unwrap();
            assert_eq!(restored.nsc, Some(MATERIAL));
            assert_eq!(restored.loads, system.loads);
            assert_eq!(restored.checkpoint().unwrap(), saved);
            restored.nsc = None;
            assert_eq!(restored.checkpoint().unwrap(), legacy);
            system.nsc = None;
        }
    }

    #[test]
    fn rejects_invalid_partial_and_repeated_nsc_records() {
        let mut system = System::new(Vec3::ZERO);
        system.nsc = Some(Nsc {
            restitution: 1.5,
            ..MATERIAL
        });
        assert!(system.checkpoint().is_none());
        let values = [0.35, 0.8, 0.1, 0.2, 1.5];
        for end in 0..values.len() {
            let mut w = legacy_bodies(0);
            for b in NSC_TAG {
                w.u8(b).unwrap();
            }
            for &value in &values[..end] {
                w.f64(value).unwrap();
            }
            assert!(System::from_checkpoint(&w.finish()).is_none());
        }
        let mut w = legacy_bodies(0);
        for _ in 0..2 {
            for b in NSC_TAG {
                w.u8(b).unwrap();
            }
            for value in values {
                w.f64(value).unwrap();
            }
        }
        assert!(System::from_checkpoint(&w.finish()).is_none());
    }

    // Construct body records independently of Body::write so an encoding
    // change cannot make both sides of a compatibility check pass.
    fn shape_prefix(radius: f64, tag: u8) -> Writer {
        let mut w = Writer::new(TAG);
        w.f64(1.).unwrap();
        w.vec3(Vec3::X).unwrap();
        w.vec3(Vec3::ZERO).unwrap();
        w.quat(crate::math::Quat::IDENTITY).unwrap();
        w.vec3(Vec3::ZERO).unwrap();
        w.vec3(Vec3::new(1., 1., 1.)).unwrap();
        w.bool(false).unwrap();
        w.f64(radius).unwrap();
        w.u8(tag).unwrap();
        w
    }

    fn shape_record(radius: f64, tag: u8, dimensions: &[f64]) -> Vec<u8> {
        let mut w = shape_prefix(radius, tag);
        for &x in dimensions {
            w.f64(x).unwrap();
        }
        w.vec3(Vec3::Y).unwrap();
        w.vec3(Vec3::Z).unwrap();
        w.finish()
    }

    #[test]
    fn old_body_records_keep_their_exact_layout() {
        for bytes in [
            shape_record(0., 0, &[]),
            shape_record(0.25, 0, &[]),
            shape_record(0., 1, &[1., 2., 3.]),
            shape_record(0., 2, &[0.25, 0.]),
            shape_record(0., 2, &[0.25, 1.5]),
        ] {
            let mut r = Reader::new(&bytes, TAG).unwrap();
            let body = Body::read(&mut r).unwrap();
            assert!(r.done());
            assert!(body.cylinder.is_none());
            assert!(body.mesh.is_none());
            assert_eq!(body.mesh_sweep_radius, 0.);
            let mut w = Writer::new(TAG);
            body.write(&mut w).unwrap();
            assert_eq!(w.finish(), bytes);
        }
    }

    #[test]
    fn capsule_replay_preserves_dimensions_and_pending_loads() {
        let mut system = System::new(-Vec3::Z);
        for (x, height) in [(0., 0.), (4., 1.5)] {
            let mut body = Body::capsule(2., Vec3::X * x, 0.25, height).unwrap();
            body.apply_force_at(Vec3::Y, body.position + Vec3::Z);
            system.add_body(body);
        }
        let bytes = system.checkpoint().unwrap();
        let mut restored = System::from_checkpoint(&bytes).unwrap();
        for (body, height) in restored.bodies().iter().zip([0., 1.5]) {
            let capsule = body.capsule.as_ref().unwrap();
            assert_eq!(capsule.radius(), 0.25);
            assert_eq!(capsule.height(), height);
            assert_eq!(body.radius, 0.);
            assert!(body.cuboid.is_none());
        }
        assert_eq!(restored.checkpoint().unwrap(), bytes);
        system.step(0.01).unwrap();
        restored.step(0.01).unwrap();
        assert_eq!(restored.checkpoint().unwrap(), system.checkpoint().unwrap());
    }

    #[test]
    fn cylinder_checkpoint_preserves_shape_and_replays_contacts() {
        let record = shape_record(0., 3, &[0.12, 0.123]);
        let mut reader = Reader::new(&record, TAG).unwrap();
        let wheel = Body::read(&mut reader).unwrap();
        assert!(reader.done());
        assert_eq!(wheel.cylinder, Cylinder::new(0.12, 0.123));
        assert!(wheel.capsule.is_none() && wheel.cuboid.is_none());
        let mut writer = Writer::new(TAG);
        wheel.write(&mut writer).unwrap();
        assert_eq!(writer.finish(), record);

        for mode in [None, Some(Nsc::default())] {
            let mut world = System::new(-Vec3::Z * 9.81);
            world.joint_solver = Solver::Psor;
            assert!(world.set_nsc(mode));
            let mut floor = Body::cuboid(1., -Vec3::Z * 0.1, Vec3::new(2., 2., 0.2)).unwrap();
            floor.fixed = true;
            world.add_body(floor);
            let mut disk = Body::cylinder(1., Vec3::Z * 0.0614, 0.12, 0.123).unwrap();
            disk.apply_torque(Vec3::Z);
            world.add_body(disk);
            let state = world.checkpoint().unwrap();
            let mut copy = System::from_checkpoint(&state).unwrap();
            assert_eq!(copy.checkpoint().unwrap(), state);
            assert_eq!(copy.contacts().unwrap().len(), 4);
            for _ in 0..10 {
                world.step(0.0001).unwrap();
                copy.step(0.0001).unwrap();
            }
            assert_eq!(world.checkpoint(), copy.checkpoint());
        }
    }

    #[test]
    fn welded_mesh_replays_contacts_and_rolls_back_failed_steps() {
        let mut system = System::new(-Vec3::Z);
        let mut floor = Body::new(1., Vec3::Z).unwrap();
        floor.fixed = true;
        floor.family = 3;
        floor.material.friction = Some(0.4);
        let corner = Vec3::X + Vec3::Y;
        let vertices = vec![Vec3::ZERO, Vec3::X, Vec3::Y, Vec3::X, corner, Vec3::Y];
        let surface = TriangleMesh::new(vertices, vec![[0, 1, 2], [3, 4, 5]]).unwrap();
        floor.mesh = Some(CollisionMesh::new(surface).unwrap());
        system.add_body(floor);
        let mut ball = Body::new(1., Vec3::new(0.25, 0.25, 1.125)).unwrap();
        ball.radius = 0.15;
        ball.apply_force_at(Vec3::Y, ball.position + Vec3::X);
        system.add_body(ball);
        let saved = system.checkpoint().unwrap();
        let mut replay = System::from_checkpoint(&saved).unwrap();
        let mesh = replay.body(0).unwrap().mesh.as_ref().unwrap();
        assert_eq!(mesh.vertices(), &[Vec3::ZERO, Vec3::X, Vec3::Y, corner]);
        assert_eq!(mesh.faces(), &[[0, 1, 2], [1, 3, 2]]);
        assert_eq!(replay.checkpoint().unwrap(), saved);
        assert!(!replay.contacts().unwrap().is_empty());
        for _ in 0..4 {
            system.step(0.0001).unwrap();
            replay.step(0.0001).unwrap();
            assert_eq!(replay.checkpoint().unwrap(), system.checkpoint().unwrap());
        }
        replay.body_mut(1).unwrap().apply_force(Vec3::X * f64::MAX);
        let pending = replay.checkpoint().unwrap();
        assert!(replay.step(2.).is_err());
        assert_eq!(replay.checkpoint().unwrap(), pending);
        assert!(System::from_checkpoint(&pending[..pending.len() - 1]).is_none());
    }

    #[test]
    fn mesh_body_rejects_invalid_geometry_counts_and_truncation() {
        let vertices = [Vec3::ZERO, Vec3::X, Vec3::Y];
        let record = |radius, points: &[Vec3], triangles: &[[usize; 3]]| {
            let mut w = shape_prefix(radius, 4);
            w.usize(points.len()).unwrap();
            for p in points {
                // Include invalid floating-point encodings with a valid checksum.
                for value in [p.x, p.y, p.z] {
                    for byte in value.to_le_bytes() {
                        w.u8(byte).unwrap();
                    }
                }
            }
            w.usize(triangles.len()).unwrap();
            for face in triangles {
                for &id in face {
                    w.usize(id).unwrap();
                }
            }
            w.vec3(Vec3::Y).unwrap();
            w.vec3(Vec3::Z).unwrap();
            w.finish()
        };
        let decode = |bytes: &[u8]| {
            let mut r = Reader::new(bytes, TAG).unwrap();
            let body = Body::read(&mut r)?;
            r.done().then_some(body)
        };
        let face = [[0, 1, 2]];
        let bytes = record(0., &vertices, &face);
        let mut body = decode(&bytes).unwrap();
        assert_eq!(body.mesh_sweep_radius, 0.);
        let mut w = Writer::new(TAG);
        body.write(&mut w).unwrap();
        assert_eq!(w.finish(), bytes);
        body.radius = 1.;
        assert!(body.write(&mut Writer::new(TAG)).is_none());
        body.radius = 0.;
        body.cylinder = Cylinder::new(1., 1.);
        assert!(body.write(&mut Writer::new(TAG)).is_none());
        for bytes in [
            record(1., &vertices, &face),
            record(0., &vertices, &[]),
            record(0., &vertices, &[[0, 1, 3]]),
            record(0., &vertices, &[[0, 1, 1]]),
            record(0., &[Vec3::ZERO, Vec3::X, 2. * Vec3::X], &face),
            record(0., &[Vec3::ZERO, Vec3::X, Vec3::Y * f64::INFINITY], &face),
            record(0., &[Vec3::ZERO, Vec3::X, Vec3::Y, Vec3::X], &face),
        ] {
            assert!(decode(&bytes).is_none());
        }
        // Recompute the envelope checksum at every cut through the shape
        // payload, so the reader must detect partial triples and missing loads.
        let prefix = shape_prefix(0., 4).finish().len() - 4;
        for end in prefix..bytes.len() - 4 {
            let mut w = shape_prefix(0., 4);
            for &byte in &bytes[prefix..end] {
                w.u8(byte).unwrap();
            }
            assert!(decode(&w.finish()).is_none());
        }
        for count in [0, CollisionMesh::MAX_ELEMENTS + 1, u32::MAX as usize] {
            let mut w = shape_prefix(0., 4);
            w.usize(count).unwrap();
            assert!(decode(&w.finish()).is_none());
            let mut w = shape_prefix(0., 4);
            w.usize(vertices.len()).unwrap();
            for vertex in vertices {
                w.vec3(vertex).unwrap();
            }
            w.usize(count).unwrap();
            assert!(decode(&w.finish()).is_none());
        }
    }

    #[test]
    fn swept_mesh_roundtrips_and_requires_positive_finite_radius() {
        let surface =
            TriangleMesh::new(vec![Vec3::ZERO, Vec3::X, Vec3::Y], vec![[0, 1, 2]]).unwrap();
        let mesh = CollisionMesh::new(surface).unwrap();
        let record = |sphere_radius, sweep: f64| {
            let mut w = shape_prefix(sphere_radius, 5);
            // Write the bytes directly to test nonfinite input with a valid checksum.
            for byte in sweep.to_le_bytes() {
                w.u8(byte).unwrap();
            }
            write_mesh(&mut w, &mesh).unwrap();
            w.vec3(Vec3::Y).unwrap();
            w.vec3(Vec3::Z).unwrap();
            w.finish()
        };
        let decode = |bytes: &[u8]| {
            let mut r = Reader::new(bytes, TAG).unwrap();
            let body = Body::read(&mut r)?;
            r.done().then_some(body)
        };
        let bytes = record(0., 0.025);
        let mut body = decode(&bytes).unwrap();
        assert_eq!(body.mesh_sweep_radius, 0.025);
        assert_eq!(body.mesh.as_ref(), Some(&mesh));
        let mut w = Writer::new(TAG);
        body.write(&mut w).unwrap();
        assert_eq!(w.finish(), bytes);
        let mut system = System::default();
        system.add_body(body.clone());
        let saved = system.checkpoint().unwrap();
        let copy = System::from_checkpoint(&saved).unwrap();
        assert_eq!(copy.body(0).unwrap().mesh_sweep_radius, 0.025);
        assert_eq!(copy.checkpoint().unwrap(), saved);

        assert!(decode(&record(0.5, 0.025)).is_none());
        for invalid in [0., -0., -1., f64::INFINITY, f64::NEG_INFINITY, f64::NAN] {
            assert!(decode(&record(0., invalid)).is_none());
            if invalid != 0. {
                body.mesh_sweep_radius = invalid;
                assert!(body.write(&mut Writer::new(TAG)).is_none());
            }
        }
        body.mesh = None;
        body.mesh_sweep_radius = 0.025;
        assert!(body.write(&mut Writer::new(TAG)).is_none());
    }

    #[test]
    fn rejects_conflicting_and_invalid_shapes() {
        let mut system = System::default();
        system.add_body(Body::capsule(1., Vec3::ZERO, 0.5, 1.).unwrap());
        system.body_mut(0).unwrap().radius = 0.25;
        assert!(system.checkpoint().is_none());
        system.body_mut(0).unwrap().radius = 0.;
        system.body_mut(0).unwrap().cuboid = Cuboid::new(Vec3::new(1., 1., 1.));
        assert!(system.checkpoint().is_none());
        for bytes in [
            shape_record(0.25, 2, &[0.5, 1.]),
            shape_record(0.25, 1, &[1., 1., 1.]),
            shape_record(0., 2, &[0., 1.]),
            shape_record(0., 2, &[0.5, -1.]),
            shape_record(0., 2, &[0.5]),
            shape_record(0., 3, &[]),
            shape_record(0., 3, &[0., 1.]),
            shape_record(0., 3, &[0.5, 0.]),
            shape_record(0., 3, &[0.5, -1.]),
            shape_record(0.5, 3, &[0.5, 1.]),
            shape_record(0., 4, &[0.5, 1.]),
            shape_record(0., 5, &[0.5, 1.]),
            shape_record(0., 6, &[]),
        ] {
            let mut r = Reader::new(&bytes, TAG).unwrap();
            assert!(Body::read(&mut r).is_none());
        }
    }

    #[test]
    fn persistent_loads_and_plastic_history_replay_identically() {
        use crate::{
            loads::Modulation,
            math::{Frame, Quat},
        };
        let mut system = System::new(Vec3::ZERO);
        let mut support = Body::new(1.0, Vec3::ZERO).unwrap();
        support.fixed = true;
        system.add_body(support);
        system.add_body(Body::new(2.0, Vec3::X).unwrap());
        for (i, modulation) in [
            Modulation::Constant(-0.25),
            Modulation::Ramp {
                intercept: 1.0,
                slope: 2.0,
            },
            Modulation::Sine {
                amplitude: 3.0,
                frequency_hz: 2.0,
                phase: 0.2,
                shift: 0.1,
            },
            Modulation::SineStep {
                start: 0.0,
                end: 1.0,
                from: -1.0,
                to: 1.0,
            },
        ]
        .into_iter()
        .enumerate()
        {
            system
                .add_load(BodyLoad {
                    body: 1,
                    vector: Vec3::Y,
                    local: i % 2 == 0,
                    point: (i < 2).then_some(Vec3::Z),
                    point_local: i == 1,
                    reaction: (i == 2).then_some(0),
                    modulation,
                    compiled_frame: None,
                })
                .unwrap();
        }
        let mut stiffness = [[0.; 6]; 6];
        let mut damping = [[0.; 6]; 6];
        for i in 0..3 {
            stiffness[i][i] = 100.0;
            damping[i][i] = 1.0;
        }
        let frame = Frame::new(Vec3::Y, Quat::from_axis_angle(Vec3::Z, 0.3));
        let mut mount = Bushing::new(0, 1, frame, stiffness, damping, system.bodies()).unwrap();
        mount.preload[0] = 0.1;
        mount.yield_force = Some(Vec3::new(1., 2., 3.));
        system.add_bushing(mount).unwrap();
        let mut coupled = Bushing::new(0, 1, frame, stiffness, damping, system.bodies()).unwrap();
        coupled.stiffness[1][5] = 1.5;
        coupled.damping[5][1] = 0.8;
        coupled.neutral.position = Vec3::Z * 0.1;
        coupled.preload[4] = 0.3;
        system.add_bushing(coupled).unwrap();
        system.body_mut(1).unwrap().position += Vec3::X * 0.5;
        system.step(0.001).unwrap();
        assert!(system.bushings[0].plastic.norm() > 0.0);
        let bytes = system.checkpoint().unwrap();
        let mut restored = System::from_checkpoint(&bytes).unwrap();
        assert_eq!(restored.loads, system.loads);
        assert_eq!(restored.bushings, system.bushings);
        for _ in 0..8 {
            system.step(0.001).unwrap();
            restored.step(0.001).unwrap();
            assert_eq!(system.checkpoint().unwrap(), restored.checkpoint().unwrap());
        }
        system.bushings[0].yield_force = None;
        assert!(system.checkpoint().is_none());
        restored.bushings[1].local_b.rotation = Quat::new(0.0, 0.0, 0.0, 0.0);
        assert!(restored.checkpoint().is_none());
    }

    #[test]
    fn a_fixed_body_keeps_its_quaternion_derivative_for_the_next_unfix() {
        use crate::math::Quat;
        let mut world = System::from_checkpoint(&legacy_bodies(3).finish()).unwrap();
        let q = Quat::new(0., 1. + f64::EPSILON, 0., 0.);
        let qdot = Quat::new(0., 0., 1., 0.);
        let body = &mut world.bodies[0];
        body.orientation = q.normalized();
        body.angular_velocity = (2. * q.x) * Vec3::Z;
        body.rotation_state = Some((q, Some(qdot)));
        body.fixed = true;
        let mut copy = System::from_checkpoint(&world.checkpoint().unwrap()).unwrap();
        for w in [&mut world, &mut copy] {
            w.bodies[0].fixed = false;
        }
        assert_eq!(world.bodies[0].rotation_state(), Some((q, qdot)));
        assert_eq!(copy.bodies[0].rotation_state(), Some((q, qdot)));
        assert_eq!(copy.checkpoint().unwrap(), world.checkpoint().unwrap());
    }

    /// A checkpoint of three overlapping-or-near spheres and one body without a collider, with the proximity record
    /// rewritten to hold `order` and `pairs`.
    fn proximity_record(order: &[(u32, u32)], pairs: &[(u32, u32)]) -> (System, Vec<u8>) {
        let mut live = System::new(Vec3::ZERO);
        for (x, radius) in [(0., 0.4), (0.5, 0.4), (3., 0.4), (9., 0.)] {
            let mut body = Body::new(1., Vec3::new(x, 0., 0.)).unwrap();
            body.radius = radius;
            live.add_body(body);
        }
        live.update_proximities().unwrap();
        let bytes = live.checkpoint().unwrap();
        let content = &bytes[..bytes.len() - 4];
        let at = content
            .windows(4)
            .rposition(|w| w == PROXIMITY_TAG)
            .unwrap()
            + 4;
        let mut edited = content[..at].to_vec();
        let mut tree = Writer::new(TAG);
        StaleTree::of(live.proximity.tree.as_ref().unwrap())
            .write(&mut tree)
            .unwrap();
        let tree = tree.finish();
        let header = Writer::new(TAG).finish().len() - 4;
        edited.extend(&tree[header..tree.len() - 4]);
        for list in [order, pairs] {
            edited.extend(u32::try_from(list.len()).unwrap().to_le_bytes());
            for &(a, b) in list {
                edited.extend(a.to_le_bytes());
                edited.extend(b.to_le_bytes());
            }
        }
        edited.extend(crate::archive::crc32(&edited).to_le_bytes());
        (live, edited)
    }

    #[test]
    fn rejects_a_proximity_record_that_no_update_can_make() {
        let (live, same) = proximity_record(&[(1, 0)], &[(0, 1)]);
        assert_eq!(live.proximity.moving, [(1, 0)]);
        assert_eq!(same, live.checkpoint().unwrap());
        let restored = System::from_checkpoint(&same).unwrap();
        assert_eq!(restored.checkpoint().unwrap(), same);
        let many: Vec<_> = (0..1000).map(|_| (1, 0)).collect();
        for (order, pairs) in [
            // A repeated pair in either list: the restored world would report it twice.
            (vec![(1, 0), (1, 0)], vec![(0, 1)]),
            (vec![(1, 0), (0, 1)], vec![(0, 1)]),
            (vec![(1, 0)], vec![(0, 1), (0, 1)]),
            // Reported pairs that the order of the tree does not hold, or an order pair not reported.
            (vec![(1, 0)], vec![(1, 2)]),
            (vec![(1, 0)], vec![]),
            (vec![(1, 0), (2, 0)], vec![(0, 1)]),
            // A body without a collider is no leaf of the tree.
            (vec![(1, 0), (3, 0)], vec![(0, 1), (0, 3)]),
            // More pairs than the three leaves can form.
            (many.clone(), vec![(0, 1)]),
        ] {
            let (_, bytes) = proximity_record(&order, &pairs);
            assert!(
                System::from_checkpoint(&bytes).is_none(),
                "{:?} {pairs:?}",
                &order[..order.len().min(3)]
            );
        }
    }

    #[test]
    fn rejects_a_proximity_record_with_an_unknown_or_repeated_body() {
        let mut live = System::new(Vec3::ZERO);
        for x in [0., 0.5, 3.] {
            let mut body = Body::new(1., Vec3::new(x, 0., 0.)).unwrap();
            body.radius = 0.4;
            live.add_body(body);
        }
        live.update_proximities().unwrap();
        let bytes = live.checkpoint().unwrap();
        let content = &bytes[..bytes.len() - 4];
        assert!(content.windows(4).any(|w| w == PROXIMITY_TAG));
        // The record ends with the reported pair (0, 1). Name a body that does not exist, then body 0 twice.
        let end = content.len();
        assert_eq!(content[end - 4..], 1u32.to_le_bytes());
        for b in [7u32, 0] {
            let mut edited = content.to_vec();
            edited[end - 4..].copy_from_slice(&b.to_le_bytes());
            let crc = crate::archive::crc32(&edited);
            edited.extend(crc.to_le_bytes());
            assert!(System::from_checkpoint(&edited).is_none());
        }
        let mut same = content.to_vec();
        same.extend(crate::archive::crc32(&same).to_le_bytes());
        assert!(System::from_checkpoint(&same).is_some());
    }
}
