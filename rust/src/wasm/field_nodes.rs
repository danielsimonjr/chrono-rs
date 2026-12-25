//! WebAssembly access to `crate::field::node_field`: ChField and
//! ChFieldData in a registry of at most [MAX_FIELDS] fields, and the
//! ChNodeFEAfieldXYZ getters.
//!
//! Vectors pass through the input buffer as f64 values and come back in
//! the output buffer. A call returns the output count, or 0 when it was
//! refused, with the field unchanged.
use super::geometry::{DATA, INPUT};
use crate::field::node_field::{FieldData, FieldKind, FieldNode, NodeField, MAX_FIELD_NODES};
use crate::math::Vec3;
use std::cell::RefCell;

/// Most fields of the registry.
pub const MAX_FIELDS: usize = 64;
/// Most values of one system vector: 4 MiB. A call holds at most three of
/// them in the input, their copies and one output with its copy, about 40
/// MiB in all.
pub const MAX_VECTOR: usize = 1 << 19;
/// Most nodes of all fields together: about 22 MiB for fields of 16
/// states per node.
pub const MAX_TOTAL_NODES: usize = MAX_FIELD_NODES;

thread_local! {
    static FIELDS: RefCell<Vec<NodeField>> = const { RefCell::new(Vec::new()) };
}

pub(super) fn publish(values: impl IntoIterator<Item = f64>) -> usize {
    DATA.with_borrow_mut(|data| {
        data.clear();
        data.extend(values);
        data.len()
    })
}

pub(super) fn input(limit: usize) -> Option<Vec<f64>> {
    INPUT.with_borrow(|bytes| {
        let (chunks, rest) = bytes.as_chunks::<8>();
        (rest.is_empty() && chunks.len() <= limit)
            .then(|| chunks.iter().map(|c| f64::from_le_bytes(*c)).collect())
    })
}

fn with<R>(handle: u32, f: impl FnOnce(&mut NodeField) -> Option<R>) -> Option<R> {
    FIELDS.with_borrow_mut(|all| all.get_mut(handle as usize).and_then(f))
}

pub(super) fn kind(code: u32, n: u32) -> Option<FieldKind> {
    Some(match code {
        1 => FieldKind::Scalar,
        2 => FieldKind::Vector,
        3 => FieldKind::Temperature,
        4 => FieldKind::ElectricPotential,
        5 => FieldKind::Displacement3D,
        6 => FieldKind::Generic(n as usize),
        _ => return None,
    })
}

/// Creates a field: kind 1 ChFieldScalar, 2 ChFieldVector, 3
/// ChFieldTemperature, 4 ChFieldElectricPotential, 5 ChFieldDisplacement3D,
/// 6 `ChField<ChFieldDataGeneric<n>>`. Returns the handle, or `u32::MAX`.
#[no_mangle]
pub extern "C" fn node_field_create(code: u32, n: u32) -> u32 {
    let Some(field) = kind(code, n).and_then(NodeField::new) else {
        return u32::MAX;
    };
    FIELDS.with_borrow_mut(|all| {
        if all.len() >= MAX_FIELDS {
            return u32::MAX;
        }
        all.push(field);
        all.len() as u32 - 1
    })
}

/// Removes every field.
#[no_mangle]
pub extern "C" fn node_field_clear() {
    FIELDS.with_borrow_mut(Vec::clear);
}

/// AddNode; with `reference` 1 the node is a ChNodeFEAfieldXYZ at (x, y,
/// z), where which a displacement field starts. Returns 1, or 0.
#[no_mangle]
pub extern "C" fn node_field_add_node(
    handle: u32,
    node: u32,
    reference: u32,
    x: f64,
    y: f64,
    z: f64,
) -> u32 {
    let total: usize = FIELDS.with_borrow(|all| all.iter().map(NodeField::num_nodes).sum());
    let held = with(handle, |f| f.is_node_added(node as usize).then_some(())).is_some();
    if total >= MAX_TOTAL_NODES && !held {
        return 0;
    }
    let added = with(handle, |f| match reference {
        0 => f.add_node(node as usize).ok(),
        1 => f
            .add_field_node(node as usize, &FieldNode::new(Vec3::new(x, y, z)))
            .ok(),
        _ => None,
    });
    u32::from(added.is_some())
}

/// RemoveNode: 1 when removed, 0 when the field did not hold the node or
/// the handle is unknown.
#[no_mangle]
pub extern "C" fn node_field_remove_node(handle: u32, node: u32) -> u32 {
    u32::from(with(handle, |f| f.remove_node(node as usize).then_some(())).is_some())
}

/// IsNodeAdded: 1 or 0.
#[no_mangle]
pub extern "C" fn node_field_is_node_added(handle: u32, node: u32) -> u32 {
    u32::from(with(handle, |f| f.is_node_added(node as usize).then_some(())).is_some())
}

/// GetNumNodes, GetNumFieldCoordsPosLevel, GetNumFieldCoordsVelLevel,
/// IsFirstOrderField, GetNumCoordsPosLevel, GetNumCoordsVelLevel, the
/// offsets x and w of the item and the time (9 values), then the nodes in
/// the order of the iterator.
#[no_mangle]
pub extern "C" fn node_field_info(handle: u32) -> usize {
    let Some(values) = with(handle, |f| {
        let (ox, ow) = f.offsets();
        let mut v = vec![
            f.num_nodes() as f64,
            f.num_field_coords_pos_level() as f64,
            f.num_field_coords_vel_level() as f64,
            f64::from(u8::from(f.is_first_order_field())),
            f.num_coords_pos_level() as f64,
            f.num_coords_vel_level() as f64,
            ox as f64,
            ow as f64,
            f.time(),
        ];
        v.extend(f.iter().map(|(n, _)| n as f64));
        Some(v)
    }) else {
        return 0;
    };
    publish(values)
}

/// Writes the data of one node from the input: `what` 0 State, 1 StateDt,
/// 2 Load, 3 SetPos, 4 SetPosDt, 5 SetPosDt2 (three values each for the
/// last three), 6 the node mass, 7 SetFixed (0 or 1), 8 the state of its
/// ChVariables. Returns 1, or 0 with the data unchanged.
#[no_mangle]
pub extern "C" fn node_field_set(handle: u32, node: u32, what: u32) -> u32 {
    let Some(v) = input(16) else {
        return 0;
    };
    let vec3 = |v: &[f64]| (v.len() == 3).then(|| Vec3::new(v[0], v[1], v[2]));
    let done = with(handle, |f| {
        let d = f.node_data_mut(node as usize)?;
        match what {
            0 => d.set_state(&v).ok(),
            1 => d.set_state_dt(&v).ok(),
            2 => d.set_load(&v).ok(),
            3 => d.set_pos(vec3(&v)?).ok(),
            4 => d.set_pos_dt(vec3(&v)?).ok(),
            5 => d.set_pos_dt2(vec3(&v)?).ok(),
            6 if v.len() == 1 => d.set_node_mass(v[0]).ok(),
            7 if v.len() == 1 && (v[0] == 0. || v[0] == 1.) => {
                d.set_fixed(v[0] == 1.);
                Some(())
            }
            8 => d.set_variables_state(&v).ok(),
            _ => None,
        }
    });
    u32::from(done.is_some())
}

fn data_values(d: &FieldData) -> Vec<f64> {
    let nan = f64::NAN;
    let opt = |o: Option<usize>| o.map_or(-1., |v| v as f64);
    let mut v = vec![
        f64::from(u8::from(d.is_fixed())),
        opt(d.offset_pos_level()),
        opt(d.offset_vel_level()),
    ];
    v.extend(d.state());
    v.extend(d.state_dt());
    v.extend(d.load());
    let (q, force) = d.variables();
    v.extend(q);
    v.extend(force);
    let p = |o: Option<Vec3>| o.map_or([nan; 3], |p| [p.x, p.y, p.z]);
    v.extend(p(d.pos_dt2()));
    v.extend(p(d.vpos()));
    v.extend([
        d.node_mass().unwrap_or(nan),
        d.dummy().unwrap_or(nan),
        d.temperature().or(d.potential()).unwrap_or(nan),
    ]);
    v
}

/// The data of one node: IsFixed, DataGetOffsetPosLevel and
/// DataGetOffsetVelLevel (−1 before a setup), State, StateDt and Load (n
/// each), the state and the force of the ChVariables (n each), then
/// GetPosDt2 and Vpos (NaN unless a displacement), the node mass (NaN
/// unless a displacement), _dummy_ and T() or V() (NaN unless first order).
#[no_mangle]
pub extern "C" fn node_field_get(handle: u32, node: u32) -> usize {
    match with(handle, |f| f.node_data(node as usize).map(data_values)) {
        Some(v) => publish(v),
        None => 0,
    }
}

/// SetOffset_x, SetOffset_w, then Setup. Returns 1, or 0.
#[no_mangle]
pub extern "C" fn node_field_setup(handle: u32, offset_x: u32, offset_w: u32) -> u32 {
    let done = with(handle, |f| {
        f.set_offsets(offset_x as usize, offset_w as usize);
        f.setup();
        Some(())
    });
    u32::from(done.is_some())
}

/// Update(time) and ForceToRest. Returns 1, or 0.
#[no_mangle]
pub extern "C" fn node_field_update(handle: u32, time: f64) -> u32 {
    let done = with(handle, |f| {
        time.is_finite().then(|| {
            f.update(time);
            f.force_to_rest();
        })
    });
    u32::from(done.is_some())
}

/// The system vector operations, on vectors of `nx` (position level) and
/// `nv` (velocity level) values that the input holds in the order given:
/// 1 IntStateGather (x, v) → time, x, v; 2 IntStateScatter (x, v) at the
/// time `c` → time; 3 IntStateGatherAcceleration (a) → a; 4
/// IntStateScatterAcceleration (a) → 1; 5 IntStateIncrement (x_new, x, Dv)
/// → x_new; 6 IntStateGetIncrement (x_new, x, Dv) → Dv; 7 IntLoadResidual_F
/// (R) with factor `c` → R; 8 IntLoadResidual_Mv (R, w) → R; 9
/// IntLoadLumpedMass_Md (Md) → Md, error; 10 IntToDescriptor (v, R) → 1;
/// 11 IntFromDescriptor (v) → v. The output starts with 1, then the
/// values listed. `off_a` is the position-level offset (or
/// the only one) and `off_b` the velocity-level offset. Returns 0 when the
/// call is refused, with the field unchanged.
#[no_mangle]
pub extern "C" fn node_field_vectors(
    handle: u32,
    op: u32,
    off_a: u32,
    off_b: u32,
    c: f64,
    nx: u32,
    nv: u32,
) -> usize {
    let (nx, nv, oa, ob) = (nx as usize, nv as usize, off_a as usize, off_b as usize);
    if nx > MAX_VECTOR || nv > MAX_VECTOR || !c.is_finite() {
        return 0;
    }
    let sizes: &[usize] = match op {
        1 | 2 => &[nx, nv],
        3 | 4 | 7 | 9 | 11 => &[nv],
        5 | 6 => &[nx, nx, nv],
        8 | 10 => &[nv, nv],
        _ => return 0,
    };
    let Some(v) = input(3 * MAX_VECTOR).filter(|v| v.len() == sizes.iter().sum::<usize>()) else {
        return 0;
    };
    let mut parts: Vec<Vec<f64>> = Vec::with_capacity(sizes.len());
    let mut at = 0;
    for &s in sizes {
        parts.push(v[at..at + s].to_vec());
        at += s;
    }
    drop(v);
    let out = with(handle, |f| {
        Some(match op {
            1 => {
                let (x, rest) = parts.split_at_mut(1);
                let t = f.int_state_gather(oa, &mut x[0], ob, &mut rest[0]).ok()?;
                std::iter::once(t).chain(parts.concat()).collect()
            }
            2 => {
                f.int_state_scatter(oa, &parts[0], ob, &parts[1], c).ok()?;
                vec![f.time()]
            }
            3 => {
                f.int_state_gather_acceleration(oa, &mut parts[0]).ok()?;
                parts.swap_remove(0)
            }
            4 => {
                f.int_state_scatter_acceleration(oa, &parts[0]).ok()?;
                vec![1.]
            }
            5 => {
                let (xn, rest) = parts.split_at_mut(1);
                f.int_state_increment(oa, &mut xn[0], &rest[0], ob, &rest[1])
                    .ok()?;
                parts.swap_remove(0)
            }
            6 => {
                let (head, dv) = parts.split_at_mut(2);
                f.int_state_get_increment(oa, &head[0], &head[1], ob, &mut dv[0])
                    .ok()?;
                parts.swap_remove(2)
            }
            7 => {
                f.int_load_residual_f(oa, &mut parts[0], c).ok()?;
                parts.swap_remove(0)
            }
            8 => {
                let (r, w) = parts.split_at_mut(1);
                f.int_load_residual_mv(oa, &mut r[0], &w[0], c).ok()?;
                parts.swap_remove(0)
            }
            9 => {
                let err = f.int_load_lumped_mass_md(oa, &mut parts[0], c).ok()?;
                let mut md = parts.swap_remove(0);
                md.push(err);
                md
            }
            10 => {
                f.int_to_descriptor(oa, &parts[0], &parts[1]).ok()?;
                vec![1.]
            }
            11 => {
                f.int_from_descriptor(oa, &mut parts[0]).ok()?;
                parts.swap_remove(0)
            }
            _ => return None,
        })
    });
    match out {
        Some(v) => publish(std::iter::once(1.).chain(v)),
        None => 0,
    }
}

/// A ChNodeFEAfieldXYZ at (x, y, z) after SetReferencePos(nx, ny, nz),
/// Relax, ForceToRest and SetFixed(true): GetReferencePos, IsFixed,
/// GetNumCoordsPosLevel, SupportsCheckpoint, then the reference position
/// of a copy, with `compiled_quirks` that of the compiled copy
/// constructor. Zero means rejected (a nonfinite position).
#[no_mangle]
pub extern "C" fn field_node_properties(
    x: f64,
    y: f64,
    z: f64,
    nx: f64,
    ny: f64,
    nz: f64,
    compiled_quirks: bool,
) -> usize {
    let (start, next) = (Vec3::new(x, y, z), Vec3::new(nx, ny, nz));
    if !start.is_finite() || !next.is_finite() {
        return 0;
    }
    let mut node = FieldNode::new(start);
    node.set_reference_pos(next);
    node.relax();
    node.force_to_rest();
    node.set_fixed(true);
    let copy = if compiled_quirks {
        node.compiled_copy()
    } else {
        node
    };
    let (r, c) = (node.reference_pos(), copy.reference_pos());
    publish([
        r.x,
        r.y,
        r.z,
        f64::from(u8::from(node.is_fixed())),
        node.num_coords_pos_level() as f64,
        f64::from(u8::from(node.supports_checkpoint())),
        c.x,
        c.y,
        c.z,
    ])
}

/// [MAX_TOTAL_NODES], for the limit tests.
#[no_mangle]
pub extern "C" fn node_field_max_nodes() -> u32 {
    MAX_TOTAL_NODES as u32
}

/// The most nodes of a fallback ComputeJ in field_element_query.
const MAX_FALLBACK_NODES: usize = 64;

/// Most queries of one field_array_query call: with the largest array and
/// its resized copy, one call stays near 60 MiB.
pub const MAX_ARRAY_QUERIES: usize = 1 << 16;

// The element of kind 1 (tetrahedron) or 2 (hexahedron) from 12 or 24
// position values.
fn element(kind: u32, v: &[f64]) -> Option<crate::field::deformation::FieldElement> {
    use crate::field::deformation::FieldElement;
    let p = |i: usize| Vec3::new(v[3 * i], v[3 * i + 1], v[3 * i + 2]);
    let e = match (kind, v.len()) {
        (1, 12) => FieldElement::Tetrahedron4(std::array::from_fn(p)),
        (2, 24) => FieldElement::Hexahedron8(std::array::from_fn(p)),
        _ => return None,
    };
    e.nodes().iter().all(|n| n.is_finite()).then_some(e)
}

fn put_matrix(out: &mut Vec<f64>, j: &[[f64; 3]; 3]) {
    out.extend(j.iter().flatten());
}

/// The queries of the field elements. Kind 1 ChFieldElementTetrahedron4
/// and 2 ChFieldElementHexahedron8 from their 12 or 24 node values:
/// GetSpatialDimensions, GetManifoldDimensions, GetNumNodes, GetNumFaces,
/// IsTetrahedronIntegrationCompatible, IsTrianglePrismIntegrationCompatible
/// and GetQuadratureOrder, then GetNode of each node, after Update and
/// SetupInitial. Kind 3 ChFieldTetrahedron4Face and 4
/// ChFieldHexahedron8Face (face `face` of the element of kind 1 or 2) at
/// (u, v): GetSpatialDimensions, GetManifoldDimensions, GetNumNodes,
/// IsTriangleIntegrationCompatible, the ComputeJ return, J row-major,
/// ComputeNormal, ComputeN, GetNode of each face node, then 1 for each of
/// ComputedNde, ComputeJinv, GetNumQuadraturePointsForOrder and
/// GetMaterialPointWeight that the class refuses (it throws). Kind 5 the
/// ChFieldElementLine fallback ComputeJ from n positions and n dN/dη
/// values, kind 6 the ChFieldElementSurface fallback from n positions and
/// n pairs of dN/dη (at most 64 nodes): GetManifoldDimensions, the return
/// and J. Kind 7 ChFEModelThermoDeformation::ComputeB from F (9,
/// row-major) and dN/dX of n nodes (3 each, at most 64 nodes): the 9 rows of
/// 4 n values. Zero means rejected.
#[no_mangle]
pub extern "C" fn field_element_query(
    kind: u32,
    face: u32,
    u: f64,
    v: f64,
    compiled_quirks: bool,
) -> usize {
    let Some(values) = input(5 * MAX_FALLBACK_NODES) else {
        return 0;
    };
    let mut out = Vec::new();
    match kind {
        1 | 2 => {
            let Some(mut e) = element(kind, &values) else {
                return 0;
            };
            e.update();
            e.setup_initial();
            out.extend([
                e.spatial_dimensions() as f64,
                e.manifold_dimensions() as f64,
                e.nodes().len() as f64,
                e.num_faces() as f64,
                f64::from(u8::from(e.is_tetrahedron_integration_compatible())),
                f64::from(u8::from(e.is_triangle_prism_integration_compatible())),
                e.default_order() as f64,
            ]);
            for n in 0..e.nodes().len() {
                let p = e.node(n).unwrap_or(Vec3::ZERO);
                out.extend([p.x, p.y, p.z]);
            }
        }
        3 | 4 => {
            let Some(f) = element(kind - 2, &values).and_then(|e| e.face(face as usize)) else {
                return 0;
            };
            let (Some((j, r)), Ok(normal)) = (f.jacobian(u, v, compiled_quirks), f.normal(u, v))
            else {
                return 0;
            };
            if !(u.is_finite() && v.is_finite()) {
                return 0;
            }
            out.extend([
                f.spatial_dimensions() as f64,
                f.manifold_dimensions() as f64,
                f.num_nodes() as f64,
                f64::from(u8::from(f.is_triangle_integration_compatible())),
                r,
            ]);
            put_matrix(&mut out, &j);
            out.extend([normal.x, normal.y, normal.z]);
            out.extend(f.shape(u, v));
            for n in 0..f.num_nodes() {
                let p = f.node(n).unwrap_or(Vec3::ZERO);
                out.extend([p.x, p.y, p.z]);
            }
            let refused = |b: bool| f64::from(u8::from(b));
            out.extend([
                refused(f.shape_derivatives(u, v).is_none()),
                refused(f.jacobian_inverse(u, v).is_none()),
                refused(f.quadrature_point_count(1).is_none()),
                refused(f.material_point_weight(1, 0).is_none()),
            ]);
        }
        5 | 6 => {
            let width = if kind == 5 { 4 } else { 5 };
            let n = values.len() / width;
            if n == 0 || n > MAX_FALLBACK_NODES || values.len() % width != 0 {
                return 0;
            }
            let nodes: Vec<Vec3> = (0..n)
                .map(|i| Vec3::new(values[3 * i], values[3 * i + 1], values[3 * i + 2]))
                .collect();
            let d = &values[3 * n..];
            let result = if kind == 5 {
                crate::field::face::line_jacobian(&nodes, d)
            } else {
                let pairs: Vec<[f64; 2]> = d.as_chunks::<2>().0.to_vec();
                crate::field::face::surface_jacobian(&nodes, &pairs, compiled_quirks)
            };
            let Some((j, r)) = result else {
                return 0;
            };
            let manifold = if kind == 5 {
                crate::field::face::LINE_MANIFOLD_DIMENSIONS
            } else {
                crate::field::face::SURFACE_MANIFOLD_DIMENSIONS
            };
            out.extend([manifold as f64, r]);
            put_matrix(&mut out, &j);
        }
        7 => {
            let (matrix, rest) = values.as_chunks::<3>();
            let Some((f, dndx)) = matrix.split_first_chunk::<3>() else {
                return 0;
            };
            if !rest.is_empty() || dndx.is_empty() || dndx.len() > MAX_FALLBACK_NODES {
                return 0;
            }
            let Some(b) = crate::field::deformation::thermo_strain_matrix(dndx, f) else {
                return 0;
            };
            out.extend((0..9).flat_map(|r| b.iter().map(move |column| column[r])));
        }
        _ => return 0,
    }
    publish(out)
}

/// ChFieldElementLoadableVolume (kind 1 tetrahedron, 2 hexahedron) or
/// ChFieldElementLoadableSurface (kind 3 a tetrahedron face, 4 a
/// hexahedron face, `face` its index) on field `handle`. The input holds
/// the element positions (12 or 24 values), the field nodes of the element
/// (4 or 8) or of the face (3 or 4, in face order), then the vectors of
/// the operation, each of `n` values: op 0 none, giving
/// GetLoadableNumCoordsPosLevel, GetLoadableNumCoordsVelLevel, GetDensity
/// (NaN for a surface), IsTetrahedronIntegrationNeeded,
/// IsTrianglePrismIntegrationNeeded, IsTriangleIntegrationNeeded, the count
/// of LoadableGetVariables and GetNumFieldCoords; op 1
/// LoadableGetStateBlockPosLevel and op 2 LoadableGetStateBlockVelLevel
/// into the vector at `off_a`; op 3 LoadableStateIncrement (x_new, x, Dv)
/// at `off_a` and `off_b`, giving x_new; op 4 LoadableGetVariables, giving
/// the state then the force of the ChVariables of each node. Zero means
/// rejected.
#[no_mangle]
pub extern "C" fn node_field_loadable(
    handle: u32,
    kind: u32,
    face: u32,
    op: u32,
    off_a: u32,
    off_b: u32,
    n: u32,
) -> usize {
    use crate::field::face::{FieldLoadable, LoadableElement};
    let n = n as usize;
    if n > MAX_VECTOR {
        return 0;
    }
    let Some(values) = input(24 + 8 + 3 * MAX_VECTOR) else {
        return 0;
    };
    let (positions, count) = match kind {
        1 | 3 => (12, if kind == 1 { 4 } else { 3 }),
        2 => (24, 8),
        4 => (24, 4),
        _ => return 0,
    };
    let vectors = match op {
        0 | 4 => 0,
        1 | 2 => 1,
        3 => 3,
        _ => return 0,
    };
    if values.len() != positions + count + vectors * n {
        return 0;
    }
    let Some(e) = element(
        if kind == 1 || kind == 3 { 1 } else { 2 },
        &values[..positions],
    ) else {
        return 0;
    };
    let ids = &values[positions..positions + count];
    if !ids
        .iter()
        .all(|&i| i >= 0. && i <= f64::from(u32::MAX) && i.fract() == 0.)
    {
        return 0;
    }
    let ids: Vec<usize> = ids.iter().map(|&i| i as usize).collect();
    let target = if kind <= 2 {
        Some(LoadableElement::Volume(e))
    } else {
        e.face(face as usize).map(LoadableElement::Surface)
    };
    let Some(l) = target.and_then(|t| FieldLoadable::new(t, ids)) else {
        return 0;
    };
    // One vector of n values per part, empty ones included, so that an empty
    // vector is refused by the range checks of the library.
    let rest = &values[positions + count..];
    let mut parts: Vec<Vec<f64>> = (0..vectors)
        .map(|k| rest[k * n..(k + 1) * n].to_vec())
        .collect();
    let (oa, ob) = (off_a as usize, off_b as usize);
    let out = with(handle, |f| {
        Some(match op {
            0 => {
                let volume = matches!(l.element(), LoadableElement::Volume(_));
                let flag = |b: bool| f64::from(u8::from(b));
                vec![
                    l.num_coords_pos_level(f) as f64,
                    l.num_coords_vel_level(f) as f64,
                    if volume { l.density() } else { f64::NAN },
                    flag(l.is_tetrahedron_integration_needed()),
                    flag(l.is_triangle_prism_integration_needed()),
                    flag(l.is_triangle_integration_needed()),
                    l.variables(f).ok()?.len() as f64,
                    l.num_field_coords(f) as f64,
                ]
            }
            1 => {
                l.state_block_pos_level(f, oa, &mut parts[0]).ok()?;
                parts.swap_remove(0)
            }
            2 => {
                l.state_block_vel_level(f, oa, &mut parts[0]).ok()?;
                parts.swap_remove(0)
            }
            3 => {
                let (xn, rest) = parts.split_at_mut(1);
                l.state_increment(f, oa, &mut xn[0], &rest[0], ob, &rest[1])
                    .ok()?;
                parts.swap_remove(0)
            }
            _ => {
                let vars = l.variables(f).ok()?;
                vars.iter()
                    .flat_map(|(q, force)| q.iter().chain(force.iter()).copied())
                    .collect()
            }
        })
    });
    match out {
        Some(v) => publish(std::iter::once(1.).chain(v)),
        None => 0,
    }
}

/// Most input values of field_model_query.
const MAX_MODEL_INPUT: usize = 1 << 20;

// Reads the next value as a count or index of at most `max`.
pub(super) fn take_index(values: &mut std::slice::Iter<'_, f64>, max: usize) -> Option<usize> {
    let v = *values.next()?;
    (v >= 0. && v.fract() == 0. && v <= max as f64).then_some(v as usize)
}

pub(super) fn take_vec3(values: &mut std::slice::Iter<'_, f64>) -> Option<Vec3> {
    let (x, y, z) = (*values.next()?, *values.next()?, *values.next()?);
    Some(Vec3::new(x, y, z))
}

// The bookkeeping answers of one model, as field_model_query lists them.
fn model_answers(
    m: &impl crate::field::fe_model::FieldModel,
    slots: usize,
    out: &mut Vec<f64>,
) -> Option<()> {
    let flag = |b: bool| f64::from(u8::from(b));
    out.extend((0..slots).map(|id| flag(m.is_element_added(id))));
    out.extend([
        m.num_fields() as f64,
        m.num_per_node_coords_pos_level() as f64,
        m.num_per_node_coords_vel_level() as f64,
        m.num_nodes(false) as f64,
        m.num_nodes(true) as f64,
    ]);
    out.push(m.elements().count() as f64);
    for (id, _, nodes) in m.elements() {
        out.extend([id as f64, nodes.len() as f64]);
        for i in 0..nodes.len() {
            for f in 0..m.num_fields() {
                out.extend(m.element_node_data(id, i, f)?.state());
            }
        }
    }
    for f in 0..m.num_fields() {
        let field = m.field(f)?;
        out.extend([
            field.num_nodes() as f64,
            field.num_field_coords_pos_level() as f64,
        ]);
        for (_, d) in field.iter() {
            out.push(flag(d.is_fixed()));
            out.extend(d.state().iter().chain(d.state_dt()).chain(d.load()));
        }
    }
    Some(())
}

/// The bookkeeping of ChFEModelThermal (kind 1), ChFEModelDeformation (2)
/// and ChFEModelThermoDeformation (3) with the default material of each
/// class. The input holds the node count N (at most
/// [MAX_NODES](crate::field::model::MAX_NODES)), then for each node its
/// reference x, y, z in m, temperature in K, heat load in W, position x, y,
/// z, speed x, y, z, force x, y, z and fixed flag (15 values); the element
/// count E (at most [MAX_ELEMENTS](crate::field::model::MAX_ELEMENTS)) and
/// each element as its node count (4 or 8) and node indices;
/// the count of removed element ids and the ids; then the automatic
/// gravity flag with its acceleration x, y, z and point count. The answer:
/// IsElementAdded of each element id; GetNumFields,
/// GetNumPerNodeCoordsPosLevel, GetNumPerNodeCoordsVelLevel, GetNumNodes
/// (each node once) and GetNumNodes as compiled (a shared node counted
/// once per element); the count of the elements of
/// CreateIteratorOnElements and for each its id, node count and the State
/// of get_data_per_node for each node and field; for each field of
/// GetField its node count, GetNumFieldCoordsPosLevel and for each node
/// IsFixed, State, StateDt and Load; the three getters of GetMaterial
/// (kind 1 conductivity, specific heat and density; 2 Young modulus,
/// Poisson ratio and density; 3 expansion coefficient, rest temperature and
/// density) and GetAutomaticGravity. Zero means rejected.
#[no_mangle]
pub extern "C" fn field_model_query(kind: u32) -> usize {
    use crate::field::fe_model::FieldModel;
    use crate::field::heat::{ThermalMaterial, ThermoelasticMaterial};
    use crate::field::model::DeformationModel;
    use crate::field::stress::{Elastic, StressMaterial};
    use crate::field::thermal_model::{ThermalModel, ThermoDeformationModel};
    let Some(values) = input(MAX_MODEL_INPUT) else {
        return 0;
    };
    if !values.iter().all(|v| v.is_finite()) {
        return 0;
    }
    let build = || -> Option<Vec<f64>> {
        let mut it = values.iter();
        let n = take_index(&mut it, crate::field::model::MAX_NODES)?;
        let mut nodes = Vec::with_capacity(n);
        for _ in 0..n {
            let reference = take_vec3(&mut it)?;
            let (t, heat) = (*it.next()?, *it.next()?);
            let (pos, vel, force) = (
                take_vec3(&mut it)?,
                take_vec3(&mut it)?,
                take_vec3(&mut it)?,
            );
            let fixed = take_index(&mut it, 1)? == 1;
            nodes.push((reference, t, heat, pos, vel, force, fixed));
        }
        let e = take_index(&mut it, crate::field::model::MAX_ELEMENTS)?;
        let mut elements = Vec::with_capacity(e);
        for _ in 0..e {
            let count = take_index(&mut it, 8)?;
            if count != 4 && count != 8 {
                return None;
            }
            elements.push(
                (0..count)
                    .map(|_| take_index(&mut it, n.max(1) - 1))
                    .collect::<Option<Vec<usize>>>()?,
            );
        }
        let r = take_index(&mut it, e)?;
        let removed = (0..r)
            .map(|_| take_index(&mut it, e.max(1) - 1))
            .collect::<Option<Vec<usize>>>()?;
        let gravity = (
            take_index(&mut it, 1)? == 1,
            take_vec3(&mut it)?,
            take_index(&mut it, usize::MAX)?,
        );
        if it.next().is_some() {
            return None;
        }
        let gravity = gravity.0.then_some((gravity.1, gravity.2));
        let stress = StressMaterial::StVenant(Elastic::new(1e7, 0.4, 1000.).ok()?);
        let mut out = Vec::new();
        macro_rules! elements {
            ($m:expr) => {
                for nodes in &elements {
                    if let Ok(four) = <[usize; 4]>::try_from(nodes.as_slice()) {
                        $m.add_tetrahedron(four).ok()?;
                    } else {
                        $m.add_hexahedron(<[usize; 8]>::try_from(nodes.as_slice()).ok()?)
                            .ok()?;
                    }
                }
                for &id in &removed {
                    if !$m.remove_element(id) {
                        return None;
                    }
                }
            };
        }
        match kind {
            1 => {
                let mut m = ThermalModel::new(ThermalMaterial::default());
                for &(reference, t, heat, _, _, _, fixed) in &nodes {
                    let k = m.add_node(reference, t).ok()?;
                    m.set_load(k, heat).ok()?;
                    m.set_fixed(k, fixed).ok()?;
                }
                elements!(m);
                if gravity.is_some() {
                    return None;
                }
                model_answers(&m, e, &mut out)?;
                let mat = m.material();
                out.extend([
                    mat.conductivity(0.),
                    mat.specific_heat(0.),
                    mat.density(),
                    0.,
                ]);
            }
            2 => {
                let mut m = DeformationModel::new(stress).ok()?;
                for &(reference, _, _, pos, vel, force, fixed) in &nodes {
                    let k = m.add_node(reference).ok()?;
                    m.set_state(k, pos, vel).ok()?;
                    m.set_load(k, force).ok()?;
                    m.set_fixed(k, fixed).ok()?;
                }
                elements!(m);
                m.set_automatic_gravity(gravity).ok()?;
                model_answers(&m, e, &mut out)?;
                let elastic = m.material().elastic()?;
                out.extend([
                    elastic.young_modulus(),
                    elastic.poisson_ratio(),
                    elastic.density(),
                ]);
                out.push(f64::from(u8::from(m.automatic_gravity().is_some())));
            }
            3 => {
                let material = ThermoelasticMaterial::new(stress, ThermalMaterial::default());
                let mut m = ThermoDeformationModel::new(&material).ok()?;
                for &(reference, t, heat, pos, vel, force, fixed) in &nodes {
                    let k = m.add_node(reference, t).ok()?;
                    m.set_state(k, pos, vel).ok()?;
                    m.set_load(k, force).ok()?;
                    m.set_heat_load(k, heat).ok()?;
                    m.set_fixed(k, fixed).ok()?;
                    m.set_temperature_fixed(k, fixed).ok()?;
                }
                elements!(m);
                m.set_automatic_gravity(gravity).ok()?;
                model_answers(&m, e, &mut out)?;
                let mat = m.material();
                out.extend([mat.expansion(), mat.rest_temperature(), mat.density()]);
                out.push(f64::from(u8::from(m.automatic_gravity().is_some())));
            }
            _ => return None,
        }
        Some(out)
    };
    build().map_or(0, publish)
}

/// ChLinkFieldFrame (field::frame_link) on node 0 of a displacement field.
/// The input holds 54 values: the node position and the body position and
/// rotation (w, x, y, z) at Initialize (10), a flag and an attachment
/// position in absolute coordinates (4; flag 0 attaches at the node), the
/// node position and the body pose after a move (10), the multipliers L (3),
/// the factor c and the clamp of IntLoadConstraint_C (2), the right-hand
/// sides given to IntToDescriptor (3), the factor of ConstraintsBiLoad_C and
/// of ConstraintsFetch_react (2), then the attachment position in body and
/// in absolute coordinates (6) and the attachment reference in body and in
/// absolute coordinates as position and rotation (14), applied in turn. The
/// answer: GetNumAffectedCoords and GetNumConstraintsBilateral (2);
/// GetAttachPosition and GetAttachReference
/// rotation after Initialize (7); after the move GetConstraintViolation (3),
/// GetFrameNodeAbs and GetFrame2Abs as position and rotation (14), c Cqᵀ L
/// on the node and the body (9), c C without and with clamping (6), after
/// IntStateScatterReactions(L) GetReactionOnNode and GetReactionOnBody
/// (6), the right-hand sides after IntToDescriptor (3), IntFromDescriptor
/// (3), the right-hand sides after ConstraintsBiReset, ConstraintsBiLoad_C
/// and ConstraintsBiLoad_Ct (9), GetReactionOnNode after
/// ConstraintsFetch_react (3), and GetAttachPosition, GetAttachPosition,
/// GetAttachReference and GetAttachReference after each setter (20); then
/// for the clone of the link after Update(`time`) and ArchiveOut into a new
/// link on the same node read by ArchiveIn: GetConstrainedBodyFrame (the
/// index `body`), GetChTime, the archive (10), and GetAttachReference (7) and
/// GetReactionOnNode (3) of the restored link. Zero means rejected.
#[no_mangle]
pub extern "C" fn field_frame_link_query(body_index: usize, time: f64) -> usize {
    use crate::field::frame_link::FieldFrameLink;
    use crate::math::{Coordsys, Frame, Quat};
    let Some(v) = input(54).filter(|v| v.len() == 54 && v.iter().all(|x| x.is_finite())) else {
        return 0;
    };
    let p = |i: usize| Vec3::new(v[i], v[i + 1], v[i + 2]);
    let q = |i: usize| Quat::new(v[i], v[i + 1], v[i + 2], v[i + 3]);
    let run = || -> Option<Vec<f64>> {
        let mut f = NodeField::new(FieldKind::Displacement3D)?;
        f.add_field_node(0, &FieldNode::new(p(0))).ok()?;
        let body0 = Frame::new(p(3), q(6));
        let at = (v[10] == 1.).then(|| p(11));
        let mut l = FieldFrameLink::new(&f, 0, body0, at)
            .ok()?
            .with_body(body_index);
        let mut out = Vec::with_capacity(107);
        out.extend([
            FieldFrameLink::NUM_AFFECTED_COORDS as f64,
            FieldFrameLink::NUM_CONSTRAINTS_BILATERAL as f64,
        ]);
        let put3 = |out: &mut Vec<f64>, x: Vec3| out.extend([x.x, x.y, x.z]);
        let put4 = |out: &mut Vec<f64>, r: Quat| out.extend([r.w, r.x, r.y, r.z]);
        put3(&mut out, l.attach_position());
        put4(&mut out, l.attach_reference().rotation);
        f.node_data_mut(0)?.set_pos(p(14)).ok()?;
        let body = Frame::new(p(17), q(20));
        out.extend(l.constraint_violation(&f, body).ok()?);
        let node_abs = l.frame_node_abs(body).ok()?;
        put3(&mut out, node_abs.position);
        put4(&mut out, node_abs.rotation);
        put3(&mut out, l.frame2_abs().position);
        put4(&mut out, l.frame2_abs().rotation);
        l.load_constraint_jacobians(&f, body).ok()?;
        let lam = [v[24], v[25], v[26]];
        let mut r = [0.; 9];
        l.load_residual_cql(0, 3, 0, &mut r, &lam, v[27]).ok()?;
        out.extend(r);
        for clamp in [false, true] {
            let mut qc = [0.; 3];
            l.load_constraint_c(&f, body, 0, &mut qc, v[27], clamp, v[28])
                .ok()?;
            out.extend(qc);
        }
        l.state_scatter_reactions(0, &lam).ok()?;
        put3(&mut out, l.reaction_on_node());
        put3(&mut out, l.reaction_on_body());
        l.to_descriptor(0, &lam, &v[29..32]).ok()?;
        out.extend(l.right_hand_sides());
        let mut back = [0.; 3];
        l.from_descriptor(0, &mut back).ok()?;
        out.extend(back);
        l.bi_reset();
        out.extend(l.right_hand_sides());
        l.bi_load_c(&f, body, v[32]).ok()?;
        out.extend(l.right_hand_sides());
        l.bi_load_ct(v[32]);
        out.extend(l.right_hand_sides());
        l.fetch_react(v[33]);
        put3(&mut out, l.reaction_on_node());
        l.set_attach_position_in_body_coords(p(34)).ok()?;
        put3(&mut out, l.attach_position());
        l.set_attach_position_in_absolute_coords(body, Vec3::new(v[37], v[38], v[39]))
            .ok()?;
        put3(&mut out, l.attach_position());
        l.set_attach_reference_in_body_coords(Coordsys::new(p(40), q(43)))
            .ok()?;
        put3(&mut out, l.attach_reference().position);
        put4(&mut out, l.attach_reference().rotation);
        l.set_attach_reference_in_absolute_coords(body, Coordsys::new(p(47), q(50)))
            .ok()?;
        put3(&mut out, l.attach_reference().position);
        put4(&mut out, l.attach_reference().rotation);
        let mut copy = l.clone();
        copy.update(time).ok()?;
        out.extend([copy.constrained_body() as f64, copy.time()]);
        let saved = copy.archive_out();
        out.extend(saved);
        let mut restored = FieldFrameLink::new(&f, 0, body, None).ok()?;
        restored.archive_in(&saved).ok()?;
        put3(&mut out, restored.attach_reference().position);
        put4(&mut out, restored.attach_reference().rotation);
        put3(&mut out, restored.reaction_on_node());
        Some(out)
    };
    run().map_or(0, publish)
}

/// ChLinkField (`pair` false) or ChLinkFieldField (field::scalar_link) on
/// node 0, and node 1 for a pair, of one-state fields. The input holds 16
/// values: per field its kind (0 ChFieldScalar, 1 ChFieldTemperature, 2
/// ChFieldElectricPotential) and the State and StateDt of its node (6; the
/// second field is ignored without `pair`), the offset and its rate, the time of
/// Update, c and c_vel, the clamp of IntLoadConstraint_C (−1 for none), the
/// factors of ConstraintsBiLoad_C and ConstraintsBiLoad_Ct, the multiplier
/// of IntStateScatterReactions and the reaction that ArchiveIn replaces in
/// another link. The answer: GetChTime, GetConstraintViolation, the
/// loads of IntLoadConstraint_C and IntLoadConstraint_Ct, the right-hand
/// side after ConstraintsBiReset, ConstraintsBiLoad_C and
/// ConstraintsBiLoad_Ct, GetFrame1Abs and GetFrame2Abs as position and
/// rotation (14), the archive (3) and the reaction of a link with the given
/// reaction after ArchiveIn. Zero means rejected.
#[no_mangle]
pub extern "C" fn field_scalar_link_query(pair: bool, compiled_quirks: bool) -> usize {
    use crate::field::scalar_link::ScalarFieldLink;
    use crate::field::thermal_model::TemperatureLink;
    let Some(v) = input(16).filter(|v| v.len() == 16 && v.iter().all(|x| x.is_finite())) else {
        return 0;
    };
    let run = || -> Option<Vec<f64>> {
        let field = |node: usize| -> Option<NodeField> {
            let at = 3 * node;
            let mut f = NodeField::new(match v[at] {
                0. => FieldKind::Scalar,
                1. => FieldKind::Temperature,
                2. => FieldKind::ElectricPotential,
                _ => return None,
            })?;
            f.add_node(node).ok()?;
            let data = f.node_data_mut(node)?;
            data.set_state(&[v[at + 1]]).ok()?;
            data.set_state_dt(&[v[at + 2]]).ok()?;
            Some(f)
        };
        let (offset, rate) = (v[6], v[7]);
        let (first, link) = (
            field(0)?,
            TemperatureLink::Node {
                node: 0,
                offset,
                rate,
            },
        );
        let (second, link) = if pair {
            (
                field(1)?,
                TemperatureLink::Pair {
                    a: 0,
                    b: 1,
                    offset,
                    rate,
                },
            )
        } else {
            (first.clone(), link)
        };
        let fields = [&first, &second];
        let mut l = ScalarFieldLink::new(link, fields).ok()?;
        l.update(v[8]).ok()?;
        let mut out = vec![
            l.time(),
            l.constraint_violation(fields, compiled_quirks).ok()?,
        ];
        let (mut load, mut rate_load) = ([0.], [0.]);
        let clamp = (v[11] != -1.).then_some(v[11]);
        l.load_constraint_c(fields, 0, &mut load, v[9], v[10], clamp, compiled_quirks)
            .ok()?;
        l.load_constraint_ct(fields, 0, &mut rate_load, v[9], v[10])
            .ok()?;
        out.extend([load[0], rate_load[0]]);
        l.bi_reset();
        out.push(l.right_hand_side());
        l.bi_load_c(fields, v[12], compiled_quirks).ok()?;
        out.push(l.right_hand_side());
        l.bi_load_ct(v[13]);
        out.push(l.right_hand_side());
        for f in [l.frame1_abs(), l.frame2_abs()] {
            let (p, q) = (f.position, f.rotation);
            out.extend([p.x, p.y, p.z, q.w, q.x, q.y, q.z]);
        }
        l.set_reaction(v[14]).ok()?;
        out.extend(l.archive_out());
        let mut other = ScalarFieldLink::new(link, fields).ok()?;
        other.set_reaction(v[15]).ok()?;
        other.archive_in(&l.archive_out()).ok()?;
        out.push(other.reaction());
        out.iter().all(|x| x.is_finite()).then_some(out)
    };
    run().map_or(0, publish)
}

/// The material-point extractors of ChFEModelThermal (kind 1),
/// ChFEModelDeformation (2) and ChFEModelThermoDeformation (3) with the
/// default material of each class. The input holds the node count N, then
/// for each node its reference x, y, z, position x, y, z (m) and
/// temperature (K); the element count and each element as its node count
/// (4 or 8) and node indices; then the expansion coefficient (1/K) and rest
/// temperature (K) of the thermo-deformation material. The answer: the
/// element count, then element by element the point count, then for each point the seven tensors of
/// [PointTensor](crate::field::deformation::PointTensor) (kinds 2 and 3, 63
/// values, NaN where an extractor returns nothing) and the heat flux (kinds
/// 1 and 3, 3 values). `compiled_quirks` gives the empty stress extractors
/// of the compiled thermo-deformation model. Zero means rejected.
#[no_mangle]
pub extern "C" fn field_extractor_query(kind: u32, compiled_quirks: bool) -> usize {
    use crate::field::deformation::{PointTensor, PointTensors};
    use crate::field::heat::{ThermalMaterial, ThermoelasticMaterial};
    use crate::field::model::DeformationModel;
    use crate::field::stress::{Elastic, StressMaterial};
    use crate::field::thermal_model::{ThermalModel, ThermoDeformationModel};
    let Some(values) = input(MAX_MODEL_INPUT) else {
        return 0;
    };
    if !values.iter().all(|v| v.is_finite()) {
        return 0;
    }
    let run = || -> Option<Vec<f64>> {
        let mut it = values.iter();
        let n = take_index(&mut it, crate::field::model::MAX_NODES)?;
        let mut nodes = Vec::with_capacity(n);
        for _ in 0..n {
            nodes.push((take_vec3(&mut it)?, take_vec3(&mut it)?, *it.next()?));
        }
        let e = take_index(&mut it, crate::field::model::MAX_ELEMENTS)?;
        let mut elements = Vec::with_capacity(e);
        for _ in 0..e {
            let count = take_index(&mut it, 8)?;
            if count != 4 && count != 8 {
                return None;
            }
            elements.push(
                (0..count)
                    .map(|_| take_index(&mut it, n.max(1) - 1))
                    .collect::<Option<Vec<usize>>>()?,
            );
        }
        let (expansion, rest) = (*it.next()?, *it.next()?);
        if it.next().is_some() {
            return None;
        }
        let stress = StressMaterial::StVenant(Elastic::new(1e7, 0.4, 1000.).ok()?);
        let tensors = |out: &mut Vec<f64>, t: &PointTensors, thermo: bool| {
            for x in PointTensor::ALL {
                match x.extract(t, thermo, compiled_quirks) {
                    Some(m) => out.extend(m.iter().flatten()),
                    None => out.extend([f64::NAN; 9]),
                }
            }
        };
        macro_rules! elements {
            ($m:expr) => {
                for nodes in &elements {
                    if let Ok(four) = <[usize; 4]>::try_from(nodes.as_slice()) {
                        $m.add_tetrahedron(four).ok()?;
                    } else {
                        $m.add_hexahedron(<[usize; 8]>::try_from(nodes.as_slice()).ok()?)
                            .ok()?;
                    }
                }
            };
        }
        // The element count first, so that an empty model answers.
        let mut out = vec![e as f64];
        match kind {
            1 => {
                let mut m = ThermalModel::new(ThermalMaterial::default());
                for &(reference, _, t) in &nodes {
                    m.add_node(reference, t).ok()?;
                }
                elements!(m);
                for id in 0..e {
                    let q = m.heat_flux_points(id)?.ok()?;
                    out.push(q.len() as f64);
                    q.iter().for_each(|q| out.extend([q.x, q.y, q.z]));
                }
            }
            2 => {
                let mut m = DeformationModel::new(stress).ok()?;
                for (k, &(reference, pos, _)) in nodes.iter().enumerate() {
                    m.add_node(reference).ok()?;
                    m.set_state(k, pos, Vec3::ZERO).ok()?;
                }
                elements!(m);
                for id in 0..e {
                    let p = m.point_tensors(id)?.ok()?;
                    out.push(p.len() as f64);
                    p.iter().for_each(|t| tensors(&mut out, t, false));
                }
            }
            3 => {
                let mut material = ThermoelasticMaterial::new(stress, ThermalMaterial::default());
                material.set_expansion(expansion).ok()?;
                material.set_rest_temperature(rest).ok()?;
                let mut m = ThermoDeformationModel::new(&material).ok()?;
                for (k, &(reference, pos, t)) in nodes.iter().enumerate() {
                    m.add_node(reference, t).ok()?;
                    m.set_state(k, pos, Vec3::ZERO).ok()?;
                }
                elements!(m);
                for id in 0..e {
                    let p = m.point_tensors(id)?.ok()?;
                    let q = m.heat_flux_points(id)?.ok()?;
                    out.push(p.len() as f64);
                    for (t, q) in p.iter().zip(&q) {
                        tensors(&mut out, t, true);
                        out.extend([q.x, q.y, q.z]);
                    }
                }
            }
            _ => return None,
        }
        Some(out)
    };
    run().map_or(0, publish)
}

/// ChVisualDataExtractorQuaternion (field::visual) on data that hold a
/// quaternion. The input: the count of data (at most 64) and for each its
/// size n (1 to 16) and the n states of a `ChFieldDataGeneric<n>`, as the
/// data of a node or of a material point in the order of the walk. The
/// answer (7 values): the found flag, the quaternion of the first datum of
/// four states, with `compiled_quirks` of the last (0 where there is none),
/// then IsDataAtNode and
/// IsDataAtMaterialpoint of an extractor at a material point (`at_point`)
/// or at a node. Zero means rejected.
#[no_mangle]
pub extern "C" fn field_quaternion_query(at_point: bool, compiled_quirks: bool) -> usize {
    use crate::field::visual::{DataLocation, VisualExtractor, VisualSource, VisualValue};
    let run = || -> Option<[f64; 7]> {
        let values = input(1 + 64 * 17)?;
        let mut it = values.iter();
        let mut data = Vec::new();
        for _ in 0..take_index(&mut it, 64)? {
            let n = take_index(&mut it, 16)?;
            let mut d = FieldData::new(FieldKind::Generic(n))?;
            let (state, rest) = it.as_slice().split_at_checked(n)?;
            d.set_state(state).ok()?;
            it = rest.iter();
            data.push(d);
        }
        if it.next().is_some() {
            return None;
        }
        let location = if at_point {
            DataLocation::MaterialPoint
        } else {
            DataLocation::Node
        };
        let e = VisualExtractor::Quaternion(location);
        let flags = [e.is_data_at_node(false), e.is_data_at_materialpoint()];
        let [node, point] = flags.map(|f| f64::from(u8::from(f)));
        Some(
            match e.extract(VisualSource::States(&data), compiled_quirks) {
                Some(VisualValue::Quaternion(q)) => [1., q.w, q.x, q.y, q.z, node, point],
                _ => [0., 0., 0., 0., 0., node, point],
            },
        )
    };
    run().map_or(0, publish)
}

/// Ch3DArrayOfItems (rank 3) and Ch2DArrayOfItems (rank 2) of f64 items
/// (field::builder::Array3 and Array2). The input holds the dimensions
/// (rank values), the items set by at() in row-major order (their product),
/// the dimensions of a Resize (rank values), then the count of at() queries
/// and their indices (rank values each). The answer: the list after the
/// items are set, its length first; the list after the resize, its length
/// first; the item of each query (NaN out of range). Arrays above 2^20
/// items and more than [MAX_ARRAY_QUERIES] queries are refused. Zero means
/// rejected.
#[no_mangle]
pub extern "C" fn field_array_query(rank: u32) -> usize {
    use crate::field::builder::{Array2, Array3, MAX_ARRAY_ITEMS};
    let Some(v) = input(MAX_ARRAY_ITEMS + 3 * MAX_ARRAY_QUERIES + 7) else {
        return 0;
    };
    let run = || -> Option<Vec<f64>> {
        let r = match rank {
            2 | 3 => rank as usize,
            _ => return None,
        };
        let mut it = v.iter();
        let mut dims = [1usize; 3];
        for d in &mut dims[..r] {
            *d = take_index(&mut it, MAX_ARRAY_ITEMS)?;
        }
        let size = dims[..r]
            .iter()
            .try_fold(1usize, |a, &d| a.checked_mul(d))?;
        if size > MAX_ARRAY_ITEMS {
            return None;
        }
        // The items fill the array in flat order, straight from the input.
        let mut a3 = (r == 3).then(|| Array3::<f64>::new(dims[0], dims[1], dims[2]));
        let mut a2 = (r == 2).then(|| Array2::<f64>::new(dims[0], dims[1]));
        for i in 0..dims[0] {
            for j in 0..dims[1] {
                for l in 0..dims[2] {
                    let x = *it.next()?;
                    match (&mut a3, &mut a2) {
                        (Some(a), _) => *a.as_mut()?.at(i, j, l)? = x,
                        (_, Some(a)) => *a.as_mut()?.at(i, j)? = x,
                        _ => return None,
                    }
                }
            }
        }
        let mut new = [1usize; 3];
        for d in &mut new[..r] {
            *d = take_index(&mut it, MAX_ARRAY_ITEMS)?;
        }
        let new_size = new[..r].iter().try_fold(1usize, |a, &d| a.checked_mul(d))?;
        if new_size > MAX_ARRAY_ITEMS {
            return None;
        }
        let q = take_index(&mut it, MAX_ARRAY_QUERIES)?;
        let queries = (0..q * r)
            .map(|_| take_index(&mut it, usize::MAX >> 12))
            .collect::<Option<Vec<usize>>>()?;
        if it.next().is_some() {
            return None;
        }
        let mut out = Vec::with_capacity(2 + size + new_size + q);
        let list = |out: &mut Vec<f64>, l: &[f64]| {
            out.push(l.len() as f64);
            out.extend_from_slice(l);
        };
        if let Some(Some(mut a)) = a3 {
            list(&mut out, a.list());
            a.resize(new[0], new[1], new[2])?;
            list(&mut out, a.list());
            out.extend(
                queries
                    .as_chunks::<3>()
                    .0
                    .iter()
                    .map(|ix| a.at(ix[0], ix[1], ix[2]).map_or(f64::NAN, |x| *x)),
            );
        } else if let Some(Some(mut a)) = a2 {
            list(&mut out, a.list());
            a.resize(new[0], new[1])?;
            list(&mut out, a.list());
            out.extend(
                queries
                    .as_chunks::<2>()
                    .0
                    .iter()
                    .map(|ix| a.at(ix[0], ix[1]).map_or(f64::NAN, |x| *x)),
            );
        }
        Some(out)
    };
    match run() {
        // Moved into the output buffer, not copied, to keep one copy.
        Some(out) => DATA.with_borrow_mut(|data| {
            *data = out;
            data.len()
        }),
        None => 0,
    }
}

/// The triangle mesh of ChVisualModelMesh::Update (field::drawer) on a
/// ChFEModelDeformation. The input holds the node count N (at most
/// [MAX_NODES](crate::field::model::MAX_NODES)), then for each node its
/// reference x, y, z, position x, y, z and speed x, y, z (9 values, m and
/// m/s); the element count E (at most
/// [MAX_ELEMENTS](crate::field::model::MAX_ELEMENTS)) and each element as
/// its node count (4 or 8) and node indices; then four settings: 1 for
/// AddPositionExtractor(ExtractPos()), the shrink factor of
/// SetShrinkElements (0 for none), 1 for the scalar property
/// ExtractPos().Length() and 1 for the vector property ExtractPosDt(). The
/// answer: the vertex, triangle and normal counts; the vertex index triples;
/// the normal index triples; the vertices; the normals; the scalar property
/// per vertex and the vector property per vertex when asked. The elements
/// are drawn in input order. Zero means rejected.
#[no_mangle]
pub extern "C" fn field_drawer_query() -> usize {
    use crate::field::drawer::MeshModel;
    use crate::field::model::DeformationModel;
    use crate::field::stress::{Elastic, StressMaterial};
    use crate::field::visual::{NodeQuantity, VisualExtractor};
    let Some(values) = input(MAX_MODEL_INPUT) else {
        return 0;
    };
    if !values.iter().all(|v| v.is_finite()) {
        return 0;
    }
    let build = || -> Option<Vec<f64>> {
        let mut it = values.iter();
        let n = take_index(&mut it, crate::field::model::MAX_NODES)?;
        let stress = StressMaterial::StVenant(Elastic::new(1e7, 0.4, 1000.).ok()?);
        let mut m = DeformationModel::new(stress).ok()?;
        for _ in 0..n {
            let (reference, pos, vel) = (
                take_vec3(&mut it)?,
                take_vec3(&mut it)?,
                take_vec3(&mut it)?,
            );
            let k = m.add_node(reference).ok()?;
            m.set_state(k, pos, vel).ok()?;
        }
        let e = take_index(&mut it, crate::field::model::MAX_ELEMENTS)?;
        for _ in 0..e {
            let count = take_index(&mut it, 8)?;
            let nodes = (0..count)
                .map(|_| take_index(&mut it, n.max(1) - 1))
                .collect::<Option<Vec<usize>>>()?;
            match count {
                4 => m
                    .add_tetrahedron(<[usize; 4]>::try_from(nodes.as_slice()).ok()?)
                    .ok()?,
                8 => m
                    .add_hexahedron(<[usize; 8]>::try_from(nodes.as_slice()).ok()?)
                    .ok()?,
                _ => return None,
            };
        }
        let position = take_index(&mut it, 1)? == 1;
        let shrink = *it.next()?;
        let (scalar, vector) = (take_index(&mut it, 1)? == 1, take_index(&mut it, 1)? == 1);
        if it.next().is_some() {
            return None;
        }
        let mut mesh = MeshModel::new();
        let pos = VisualExtractor::Node(NodeQuantity::Pos);
        if position {
            mesh.add_position_extractor(pos.clone())?;
        }
        mesh.set_shrink_elements(shrink != 0., shrink)?;
        if scalar {
            mesh.add_scalar_property(pos.length()?, 0., 1., "Scalar")?;
        }
        if vector {
            mesh.add_vector_property(VisualExtractor::Node(NodeQuantity::PosDt), 0., 1., "Vect")?;
        }
        let d = mesh.update(&m)?;
        let mesh = &d.mesh;
        let mut out = vec![
            mesh.vertices.len() as f64,
            mesh.vertex_indices.len() as f64,
            mesh.normals.len() as f64,
        ];
        out.extend(mesh.vertex_indices.iter().flatten().map(|&i| i as f64));
        out.extend(mesh.normal_indices.iter().flatten().map(|&i| i as f64));
        out.extend(
            mesh.vertices
                .iter()
                .chain(&mesh.normals)
                .flat_map(|p| [p.x, p.y, p.z]),
        );
        for s in &d.scalars {
            out.extend(s);
        }
        for v in &d.vectors {
            out.extend(v.iter().flat_map(|p| [p.x, p.y, p.z]));
        }
        Some(out)
    };
    build().map_or(0, publish)
}

/// The extractors of ChVisualDataExtractor (field::visual). The input: the
/// data type of a node (0 ChFieldDataPos3D, 1 ChFieldDataTemperature, 2
/// ChFieldDataElectricPotential, 3 ChFieldDataScalar), its values
/// (position, velocity, acceleration for 0; the one state otherwise), then
/// the nine entries of a tensor, row by row. The answer (47 values): for
/// ExtractPos, ExtractPosDt, ExtractPosDt2, ExtractTemperature and
/// ExtractElectricPotential the found flag and three values (a scalar then
/// 0, 0), X, Y, Z and Length of the three vector extractors (NaN where
/// nothing is found), the seven TensorScalar values of the tensor as the
/// deformation gradient of a material point (NaN where None), then
/// IsDataAtNode and IsDataAtMaterialpoint of ExtractPos, its X(), the
/// tensor and its VonMises(). Zero means rejected.
#[no_mangle]
pub extern "C" fn field_visual_query(compiled_quirks: u32) -> usize {
    use crate::field::deformation::{PointTensor, PointTensors};
    use crate::field::node_field::{FieldData, FieldKind};
    use crate::field::stress::Voigt;
    use crate::field::visual::{
        NodeQuantity, TensorScalar, VisualExtractor, VisualSource, VisualValue,
    };
    let Some(v) = input(19) else {
        return 0;
    };
    let quirks = compiled_quirks != 0;
    let run = || -> Option<Vec<f64>> {
        let (&kind, rest) = v.split_first()?;
        let width = if kind == 0. { 9 } else { 1 };
        if rest.len() != width + 9 {
            return None;
        }
        let (values, tensor) = rest.split_at(width);
        let mut data = FieldData::new(match kind as u32 {
            _ if kind.fract() != 0. => return None,
            0 => FieldKind::Displacement3D,
            1 => FieldKind::Temperature,
            2 => FieldKind::ElectricPotential,
            3 => FieldKind::Scalar,
            _ => return None,
        })?;
        let vec3 = |k: usize| Vec3::new(values[k], values[k + 1], values[k + 2]);
        match kind as u32 {
            0 => {
                data.set_pos(vec3(0)).ok()?;
                data.set_pos_dt(vec3(3)).ok()?;
                data.set_pos_dt2(vec3(6)).ok()?;
            }
            1 | 2 => data.set_state_dt(values).ok()?,
            _ => data.set_state(values).ok()?,
        }
        let src = VisualSource::Node(&data);
        let mut out = Vec::with_capacity(47);
        for q in NodeQuantity::ALL {
            match q.extract(&data) {
                Some(VisualValue::Vector(p)) => out.extend([1., p.x, p.y, p.z]),
                Some(VisualValue::Scalar(s)) => out.extend([1., s, 0., 0.]),
                _ => out.extend([0.; 4]),
            }
        }
        for q in [NodeQuantity::Pos, NodeQuantity::PosDt, NodeQuantity::PosDt2] {
            let e = VisualExtractor::Node(q);
            for w in [e.x(), e.y(), e.z(), e.length()] {
                out.push(match w?.extract(src, quirks) {
                    Some(VisualValue::Scalar(s)) => s,
                    _ => f64::NAN,
                });
            }
        }
        let a: [[f64; 3]; 3] = std::array::from_fn(|i| std::array::from_fn(|j| tensor[3 * i + j]));
        let t = PointTensors {
            f: a,
            f_m: a,
            s: Voigt::default(),
        };
        let f = VisualExtractor::Point(PointTensor::DeformationGradientF);
        for w in TensorScalar::ALL {
            out.push(
                match VisualExtractor::tensor_to_scalar(f.clone(), w)?
                    .extract(VisualSource::Point(&t, false), quirks)
                {
                    Some(VisualValue::Scalar(s)) => s,
                    _ => f64::NAN,
                },
            );
        }
        let p = VisualExtractor::Node(NodeQuantity::Pos);
        for e in [p.clone(), p.x()?, f.clone(), f.von_mises()?] {
            out.extend([
                e.is_data_at_node(quirks) as u8 as f64,
                e.is_data_at_materialpoint() as u8 as f64,
            ]);
        }
        Some(out)
    };
    run().map_or(0, publish)
}
