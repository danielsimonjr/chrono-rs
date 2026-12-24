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

fn publish(values: impl IntoIterator<Item = f64>) -> usize {
    DATA.with_borrow_mut(|data| {
        data.clear();
        data.extend(values);
        data.len()
    })
}

fn input(limit: usize) -> Option<Vec<f64>> {
    INPUT.with_borrow(|bytes| {
        let (chunks, rest) = bytes.as_chunks::<8>();
        (rest.is_empty() && chunks.len() <= limit)
            .then(|| chunks.iter().map(|c| f64::from_le_bytes(*c)).collect())
    })
}

fn with<R>(handle: u32, f: impl FnOnce(&mut NodeField) -> Option<R>) -> Option<R> {
    FIELDS.with_borrow_mut(|all| all.get_mut(handle as usize).and_then(f))
}

fn kind(code: u32, n: u32) -> Option<FieldKind> {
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
/// 6 ChField<ChFieldDataGeneric<n>>. Returns the handle, or `u32::MAX`.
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
