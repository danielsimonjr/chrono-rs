//! FEA node objects of `src/chrono/fea` (crate::fea::elements::FeaNode) behind
//! handles. `fea_node_create` takes the constructor vectors from the numbers
//! of `mesh_values`; `fea_node_op` takes the arguments of one operation there
//! and leaves its outputs in `output_buffer`, returning their count (0 for a
//! rejected call, which changes nothing). Vectors are passed as a length
//! followed by the entries.
use super::geometry::{index, Input, INPUT};
use crate::fea::elements::{ElementClass, ElementNodes, FeaFrameNode, FeaNode, NodeKind, NodeRef};
use crate::math::{Frame, Quat, Vec3};
use std::cell::RefCell;

/// The most nodes of one instance.
pub const MAX_NODES: usize = 4096;
/// The longest vector of one operation.
pub const MAX_VECTOR: usize = 4096;

thread_local! {
    static NODES: RefCell<Vec<FeaNode>> = const { RefCell::new(Vec::new()) };
}

const KINDS: [NodeKind; 6] = [
    NodeKind::Xyz,
    NodeKind::XyzD,
    NodeKind::XyzDD,
    NodeKind::XyzDDD,
    NodeKind::XyzP,
    NodeKind::Curv,
];

/// Create a node of kind 0 to 5 (xyz, D, DD, DDD, P, curv) from 3 numbers per block (the position for the field
/// node). Returns the handle or -1.
#[no_mangle]
pub extern "C" fn fea_node_create(kind: u32) -> i32 {
    let input = Input::take();
    let Some(&kind) = KINDS.get(kind as usize) else {
        return -1;
    };
    let v = |i: usize| Vec3::new(input[3 * i], input[3 * i + 1], input[3 * i + 2]);
    let blocks = match kind {
        NodeKind::Xyz | NodeKind::XyzP => 1,
        NodeKind::XyzD => 2,
        NodeKind::XyzDD | NodeKind::Curv => 3,
        NodeKind::XyzDDD => 4,
    };
    if input.len() != 3 * blocks {
        return -1;
    }
    let node = match kind {
        NodeKind::Xyz => FeaNode::xyz(v(0)),
        NodeKind::XyzD => FeaNode::xyz_d(v(0), v(1)),
        NodeKind::XyzDD => FeaNode::xyz_dd(v(0), v(1), v(2)),
        NodeKind::XyzDDD => FeaNode::xyz_ddd(v(0), v(1), v(2), v(3)),
        NodeKind::XyzP => FeaNode::xyz_p(v(0)),
        NodeKind::Curv => FeaNode::curv(v(0), v(1), v(2)),
    };
    let Some(node) = node else {
        return -1;
    };
    NODES.with_borrow_mut(|nodes| {
        if nodes.len() >= MAX_NODES {
            return -1;
        }
        nodes.push(node);
        (nodes.len() - 1) as i32
    })
}

/// Remove every node; the handles start again from zero.
#[no_mangle]
pub extern "C" fn fea_node_clear() {
    NODES.with_borrow_mut(Vec::clear);
}

// Arguments of one operation, read in order.
struct Args<'a>(&'a [f64]);

impl Args<'_> {
    fn num(&mut self) -> Option<f64> {
        let (&x, rest) = self.0.split_first()?;
        self.0 = rest;
        x.is_finite().then_some(x)
    }
    fn idx(&mut self) -> Option<usize> {
        index(self.num()?)
    }
    fn flag(&mut self) -> Option<bool> {
        Some(self.num()? != 0.)
    }
    fn v3(&mut self) -> Option<Vec3> {
        Some(Vec3::new(self.num()?, self.num()?, self.num()?))
    }
    fn vec(&mut self) -> Option<Vec<f64>> {
        let n = self.idx()?;
        (n <= MAX_VECTOR).then_some(())?;
        let (v, rest) = self.0.split_at_checked(n)?;
        self.0 = rest;
        Some(v.to_vec())
    }
    fn done(&self) -> Option<()> {
        self.0.is_empty().then_some(())
    }
}

fn b(x: bool) -> f64 {
    f64::from(u8::from(x))
}

fn xyz(v: Vec3) -> Vec<f64> {
    vec![v.x, v.y, v.z]
}

/// The state of a node in the order of src/tests/rust/fea-nodes.sh: for each block the value, rate, acceleration,
/// proxy state, proxy force, proxy lock and mass, then the reference position, force, fixed flag and active count.
fn dump(n: &FeaNode) -> Vec<f64> {
    let mut o = Vec::new();
    let proxy = |o: &mut Vec<f64>, k: usize| {
        if let Some(v) = n.variables(k) {
            o.extend(v.state());
            o.extend(v.force());
            o.push(b(v.is_disabled()));
        }
    };
    match n.kind() {
        NodeKind::XyzP => {
            o.extend([
                n.field_value(),
                n.field_rate(),
                n.load(),
                n.mass().unwrap_or(0.),
            ]);
            proxy(&mut o, 0);
            o.extend(xyz(n.x0()));
            o.push(b(n.is_fixed()));
        }
        NodeKind::Curv => {
            for k in 0..3 {
                o.extend(xyz(n.value(k).unwrap_or_default()));
            }
            for k in 0..3 {
                o.extend(xyz(n.rate(k).unwrap_or_default()));
            }
            for k in 0..3 {
                o.extend(xyz(n.acceleration(k).unwrap_or_default()));
            }
            proxy(&mut o, 0);
            for k in 0..3 {
                o.extend(n.block_mass(k).unwrap_or_default());
            }
            o.push(b(n.is_fixed()));
        }
        _ => {
            for k in 0..n.num_blocks() {
                o.extend(xyz(n.value(k).unwrap_or_default()));
                o.extend(xyz(n.rate(k).unwrap_or_default()));
                o.extend(xyz(n.acceleration(k).unwrap_or_default()));
                proxy(&mut o, k);
                if k == 0 {
                    o.push(n.mass().unwrap_or(0.));
                } else {
                    o.extend(n.block_mass(k).unwrap_or_default());
                }
            }
            o.extend(xyz(n.x0()));
            o.extend(xyz(n.force()));
            o.push(b(n.is_fixed()));
            o.push(n.num_coords_pos_level_active() as f64);
        }
    }
    o
}

fn counts(n: &FeaNode) -> Vec<f64> {
    vec![
        n.num_coords_pos_level() as f64,
        n.num_coords_vel_level() as f64,
        n.num_coords_pos_level_active() as f64,
        n.num_coords_vel_level_active() as f64,
        n.loadable_num_coords_pos_level() as f64,
        n.loadable_num_coords_vel_level() as f64,
        n.num_field_coords() as f64,
        n.num_sub_blocks() as f64,
        f64::from(n.sub_block_offset(0)),
        n.sub_block_size(0) as f64,
        b(n.is_sub_block_active(0)),
        n.density(),
        b(n.is_fixed()),
        b(n.is_all_coords_active()),
    ]
}

fn apply(n: &mut FeaNode, op: u32, a: &mut Args) -> Option<Vec<f64>> {
    let one = Some(vec![1.]);
    let out = match op {
        0 => Some(dump(n)),
        1 => {
            let (ox, mut x, ov, mut v) = (a.idx()?, a.vec()?, a.idx()?, a.vec()?);
            a.done()?;
            n.node_int_state_gather(ox, &mut x, ov, &mut v)?;
            Some([x, v].concat())
        }
        2 => {
            let (ox, x, ov, v) = (a.idx()?, a.vec()?, a.idx()?, a.vec()?);
            a.done()?;
            n.node_int_state_scatter(ox, &x, ov, &v).and(one)
        }
        3 => {
            let (o, mut s) = (a.idx()?, a.vec()?);
            a.done()?;
            n.node_int_state_gather_acceleration(o, &mut s)?;
            Some(s)
        }
        4 => {
            let (o, s) = (a.idx()?, a.vec()?);
            a.done()?;
            n.node_int_state_scatter_acceleration(o, &s).and(one)
        }
        5 | 6 | 34 => {
            let (ox, mut xn, x, ov, mut dv) = (a.idx()?, a.vec()?, a.vec()?, a.idx()?, a.vec()?);
            a.done()?;
            match op {
                5 => n
                    .node_int_state_increment(ox, &mut xn, &x, ov, &dv)
                    .map(|_| xn),
                34 => n
                    .loadable_state_increment(ox, &mut xn, &x, ov, &dv)
                    .map(|_| xn),
                _ => n
                    .node_int_state_get_increment(ox, &xn, &x, ov, &mut dv)
                    .map(|_| dv),
            }
        }
        7 | 8 => {
            let (o, mut r, c) = (a.idx()?, a.vec()?, a.num()?);
            a.done()?;
            if op == 7 {
                n.node_int_load_residual_f(o, &mut r, c)?;
            } else {
                n.node_int_load_residual_f_applied(o, &mut r, c)?;
            }
            Some(r)
        }
        9 => {
            let (o, mut r, w, c) = (a.idx()?, a.vec()?, a.vec()?, a.num()?);
            a.done()?;
            n.node_int_load_residual_mv(o, &mut r, &w, c)?;
            Some(r)
        }
        10 => {
            let (o, mut md, mut error, c) = (a.idx()?, a.vec()?, a.num()?, a.num()?);
            a.done()?;
            n.node_int_load_lumped_mass_md(o, &mut md, &mut error, c)?;
            md.push(error);
            Some(md)
        }
        11 => {
            let (o, v, r) = (a.idx()?, a.vec()?, a.vec()?);
            a.done()?;
            n.node_int_to_descriptor(o, &v, &r).and(one)
        }
        12 => {
            let (o, mut v) = (a.idx()?, a.vec()?);
            a.done()?;
            n.node_int_from_descriptor(o, &mut v)?;
            Some(v)
        }
        13 => {
            n.variables_fb_reset();
            one
        }
        14 => n.variables_fb_load_forces(a.num()?).and(one),
        15 => {
            n.variables_qb_load_speed();
            one
        }
        16 => n.variables_qb_set_speed(a.num()?).and(one),
        17 => {
            n.variables_fb_increment_mq();
            one
        }
        18 => n.variables_qb_increment_position(a.num()?).and(one),
        19 => {
            n.set_fixed(a.flag()?);
            one
        }
        20 => n.set_block_fixed(a.idx()?, a.flag()?).and(one),
        21 => n.set_value(a.idx()?, a.v3()?).and(one),
        22 => n.set_rate(a.idx()?, a.v3()?).and(one),
        23 => n.set_acceleration(a.idx()?, a.v3()?).and(one),
        24 => n.set_mass(a.num()?).and(one),
        25 => n
            .set_block_mass(a.idx()?, [a.num()?, a.num()?, a.num()?])
            .and(one),
        26 => n.set_x0(a.v3()?).and(one),
        27 => n.set_force(a.v3()?).and(one),
        28 => {
            n.relax();
            one
        }
        29 => {
            n.force_to_rest();
            one
        }
        30 => {
            n.setup_initial();
            one
        }
        31 => Some(counts(n)),
        32 | 33 => {
            let (o, mut s) = (a.idx()?, a.vec()?);
            a.done()?;
            if op == 32 {
                n.loadable_get_state_block_pos_level(o, &mut s)?;
            } else {
                n.loadable_get_state_block_vel_level(o, &mut s)?;
            }
            Some(s)
        }
        35 => {
            let (p, mut q, f) = (a.v3()?, a.vec()?, a.vec()?);
            a.done()?;
            let det = n.compute_nf(p, &mut q, &f)?;
            q.push(det);
            Some(q)
        }
        36 => n.add_accumulator().map(|i| vec![i as f64]),
        37 => n.accumulate_force(a.idx()?, a.v3()?).and(one),
        38 => n.empty_accumulator(a.idx()?).and(one),
        39 => n.accumulated_force(a.idx()?).map(xyz),
        40 => {
            n.set_index(u32::try_from(a.idx()?).ok()?);
            one
        }
        41 | 42 => {
            let list = if op == 41 {
                n.loadable_get_variables()
            } else {
                n.inject_variables()
            };
            let mut o = vec![list.len() as f64];
            o.extend(list.iter().map(|v| v.dof() as f64));
            Some(o)
        }
        43 => {
            let (x, w) = (u32::try_from(a.idx()?).ok()?, u32::try_from(a.idx()?).ok()?);
            n.set_offsets(x, w);
            one
        }
        44 => n.set_load(a.num()?).and(one),
        45 => n.set_field_value(a.num()?).and(one),
        46 => n.set_field_rate(a.num()?).and(one),
        47 => Some(vec![f64::from(n.index())]),
        48 => n.value(a.idx()?).map(xyz),
        49 => n.rate(a.idx()?).map(xyz),
        50 => n.acceleration(a.idx()?).map(xyz),
        51 => n.mass().map(|m| vec![m]),
        52 => n.block_mass(a.idx()?).map(|m| m.to_vec()),
        53 => Some(xyz(n.x0())),
        54 => Some(xyz(n.force())),
        55 => Some(vec![n.load()]),
        56 => Some(vec![n.field_value()]),
        57 => Some(vec![n.field_rate()]),
        58 => Some(vec![b(n.is_fixed())]),
        59 => n.is_block_fixed(a.idx()?).map(|f| vec![b(f)]),
        60 => Some(vec![n.total_mass()]),
        61 => n.set_total_mass(a.num()?).and(one),
        62 => {
            let (x, w) = n.offsets();
            Some(vec![f64::from(x), f64::from(w)])
        }
        63 => n.variables(a.idx()?).map(|v| {
            let mut o = vec![v.dof() as f64, b(v.is_disabled())];
            o.extend(v.state());
            o.extend(v.force());
            o.extend(v.mass());
            o
        }),
        64 => {
            n.set_compiled_quirks(a.flag()?);
            one
        }
        65 => Some(xyz(n.applied_force())),
        66 => Some(vec![n.num_accumulators() as f64, n.num_blocks() as f64]),
        68 => Some(vec![b(n.supports_checkpoint())]),
        69 => {
            let saved = n.save_internal_state();
            Some([&[saved.len() as f64][..], &saved].concat())
        }
        70 => {
            let v = a.vec()?;
            n.load_internal_state(&v).and(one)
        }
        67 => {
            n.update_active_coords();
            Some(vec![n.num_coords_pos_level_active() as f64])
        }
        _ => None,
    }?;
    a.done()?;
    Some(out)
}

/// Run operation `op` of node `handle` with the arguments in `mesh_values`. Returns the number of outputs in
/// `output_buffer`, or 0 for a rejected call, which leaves the node as it was.
#[no_mangle]
pub extern "C" fn fea_node_op(handle: u32, op: u32) -> usize {
    let input = Input::take();
    NODES.with_borrow_mut(|nodes| {
        let Some(node) = nodes.get_mut(handle as usize) else {
            return 0;
        };
        let mut trial = node.clone();
        let Some(out) = apply(&mut trial, op, &mut Args(&input)) else {
            return 0;
        };
        let count = input.publish_within(out, 2 * MAX_VECTOR + 1);
        if count > 0 {
            *node = trial;
        }
        count
    })
}

/// `ArchiveOut` of node `handle`: INPUT holds the record name (1 to 64 bytes) and is replaced by the JSON text (keys
/// sorted, compact). Returns the text length, 0 for a missing node or a bad name.
#[no_mangle]
pub extern "C" fn fea_node_archive(handle: u32) -> usize {
    INPUT.with_borrow_mut(|text| {
        let Ok(name) = std::str::from_utf8(text) else {
            return 0;
        };
        let json = NODES.with_borrow(|nodes| nodes.get(handle as usize)?.archive_json(name));
        let Some(json) = json else {
            return 0;
        };
        *text = json.into_bytes();
        text.len()
    })
}

/// `ArchiveIn` of node `handle`: INPUT holds the record name of `name_len` bytes (1 to 64), then the JSON text (at most
/// 64 KiB). A rejected text leaves the node unchanged.
#[no_mangle]
pub extern "C" fn fea_node_read_archive(handle: u32, name_len: usize) -> bool {
    INPUT.with_borrow(|bytes| {
        if !(1..=64).contains(&name_len) || bytes.len() <= name_len || bytes.len() > (1 << 16) + 64
        {
            return false;
        }
        let (Ok(name), Ok(text)) = (
            std::str::from_utf8(&bytes[..name_len]),
            std::str::from_utf8(&bytes[name_len..]),
        ) else {
            return false;
        };
        NODES.with_borrow_mut(|nodes| {
            nodes
                .get_mut(handle as usize)
                .is_some_and(|n| n.read_archive(text, name).is_some())
        })
    })
}

thread_local! {
    static ROT_NODES: RefCell<Vec<FeaFrameNode>> = const { RefCell::new(Vec::new()) };
}

/// Create a ChNodeFEAxyzrot from the position and the quaternion (w, x, y, z) in `mesh_values`. Returns the handle or
/// -1.
#[no_mangle]
pub extern "C" fn fea_rot_node_create() -> i32 {
    let input = Input::take();
    if input.len() != 7 {
        return -1;
    }
    let frame = Frame::new(
        Vec3::new(input[0], input[1], input[2]),
        Quat::new(input[3], input[4], input[5], input[6]),
    );
    let Some(node) = FeaFrameNode::new(frame) else {
        return -1;
    };
    ROT_NODES.with_borrow_mut(|nodes| {
        if nodes.len() >= MAX_NODES {
            return -1;
        }
        nodes.push(node);
        (nodes.len() - 1) as i32
    })
}

/// Remove every frame node.
#[no_mangle]
pub extern "C" fn fea_rot_node_clear() {
    ROT_NODES.with_borrow_mut(Vec::clear);
}

fn quat(q: Quat) -> [f64; 4] {
    [q.w, q.x, q.y, q.z]
}

fn rot_dump(n: &FeaFrameNode) -> Vec<f64> {
    let mut o = Vec::new();
    o.extend(xyz(n.pos()));
    o.extend(quat(n.rot()));
    o.extend(xyz(n.pos_dt()));
    o.extend(quat(n.rot_dt()));
    o.extend(xyz(n.pos_dt2()));
    o.extend(quat(n.rot_dt2()));
    o.extend(xyz(n.ang_vel_local()));
    o.extend(xyz(n.ang_acc_local()));
    let p = n.variables();
    o.extend(p.state);
    o.extend(p.force);
    o.push(b(p.disabled));
    o.push(n.mass());
    o.extend(n.inertia().into_iter().flatten());
    o.extend(xyz(n.x0().position));
    o.extend(quat(n.x0().rotation));
    o.extend(xyz(n.x0().position));
    o.extend(xyz(n.force()));
    o.extend(xyz(n.torque()));
    o.push(b(n.is_fixed()));
    o
}

fn apply_rot(n: &mut FeaFrameNode, op: u32, a: &mut Args) -> Option<Vec<f64>> {
    let one = Some(vec![1.]);
    let q4 = |a: &mut Args| Some(Quat::new(a.num()?, a.num()?, a.num()?, a.num()?));
    let out = match op {
        0 => Some(rot_dump(n)),
        1 => {
            let (ox, mut x, ov, mut v) = (a.idx()?, a.vec()?, a.idx()?, a.vec()?);
            n.node_int_state_gather(ox, &mut x, ov, &mut v)?;
            Some([x, v].concat())
        }
        2 => {
            let (ox, x, ov, v) = (a.idx()?, a.vec()?, a.idx()?, a.vec()?);
            n.node_int_state_scatter(ox, &x, ov, &v).and(one)
        }
        3 => {
            let (o, mut s) = (a.idx()?, a.vec()?);
            n.node_int_state_gather_acceleration(o, &mut s)?;
            Some(s)
        }
        4 => {
            let (o, s) = (a.idx()?, a.vec()?);
            n.node_int_state_scatter_acceleration(o, &s).and(one)
        }
        5 | 6 | 34 => {
            let (ox, mut xn, x, ov, mut dv) = (a.idx()?, a.vec()?, a.vec()?, a.idx()?, a.vec()?);
            match op {
                5 => n
                    .node_int_state_increment(ox, &mut xn, &x, ov, &dv)
                    .map(|_| xn),
                34 => n
                    .loadable_state_increment(ox, &mut xn, &x, ov, &dv)
                    .map(|_| xn),
                _ => n
                    .node_int_state_get_increment(ox, &xn, &x, ov, &mut dv)
                    .map(|_| dv),
            }
        }
        7 | 8 => {
            let (o, mut r, c) = (a.idx()?, a.vec()?, a.num()?);
            if op == 7 {
                n.node_int_load_residual_f(o, &mut r, c)?;
            } else {
                n.node_int_load_residual_f_applied(o, &mut r, c)?;
            }
            Some(r)
        }
        9 => {
            let (o, mut r, w, c) = (a.idx()?, a.vec()?, a.vec()?, a.num()?);
            n.node_int_load_residual_mv(o, &mut r, &w, c)?;
            Some(r)
        }
        10 => {
            let (o, mut md, mut error, c) = (a.idx()?, a.vec()?, a.num()?, a.num()?);
            n.node_int_load_lumped_mass_md(o, &mut md, &mut error, c)?;
            md.push(error);
            Some(md)
        }
        11 => {
            let (o, v, r) = (a.idx()?, a.vec()?, a.vec()?);
            n.node_int_to_descriptor(o, &v, &r).and(one)
        }
        12 => {
            let (o, mut v) = (a.idx()?, a.vec()?);
            n.node_int_from_descriptor(o, &mut v)?;
            Some(v)
        }
        13 => {
            n.variables_fb_reset();
            one
        }
        14 => n.variables_fb_load_forces(a.num()?).and(one),
        15 => {
            n.variables_qb_load_speed();
            one
        }
        16 => n.variables_qb_set_speed(a.num()?).and(one),
        17 => {
            n.variables_fb_increment_mq();
            one
        }
        18 => n.variables_qb_increment_position(a.num()?).and(one),
        19 => {
            n.set_fixed(a.flag()?);
            one
        }
        21 => n.set_pos(a.v3()?).and(one),
        22 => n.set_pos_dt(a.v3()?).and(one),
        23 => n.set_pos_dt2(a.v3()?).and(one),
        24 => n.set_mass(a.num()?).and(one),
        25 => {
            let m: Vec<f64> = (0..9).map(|_| a.num()).collect::<Option<_>>()?;
            n.set_inertia([[m[0], m[1], m[2]], [m[3], m[4], m[5]], [m[6], m[7], m[8]]])
                .and(one)
        }
        26 => n.set_x0(Frame::new(a.v3()?, q4(a)?)).and(one),
        27 => n.set_force(a.v3()?).and(one),
        28 => {
            n.relax();
            one
        }
        29 => {
            n.force_to_rest();
            one
        }
        31 => Some(vec![
            n.num_coords_pos_level() as f64,
            n.num_coords_vel_level() as f64,
            n.num_coords_pos_level_active() as f64,
            n.num_coords_vel_level_active() as f64,
            n.loadable_num_coords_pos_level() as f64,
            n.loadable_num_coords_vel_level() as f64,
            n.num_field_coords() as f64,
            n.num_sub_blocks() as f64,
            f64::from(n.sub_block_offset(0)),
            n.sub_block_size(0) as f64,
            b(n.is_sub_block_active(0)),
            n.density(),
            b(n.is_fixed()),
            b(n.is_all_coords_active()),
        ]),
        32 | 33 => {
            let (o, mut s) = (a.idx()?, a.vec()?);
            if op == 32 {
                n.loadable_get_state_block_pos_level(o, &mut s)?;
            } else {
                n.loadable_get_state_block_vel_level(o, &mut s)?;
            }
            Some(s)
        }
        35 => {
            let (p, mut q, f, with) = (a.v3()?, a.vec()?, a.vec()?, a.flag()?);
            let state = a.vec()?;
            let det = n.compute_nf(p, &mut q, &f, with.then_some(&state[..]))?;
            q.push(det);
            Some(q)
        }
        36 => n.add_accumulator().map(|i| vec![i as f64]),
        37 => n.accumulate_wrench(a.idx()?, a.v3()?, a.v3()?).and(one),
        38 => n.empty_accumulator(a.idx()?).and(one),
        39 => n
            .accumulated_wrench(a.idx()?)
            .map(|(f, t)| [xyz(f), xyz(t)].concat()),
        40 => {
            n.set_index(u32::try_from(a.idx()?).ok()?);
            one
        }
        41 => Some(
            [
                &[1.][..],
                &n.loadable_get_variables()
                    .iter()
                    .map(|&d| d as f64)
                    .collect::<Vec<_>>(),
            ]
            .concat(),
        ),
        42 => Some(
            [
                &[1.][..],
                &n.inject_variables()
                    .iter()
                    .map(|&d| d as f64)
                    .collect::<Vec<_>>(),
            ]
            .concat(),
        ),
        43 => {
            let (x, w) = (u32::try_from(a.idx()?).ok()?, u32::try_from(a.idx()?).ok()?);
            n.set_offsets(x, w);
            one
        }
        44 => Some(vec![b(n.supports_checkpoint())]),
        46 => Some(n.save_internal_state()),
        47 => Some(vec![f64::from(n.index())]),
        50 => n.set_rot(q4(a)?).and(one),
        51 => n.set_rot_dt(q4(a)?).and(one),
        52 => n.set_rot_dt2(q4(a)?).and(one),
        53 => n.set_ang_vel_local(a.v3()?).and(one),
        54 => n.set_ang_acc_local(a.v3()?).and(one),
        55 => n.set_torque(a.v3()?).and(one),
        60 => Some(vec![n.total_mass()]),
        61 => n.set_total_mass(a.num()?).and(one),
        62 => {
            let (x, w) = n.offsets();
            Some(vec![f64::from(x), f64::from(w)])
        }
        70 => {
            let v = a.vec()?;
            n.load_internal_state(&v).and(one)
        }
        _ => None,
    }?;
    a.done()?;
    Some(out)
}

/// Run operation `op` of frame node `handle` with the arguments in `mesh_values`; as [`fea_node_op`].
#[no_mangle]
pub extern "C" fn fea_rot_node_op(handle: u32, op: u32) -> usize {
    let input = Input::take();
    ROT_NODES.with_borrow_mut(|nodes| {
        let Some(node) = nodes.get_mut(handle as usize) else {
            return 0;
        };
        let mut trial = node.clone();
        let Some(out) = apply_rot(&mut trial, op, &mut Args(&input)) else {
            return 0;
        };
        let count = input.publish_within(out, 2 * MAX_VECTOR + 1);
        if count > 0 {
            *node = trial;
        }
        count
    })
}

/// `ArchiveOut` of frame node `handle`, as [`fea_node_archive`].
#[no_mangle]
pub extern "C" fn fea_rot_node_archive(handle: u32) -> usize {
    INPUT.with_borrow_mut(|text| {
        let Ok(name) = std::str::from_utf8(text) else {
            return 0;
        };
        let Some(json) =
            ROT_NODES.with_borrow(|nodes| nodes.get(handle as usize)?.archive_json(name))
        else {
            return 0;
        };
        *text = json.into_bytes();
        text.len()
    })
}

/// `ArchiveIn` of frame node `handle`, as [`fea_node_read_archive`].
#[no_mangle]
pub extern "C" fn fea_rot_node_read_archive(handle: u32, name_len: usize) -> bool {
    INPUT.with_borrow(|bytes| {
        if !(1..=64).contains(&name_len) || bytes.len() <= name_len || bytes.len() > (1 << 16) + 64
        {
            return false;
        }
        let (Ok(name), Ok(text)) = (
            std::str::from_utf8(&bytes[..name_len]),
            std::str::from_utf8(&bytes[name_len..]),
        ) else {
            return false;
        };
        ROT_NODES.with_borrow_mut(|nodes| {
            nodes
                .get_mut(handle as usize)
                .is_some_and(|n| n.read_archive(text, name).is_some())
        })
    })
}

fn element_op(el: &ElementNodes, op: u32, a: &mut Args) -> Option<Vec<f64>> {
    let out = match op {
        0 => vec![
            el.num_nodes() as f64,
            el.num_coords_pos_level() as f64,
            el.num_coords_pos_level_active() as f64,
            el.loadable_num_coords_pos_level() as f64,
            el.loadable_num_coords_vel_level() as f64,
            el.num_field_coords() as f64,
            el.num_sub_blocks() as f64,
        ],
        1 => {
            let n = a.idx()?;
            vec![
                el.node_num_coords_pos_level(n)? as f64,
                el.node_num_coords_pos_level_active(n)? as f64,
                f64::from(el.sub_block_offset(n)?),
                el.sub_block_size(n)? as f64,
                b(el.is_sub_block_active(n)?),
            ]
        }
        2 | 3 => {
            let (offset, mut s) = (a.idx()?, a.vec()?);
            if op == 2 {
                el.loadable_get_state_block_pos_level(offset, &mut s)?;
            } else {
                el.loadable_get_state_block_vel_level(offset, &mut s)?;
            }
            s
        }
        4 => {
            let (off_x, mut x_new, x) = (a.idx()?, a.vec()?, a.vec()?);
            let (off_v, dv) = (a.idx()?, a.vec()?);
            el.loadable_state_increment(off_x, &mut x_new, &x, off_v, &dv)?;
            x_new
        }
        5 => el
            .loadable_get_variables()
            .into_iter()
            .flat_map(|(n, k)| [n as f64, k as f64])
            .collect(),
        6 => vec![
            b(el.is_tetrahedron_integration_needed()),
            el.loadable_density(a.num()?),
        ],
        _ => return None,
    };
    a.done()?;
    Some(out)
}

/// Run query `op` of the nodes of one element (crate::fea::elements::ElementNodes): `class` is the position in
/// `ElementClass::ALL`; `mesh_values` holds the number of nodes, their handles (frame nodes for the beam and
/// Reissner classes, other nodes otherwise) and the arguments. 0 the seven counts, 1 the counts of node n, 2 and 3
/// the position and velocity block, 4 the increment, 5 the solver proxies as (node, proxy) pairs, 6 whether loads
/// integrate over a tetrahedron and the density of the loads for that of the material. Returns the number of outputs in `output_buffer`, or 0 for a rejected call. No node changes.
#[no_mangle]
pub extern "C" fn fea_element_nodes_op(class: u32, op: u32, compiled_quirks: bool) -> usize {
    let input = Input::take();
    let out = NODES.with_borrow(|nodes| {
        ROT_NODES.with_borrow(|frames| {
            let class = *ElementClass::ALL.get(class as usize)?;
            let mut a = Args(&input);
            let count = a.idx()?;
            (count <= class.node_range().1).then_some(())?;
            let refs = (0..count).map(|i| {
                let handle = a.idx()?;
                Some(match class.node_kind(i) {
                    Some(_) => NodeRef::Point(nodes.get(handle)?),
                    None => NodeRef::Frame(frames.get(handle)?),
                })
            });
            let refs = refs.collect::<Option<Vec<_>>>()?;
            let el = ElementNodes::new(class, refs)?.with_compiled_quirks(compiled_quirks);
            element_op(&el, op, &mut a)
        })
    });
    out.map_or(0, |o| input.publish_within(o, MAX_VECTOR))
}
