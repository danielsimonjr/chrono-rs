//! The hooks of ChLoadCustom, ChLoadCustomMultiple, ChLoadBodyInertia and ChLoadContainer on body loadables, with
//! the built-in models of `loads::custom`. Parameters and results pass through the values buffer of `mesh_values`
//! and `output_buffer`.
use super::geometry::DATA;
use crate::loads::{
    BodyForceLoad, BodyInertiaLoad, BodyLoadable, CenterSpringLoad, LoadContainer, LoadCustom,
    LoadModel, PairSpringLoad, MAX_LOADABLES,
};
use crate::math::Vec3;

/// Largest system velocity size of these hooks.
pub(super) const MAX_SYSTEM: usize = 6 * 4096;

pub(super) fn flag(x: f64) -> Option<bool> {
    match x {
        0. => Some(false),
        1. => Some(true),
        _ => None,
    }
}

pub(super) fn vec3(d: &[f64]) -> Vec3 {
    Vec3::new(d[0], d[1], d[2])
}

/// The loadable of a body: x 7, w 6, acceleration 3, angular acceleration 3, offset, active.
pub(super) fn body_loadable(b: &[f64; 21]) -> Option<BodyLoadable> {
    let offset = b[19];
    if !(0. ..=MAX_SYSTEM as f64).contains(&offset) || offset.fract() != 0. {
        return None;
    }
    BodyLoadable::new(
        b[0..7].try_into().ok()?,
        b[7..13].try_into().ok()?,
        b[13..16].try_into().ok()?,
        b[16..19].try_into().ok()?,
        offset as usize,
        flag(b[20])?,
    )
}

/// Read one load record from `d`: the number of bodies, 21 values per body (x 7, w 6, acceleration 3, angular
/// acceleration 3, offset, active), then the parameters of model `kind` (0 inertia: offset 3, mass, xx 3, xy 3,
/// gyroscopic, damping matrix, stiffness matrix; 1 center spring: rest 3, k, k3, c, kr, cr; 2 pair spring: rest 3,
/// k, c; 3 body force: force 3, in body axes, point 3, in the body frame, factor). Returns the load and the values read.
fn record(kind: f64, d: &[f64], quirks: bool) -> Option<(LoadCustom, usize)> {
    let &n = d.first()?;
    if !(1. ..=MAX_LOADABLES as f64).contains(&n) || n.fract() != 0. {
        return None;
    }
    let n = n as usize;
    let bodies = d.get(1..1 + 21 * n)?;
    let mut loadables = Vec::with_capacity(n);
    for b in bodies.as_chunks::<21>().0 {
        loadables.push(body_loadable(b)?);
    }
    let (model, used) = model(kind, &d[1 + 21 * n..], n, quirks)?;
    Some((LoadCustom::new(loadables, model)?, 1 + 21 * n + used))
}

/// The model `kind` (see `record`) on `n` loadables from its parameters `p`, and the values read. `quirks` keeps the
/// body-axes force rows of the compiled inertia load (BodyInertiaLoad::compiled_quirks) and the state of the compiled body
/// force (BodyForceLoad::compiled_quirks).
fn model(kind: f64, p: &[f64], n: usize, quirks: bool) -> Option<(Box<dyn LoadModel>, usize)> {
    let (model, used): (Box<dyn LoadModel>, usize) = match kind {
        0. => {
            let p = p.get(..13)?;
            let mut m =
                BodyInertiaLoad::new(vec3(&p[0..3]), p[3], vec3(&p[4..7]), vec3(&p[7..10]))?;
            (m.gyroscopic_torque, m.damping_matrix, m.stiffness_matrix) =
                (flag(p[10])?, flag(p[11])?, flag(p[12])?);
            m.compiled_quirks = quirks;
            (Box::new(m), 13)
        }
        1. => {
            let p = p.get(..8)?;
            let m = CenterSpringLoad {
                rest: vec3(&p[0..3]),
                stiffness: p[3],
                cubic: p[4],
                damping: p[5],
                rotational_stiffness: p[6],
                rotational_damping: p[7],
            };
            (Box::new(m), 8)
        }
        2. => {
            let p = p.get(..5)?;
            let m = PairSpringLoad {
                rest: vec3(&p[0..3]),
                stiffness: p[3],
                damping: p[4],
            };
            (Box::new(m), 5)
        }
        3. => {
            let p = p.get(..9)?;
            let m = BodyForceLoad {
                force: vec3(&p[0..3]),
                local_force: flag(p[3])?,
                point: vec3(&p[4..7]),
                local_point: flag(p[7])?,
                scale: p[8],
                compiled_quirks: quirks,
            };
            (Box::new(m), 9)
        }
        _ => return None,
    };
    if !p[..used].iter().all(|v| v.is_finite())
        || (matches!(kind, 0. | 3.) && n != 1)
        || (kind == 2. && n != 2)
    {
        return None;
    }
    Some((model, used))
}

fn reply(out: Vec<f64>) -> i32 {
    let n = out.len() as i32;
    DATA.with(|d| d.replace(out));
    n
}

/// The hooks of one load of model `kind` (see `record`) in a system of `size` velocity coordinates. The values
/// buffer holds the record, then `w` (size), `dw` (velocity size of the load) and the factors c of the residual,
/// c of Mv, c of Md, Kfactor, Rfactor, Mfactor. Writes the position, velocity and field coordinates and the stiff
/// flag, Q, K, R, M, the residual, Mv, Md, the lumping error, the KRM block, the incremented state and the states x
/// and w, after ComputeJacobian and ComputeQ at the state of the loadables, then Q after ComputeJacobian alone
/// (`LoadCustom::set_compiled_quirks` and `BodyInertiaLoad::compiled_quirks` with `quirks` 1). Returns the length, or -1.
#[no_mangle]
pub extern "C" fn load_custom_hooks(kind: f64, size: u32, quirks: u32) -> i32 {
    let size = size as usize;
    if size > MAX_SYSTEM || quirks > 1 {
        return -1;
    }
    let Some(out) = DATA.with_borrow(|d| {
        let (mut load, used) = record(kind, d, quirks == 1)?;
        let nw = load.num_coords_vel_level();
        let rest = d.get(used..)?;
        if rest.len() != size + nw + 6 || !rest.iter().all(|v| v.is_finite()) {
            return None;
        }
        let (w, rest) = rest.split_at(size);
        let (dw, f) = rest.split_at(nw);
        let (x, v) = (load.state_block_x(), load.state_block_w());
        load.set_compiled_quirks(quirks == 1);
        load.create_jacobian_matrices();
        load.compute_jacobian(&x, &v)?;
        let q_jacobian = load.q().to_vec();
        load.compute_q(&x, &v)?;
        let mut out = vec![
            x.len() as f64,
            nw as f64,
            load.num_field_coords() as f64,
            f64::from(u8::from(load.is_stiff())),
        ];
        out.extend_from_slice(load.q());
        let j = load.jacobians()?.clone();
        out.extend(j.k.iter().chain(&j.r).chain(&j.m));
        let mut residual = vec![0.; size];
        load.load_residual_f(&mut residual, f[0])?;
        let mut mv = vec![0.; size];
        load.load_residual_mv(&mut mv, w, f[1])?;
        let mut md = vec![0.; size];
        let err = load.load_lumped_mass(&mut md, f[2])?;
        out.extend(residual.iter().chain(&mv).chain(&md));
        out.push(err);
        out.extend(load.load_krm(f[3], f[4], f[5])?);
        out.extend(load.state_increment(&x, dw)?);
        out.extend(x.iter().chain(&v));
        out.extend(q_jacobian);
        Some(out)
    }) else {
        return -1;
    };
    reply(out)
}

/// A ChLoadContainer of `count` loads in a system of `size` velocity coordinates: the values buffer holds, for each
/// load, its kind and record (see `record`), then `w` (size) and the factors of the residual, Mv and Md. Each load
/// computes Q and its Jacobians at the state of its loadables. Writes the residual, Mv, Md and the summed lumping
/// error (with `quirks` 1, that of the last load, `LoadContainer::set_compiled_quirks`, and the inertia loads of
/// `BodyInertiaLoad::compiled_quirks`), and returns the length, or
/// -1.
#[no_mangle]
pub extern "C" fn load_container_hooks(count: u32, size: u32, quirks: u32) -> i32 {
    let size = size as usize;
    if size > MAX_SYSTEM || count as usize > LoadContainer::MAX_LOADS || quirks > 1 {
        return -1;
    }
    let Some(out) = DATA.with_borrow(|d| {
        let mut container = LoadContainer::default();
        container.set_compiled_quirks(quirks == 1);
        let mut at = 0;
        for _ in 0..count {
            let (mut load, used) = record(*d.get(at)?, d.get(at + 1..)?, quirks == 1)?;
            let (x, v) = (load.state_block_x(), load.state_block_w());
            load.compute_jacobian(&x, &v)?;
            container.add(load)?;
            at += 1 + used;
        }
        let rest = d.get(at..)?;
        if rest.len() != size + 3 || !rest.iter().all(|v| v.is_finite()) {
            return None;
        }
        let (w, f) = rest.split_at(size);
        let mut residual = vec![0.; size];
        container.load_residual_f(&mut residual, f[0])?;
        let mut mv = vec![0.; size];
        container.load_residual_mv(&mut mv, w, f[1])?;
        let mut md = vec![0.; size];
        let err = container.load_lumped_mass(&mut md, f[2])?;
        let mut out = residual;
        out.extend(mv.iter().chain(&md));
        out.push(err);
        Some(out)
    }) else {
        return -1;
    };
    reply(out)
}

/// `ChLoadContainer::Add` of a custom load on bodies of the world (System::add_custom_load). The values buffer holds the
/// number of bodies (1 or 2), their indices, the parameters of model `kind` (see `record`) and the `compiled_quirks`
/// flag (LoadCustom::set_compiled_quirks and BodyInertiaLoad::compiled_quirks). Returns the load index, or -1 with the world unchanged.
#[no_mangle]
pub extern "C" fn custom_load_add(kind: f64) -> i32 {
    let Some(id) = DATA.with_borrow(|d| {
        let &n = d.first()?;
        if n != 1. && n != 2. {
            return None;
        }
        let n = n as usize;
        let ids = d.get(1..1 + n)?;
        // The flag is the last value; the length check below refuses a buffer with another layout.
        let quirks = flag(*d.last()?)?;
        let (model, used) = model(kind, d.get(1 + n..)?, n, quirks)?;
        if d.len() != 2 + n + used {
            return None;
        }
        super::WORLD.with_borrow_mut(|world| {
            let mut bodies = Vec::with_capacity(n);
            let mut loadables = Vec::with_capacity(n);
            for (k, &id) in ids.iter().enumerate() {
                if !(0. ..=u32::MAX as f64).contains(&id) || id.fract() != 0. {
                    return None;
                }
                let body = world.bodies().get(id as usize)?;
                loadables.push(BodyLoadable::from_body(body, 6 * k)?);
                bodies.push(id as usize);
            }
            let mut load = LoadCustom::new(loadables, model)?;
            load.set_compiled_quirks(quirks);
            world.add_custom_load(&bodies, load)
        })
    }) else {
        return -1;
    };
    i32::try_from(id).unwrap_or(-1)
}

/// `SupportsCheckpoint` of custom load `id` of the world: 1 or 0, or -1 for an unknown load.
#[no_mangle]
pub extern "C" fn custom_load_supports_checkpoint(id: usize) -> i32 {
    super::WORLD
        .with_borrow(|world| world.custom_load(id))
        .map_or(-1, |load| i32::from(load.supports_checkpoint()))
}

/// Custom load `id` of the world updated at the body states (System::custom_load): Q, then K, R and M (row-major)
/// when the load is stiff. Returns the length, or -1 for an unknown load or a refused state.
#[no_mangle]
pub extern "C" fn custom_load_query(id: usize) -> i32 {
    let Some(load) = super::WORLD.with_borrow(|world| world.custom_load(id)) else {
        return -1;
    };
    let mut out = load.q().to_vec();
    if let Some(j) = load.jacobians() {
        out.extend(j.k.iter().chain(&j.r).chain(&j.m));
    }
    reply(out)
}
