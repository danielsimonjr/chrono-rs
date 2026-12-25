//! `ChLoadHydrodynamics` (`System::hydrodynamic_load`) and the object interface of `ChLoadBodyMesh`
//! (`System::body_mesh_load`) of the world. Numbers pass through the values buffer; a refused call keeps it.
use super::{
    geometry::{index, Input},
    load_hooks::{flag, MAX_SYSTEM},
    WORLD,
};
use crate::{
    loads::{BodyMeshLoad, HydrodynamicLoad, LoadCustom, MAX_HYDRODYNAMIC_ENTRIES},
    tdpf::added_mass::{AddedMass, AddedMassFrame},
};

/// Most numbers of a query: `K`, `R`, `M` and `Q` of every force of a mesh load.
const MAX_OUTPUT: usize = 4096 * 114;

fn frame(code: f64) -> Option<AddedMassFrame> {
    Some(if flag(code)? {
        AddedMassFrame::Body
    } else {
        AddedMassFrame::Inertial
    })
}

/// The 6 × 6n blocks of `n` bodies from 36 n² coefficients.
fn blocks(d: &[f64], n: usize) -> Option<Vec<Vec<f64>>> {
    let size = 36_usize.checked_mul(n)?;
    let fits = n > 0 && size.checked_mul(n)? == d.len() && d.len() <= MAX_HYDRODYNAMIC_ENTRIES;
    fits.then(|| d.chunks_exact(size).map(<[f64]>::to_vec).collect())
}

/// `ChLoadHydrodynamics` on `n` bodies (System::add_hydrodynamic_load). The values are the bodies, their 36 n²
/// coefficients (6 rows of 6n values for each body), the axes (0 inertial, 1 body) and `compiled_quirks`. Returns the
/// index of the load among the custom loads, or -1 with the world unchanged.
#[no_mangle]
pub extern "C" fn hydrodynamic_load_add(n: usize) -> i32 {
    let input = Input::take();
    let add = || {
        let (ids, rest) = input.split_at_checked(n)?;
        let (rest, &[axes, quirks]) = rest.split_last_chunk()?;
        let blocks = blocks(rest, n)?;
        let ids = ids.iter().map(|&i| index(i)).collect::<Option<Vec<_>>>()?;
        let mut load = HydrodynamicLoad::new(AddedMass::new(&blocks, frame(axes)?).ok()?);
        load.compiled_quirks = flag(quirks)?;
        let id = WORLD.with_borrow_mut(|w| w.add_hydrodynamic_load(&ids, load))?;
        i32::try_from(id).ok()
    };
    add().unwrap_or(-1)
}

/// Change the hydrodynamic load `id` from its next step on: `SetBodyAddedMassBlocks` with 36 n² values (`op` 0),
/// `UpdateBodyAddedMassBlocks` with 36 values for each body (1) or `SetAddedMassFrame` with the axes (2). False with the
/// load unchanged.
#[no_mangle]
pub extern "C" fn hydrodynamic_load_set(id: usize, op: u32) -> bool {
    let input = Input::take();
    WORLD.with_borrow_mut(|w| {
        let mut set = || {
            let mut load = w.hydrodynamic_load(id)?.clone();
            let n = load.mass.bodies();
            match op {
                0 => load.mass.set_blocks(&blocks(&input, n)?).ok()?,
                1 => {
                    (input.len() == 36 * n).then_some(())?;
                    let own = |d: &[f64; 36]| {
                        std::array::from_fn(|r| std::array::from_fn(|c| d[6 * r + c]))
                    };
                    let own: Vec<_> = input.as_chunks::<36>().0.iter().map(own).collect();
                    load.mass.update_self_blocks(&own).ok()?
                }
                2 => {
                    let &[axes] = &input[..] else { return None };
                    load.mass.set_frame(frame(axes)?);
                }
                _ => return None,
            }
            w.set_hydrodynamic_load(id, load)
        };
        set().is_some()
    })
}

/// Read the hydrodynamic load `id`: the axes, `compiled_quirks`, `SupportsCheckpoint`, the number of bodies, the bodies
/// and the coefficients (`op` 0); `IntLoadResidual_F` for c and r (1); `IntLoadResidual_Mv` for c, r and w (2);
/// `LoadKRMMatrices` for the mass factor (3). Returns the number of values, or 0.
#[no_mangle]
pub extern "C" fn hydrodynamic_load_query(id: usize, op: u32) -> usize {
    let input = Input::take();
    let out = WORLD.with_borrow(|w| {
        let load = w.hydrodynamic_load(id)?;
        let scaled = || input.split_first();
        Some(match op {
            0 => {
                let ids = w.hydrodynamic_bodies(id)?;
                let mut out = vec![
                    f64::from(load.mass.frame() == AddedMassFrame::Body),
                    f64::from(load.compiled_quirks),
                    f64::from(load.supports_checkpoint()),
                    ids.len() as f64,
                ];
                out.extend(ids.iter().map(|&i| i as f64));
                out.extend(load.mass.coefficients());
                out
            }
            1 => {
                let (&c, r) = scaled()?;
                let mut r = r.to_vec();
                w.hydrodynamic_residual_f(id, &mut r, c)?;
                r
            }
            2 => {
                let (&c, rest) = scaled()?;
                let (r, momentum) = rest.split_at(rest.len() / 2);
                let mut r = r.to_vec();
                w.hydrodynamic_residual_mv(id, &mut r, momentum, c)?;
                r
            }
            3 => {
                let &[factor] = &input[..] else { return None };
                w.hydrodynamic_krm(id, factor)?
            }
            _ => return None,
        })
    });
    match out {
        Some(out) => input.publish_within(out, usize::MAX),
        None => 0,
    }
}

fn forces_q(load: &BodyMeshLoad) -> Vec<f64> {
    let q = load.forces().iter().flat_map(LoadCustom::q);
    q.copied().collect()
}

fn mesh_query(load: &mut BodyMeshLoad, op: u32, d: &[f64]) -> Option<Vec<f64>> {
    d.iter().all(|v| v.is_finite()).then_some(())?;
    let states = |load: &BodyMeshLoad| {
        let n = load.num_coords_pos_level();
        let (x, w) = d.split_at_checked(n)?;
        Some((x.to_vec(), w.to_vec()))
    };
    let scaled = || {
        d.split_first()
            .filter(|(_, rest)| rest.len() <= 2 * MAX_SYSTEM)
    };
    Some(match op {
        0 => {
            let mut out = vec![
                load.forces().len() as f64,
                load.num_coords_pos_level() as f64,
                load.num_coords_vel_level() as f64,
                load.num_field_coords() as f64,
                f64::from(load.is_stiff()),
                f64::from(load.supports_checkpoint()),
            ];
            out.extend(load.state_block_x());
            out.extend(load.state_block_w());
            for (vertex, f) in load.applied() {
                out.extend([*vertex as f64, f.x, f.y, f.z]);
            }
            out.extend(forces_q(load));
            out
        }
        1 => {
            let (x, w) = states(load)?;
            load.compute_q(&x, &w)?;
            forces_q(load)
        }
        2 => {
            let (x, w) = states(load)?;
            load.create_jacobian_matrices();
            load.compute_jacobian(&x, &w)?;
            let mut out = Vec::with_capacity(114 * load.forces().len());
            for j in load.forces().iter().filter_map(LoadCustom::jacobians) {
                out.extend(j.k.iter().chain(&j.r).chain(&j.m));
            }
            out.extend(forces_q(load));
            out
        }
        3 => {
            let (x, dw) = states(load)?;
            load.state_increment(&x, &dw)?
        }
        4 => {
            let (&c, r) = scaled()?;
            let mut r = r.to_vec();
            load.load_residual_f(&mut r, c)?;
            r
        }
        5 => {
            let (&c, rest) = scaled()?;
            let (r, w) = rest.split_at(rest.len() / 2);
            (r.len() == w.len()).then_some(())?;
            let mut r = r.to_vec();
            load.load_residual_mv(&mut r, w, c);
            r
        }
        6 => {
            let (&c, md) = scaled()?;
            let mut md = md.to_vec();
            let error = load.load_lumped_mass(&mut md, c);
            md.push(error);
            md
        }
        7 => {
            let &[k, r, m] = d else { return None };
            let (x, w) = (load.state_block_x(), load.state_block_w());
            load.create_jacobian_matrices();
            load.compute_jacobian(&x, &w)?;
            load.krm_blocks(k, r, m).concat()
        }
        8 => {
            let (vertices, triangles) = load.contact_mesh();
            let mut out = vec![vertices.len() as f64];
            out.extend(vertices.iter().flat_map(|v| [v.x, v.y, v.z]));
            out.extend(triangles.iter().flatten().map(|&i| i as f64));
            out
        }
        _ => return None,
    })
}

/// Read the mesh load `id` as a `ChLoadBase` at the state of its body (System::body_mesh_load), with
/// `BodyMeshLoad::set_compiled_quirks(quirks)`. `op` 0: the numbers of forces, position, velocity and field
/// coordinates, `IsStiff`, `SupportsCheckpoint`, the states x and w, the vertex and world force of each load and their Q;
/// 1: `ComputeQ` at x and w; 2: `ComputeJacobian` at x and w: K, R and M of each force, then their Q; 3:
/// `LoadStateIncrement` of x by dw; 4: `LoadIntLoadResidual_F` for c and r; 5: `LoadIntLoadResidual_Mv` for c, r and w;
/// 6: `LoadIntLoadLumpedMass_Md` for c and md, then the error; 7: `LoadKRMMatrices` for three factors, one block for each
/// force; 8: `GetContactMesh`: the number of vertices, the vertices and the triangles. Returns the number of values plus
/// one, or 0.
#[no_mangle]
pub extern "C" fn body_mesh_query(id: usize, op: u32, quirks: u32) -> usize {
    let input = Input::take();
    let run = || {
        let quirks = flag(f64::from(quirks))?;
        let mut load = WORLD.with_borrow(|w| w.body_mesh_load(id))?;
        load.set_compiled_quirks(quirks)?;
        let out = mesh_query(&mut load, op, &input)?;
        (op == 8 || out.len() <= MAX_OUTPUT).then_some(out)
    };
    match run() {
        Some(out) => input.publish_within(out, usize::MAX) + 1,
        None => 0,
    }
}

/// `ChLoadBodyMesh::SetContactMesh` of the mesh load `id` (System::set_body_mesh) with the numbers of `body_mesh_add`.
/// False with the load unchanged.
#[no_mangle]
pub extern "C" fn body_mesh_set(id: usize) -> bool {
    super::links::read_body_mesh().is_some_and(|(vertices, triangles)| {
        WORLD.with_borrow_mut(|w| w.set_body_mesh(id, vertices, triangles).is_some())
    })
}
