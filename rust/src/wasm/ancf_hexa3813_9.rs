//! WebAssembly access to `ChElementHexaANCF_3813_9`, the brick with eight position nodes and a central node with nine
//! curvature coordinates (`crate::hexa_ancf_3813_9`). One element and one mesh live in each instance. Arrays cross the
//! boundary as little-endian f64 values in the shared input buffer; results are read from the shared output buffer. A
//! count of zero means the call failed and left the stored state unchanged.
//!
//! The element specification is 7 values after the 33 reference coordinates: the element dimensions along x, y and z,
//! Young's modulus, Poisson's ratio, the density and the structural damping coefficient. The mesh holds nodes with three
//! coordinates (corners) and nodes with nine coordinates (central nodes).
//!
//! The formulation (`ancf_hexa9_formulation`) is given as `kind, yield, slope, iterations, tolerance, friction,
//! dilatancy, cone, capBeta, n, x[n], y[n]`: kind 0 Green-Lagrange, 1 elastic Hencky, 2 J2, 3 Drucker-Prager, 4
//! Drucker-Prager with cap; cone 1 tension, 2 compression, 3 shear (`SetDPType`); angles in degrees; `x` and `y` the
//! cap hardening table (n = 0 for the other kinds).
use super::ancf_shell::{code, input, publish, take};
use crate::ancf_core::Error;
use crate::hexa_ancf_3813_9::{
    Branch, ConeMatch, Formulation, HardeningTable, HenckyPlasticity, Hexa3813x9, Law, Material,
    Mesh,
};
use std::cell::RefCell;

thread_local! {
    static ELEMENT: RefCell<Option<Hexa3813x9>> = const { RefCell::new(None) };
    static MESH: RefCell<Option<Mesh>> = const { RefCell::new(None) };
}

fn build(reference: &[f64], data: &mut &[f64]) -> Result<Hexa3813x9, Error> {
    let v = take(data, 7).ok_or(Error::InvalidGeometry)?;
    let material = Material::new(v[3], v[4], v[5]).map_err(|_| Error::InvalidMaterial)?;
    Hexa3813x9::new(reference, [v[0], v[1], v[2]], &material, v[6])
}

/// Create the current element. Input: the 33 reference coordinates, then the 7 specification values.
/// Returns zero or an error number.
#[no_mangle]
pub extern "C" fn ancf_hexa9_create() -> i32 {
    let values = input();
    let mut data = values.as_slice();
    let Some(reference) = take(&mut data, 33) else {
        return code(Error::InvalidGeometry);
    };
    match build(reference, &mut data) {
        Ok(e) => {
            ELEMENT.with_borrow_mut(|slot| *slot = Some(e));
            0
        }
        Err(e) => code(e),
    }
}

fn formulation(v: &[f64]) -> Result<Formulation, Error> {
    let bad = Error::InvalidMaterial;
    let (head, rest) = v.split_at_checked(10).ok_or(Error::InvalidInput)?;
    let count = |x: f64| (x.fract() == 0. && x >= 0.).then_some(x as usize);
    let n = count(head[9]).ok_or(Error::InvalidInput)?;
    // Compare without doubling n, which can overflow for a huge count.
    if rest.len() % 2 != 0 || rest.len() / 2 != n {
        return Err(Error::InvalidInput);
    }
    let cone = match head[7] {
        1. => ConeMatch::Tension,
        2. => ConeMatch::Compression,
        3. => ConeMatch::Shear,
        _ if head[0] >= 3. => return Err(bad),
        _ => ConeMatch::Shear,
    };
    let (friction, dilatancy) = (head[5], head[6]);
    let law = match head[0] {
        0. => return Ok(Formulation::GreenLagrange),
        1. => return Ok(Formulation::Hencky(None)),
        2. => Law::J2,
        3. => Law::DruckerPrager {
            friction,
            dilatancy,
            cone,
        },
        4. => Law::DruckerPragerCap {
            friction,
            dilatancy,
            cone,
            cap_beta: head[8],
            table: HardeningTable::new(rest[..n].to_vec(), rest[n..].to_vec()).map_err(|_| bad)?,
        },
        _ => return Err(Error::InvalidInput),
    };
    let iterations = count(head[3]).ok_or(bad)?;
    let p = HenckyPlasticity::new(law, head[1], head[2], iterations, head[4]).map_err(|_| bad)?;
    Ok(Formulation::Hencky(Some(p)))
}

/// Set the strain formulation and plasticity law of the current element (see the module notes for the input). The
/// plastic state returns to the stress-free state. Returns zero or an error number.
#[no_mangle]
pub extern "C" fn ancf_hexa9_formulation() -> i32 {
    let values = input();
    let f = match formulation(&values) {
        Ok(f) => f,
        Err(e) => return code(e),
    };
    ELEMENT.with_borrow_mut(|slot| match slot.take() {
        Some(e) => {
            *slot = Some(e.with_formulation(f));
            0
        }
        None => code(Error::InvalidInput),
    })
}

/// Output: for the eight Gauss points the hardening variable `alpha` (8 values), the inverse plastic right
/// Cauchy-Green tensors (8 x 9, row-major) and the return taken by the last force evaluation (8 values: 0 elastic, 1
/// radial J2, 2 cone face, 3 apex, 4 cap, 5 cone-cap corner).
#[no_mangle]
pub extern "C" fn ancf_hexa9_plastic_state() -> usize {
    ELEMENT.with_borrow(|slot| {
        let Some(e) = slot.as_ref() else { return 0 };
        let s = e.plastic_state();
        let branch = |b: &Branch| match b {
            Branch::Elastic => 0.,
            Branch::Radial => 1.,
            Branch::Face => 2.,
            Branch::Apex => 3.,
            Branch::Cap => 4.,
            Branch::Transition => 5.,
        };
        publish(
            s.iter()
                .map(|p| p.alpha)
                .chain(s.iter().flat_map(|p| p.ccp_inverse))
                .chain(e.branches().iter().map(branch)),
        )
    })
}

/// Output: the 84 numbers of `SaveInternalState`.
#[no_mangle]
pub extern "C" fn ancf_hexa9_checkpoint() -> usize {
    ELEMENT.with_borrow(|slot| slot.as_ref().map_or(0, |e| publish(e.checkpoint())))
}

/// Input: the 84 numbers of `SaveInternalState`. Restores the plastic state (`LoadInternalState`); false leaves it
/// unchanged.
#[no_mangle]
pub extern "C" fn ancf_hexa9_restore() -> bool {
    let values = input();
    ELEMENT.with_borrow_mut(|slot| slot.as_mut().is_some_and(|e| e.restore(&values).is_ok()))
}

/// Input: coordinates and velocities (33 each). Evaluates and stores the state. Output: the internal forces (33) and the
/// stiffness and damping matrices (1089 each, row-major).
#[no_mangle]
pub extern "C" fn ancf_hexa9_state() -> usize {
    use crate::ancf_core::Element;
    let values = input();
    ELEMENT.with_borrow_mut(|slot| {
        let Some(e) = slot.as_mut() else { return 0 };
        let (Some(x), Some(v)) = (values.get(..33), values.get(33..66)) else {
            return 0;
        };
        // The force evaluation stores the plastic state; keep a copy so that a failure leaves the element unchanged.
        let saved = e.clone();
        let Ok(forces) = e.internal_forces(x, v) else {
            return 0;
        };
        let (Ok(k), Ok(r)) = (e.krm(1., 0., 0.), e.krm(0., 1., 0.)) else {
            *e = saved;
            return 0;
        };
        publish(forces.into_iter().chain(k).chain(r))
    })
}

/// Output: `Kfactor K + Rfactor R + Mfactor M` for the stored state.
#[no_mangle]
pub extern "C" fn ancf_hexa9_krm(k_factor: f64, r_factor: f64, m_factor: f64) -> usize {
    use crate::ancf_core::Element;
    ELEMENT.with_borrow(|slot| {
        let Some(e) = slot.as_ref() else { return 0 };
        e.krm(k_factor, r_factor, m_factor).map_or(0, publish)
    })
}

/// Output: the generalised gravity force.
#[no_mangle]
pub extern "C" fn ancf_hexa9_gravity(gx: f64, gy: f64, gz: f64) -> usize {
    ELEMENT.with_borrow(|slot| {
        slot.as_ref()
            .map_or(0, |e| publish(e.gravity_forces([gx, gy, gz])))
    })
}

/// Input: the force and moment (6). Output: the generalised force (33) and the volume factor at `(u, v, w)`.
#[no_mangle]
pub extern "C" fn ancf_hexa9_load(u: f64, v: f64, w: f64) -> usize {
    let values = input();
    ELEMENT.with_borrow(|slot| {
        let Some(e) = slot.as_ref() else { return 0 };
        let Ok(f) = <[f64; 6]>::try_from(values.as_slice()) else {
            return 0;
        };
        e.load([u, v, w], &f).map_or(0, |(q, det)| {
            publish(q.into_iter().chain(std::iter::once(det)))
        })
    })
}

/// Output: the shape functions (11), then their derivatives with respect to x, y and z (11 each) at `(u, v, w)`.
#[no_mangle]
pub extern "C" fn ancf_hexa9_shape(u: f64, v: f64, w: f64) -> usize {
    ELEMENT.with_borrow(|slot| {
        let Some(e) = slot.as_ref() else { return 0 };
        e.shape([u, v, w]).map_or(0, |(n, nx, ny, nz)| {
            publish(n.into_iter().chain(nx).chain(ny).chain(nz))
        })
    })
}

/// Output: the density and the element dimensions (3).
#[no_mangle]
pub extern "C" fn ancf_hexa9_properties() -> usize {
    ELEMENT.with_borrow(|slot| {
        slot.as_ref().map_or(0, |e| {
            publish(std::iter::once(e.density()).chain(e.dimensions()))
        })
    })
}

/// Create an empty mesh with the given gravity; its nodes may have three or nine coordinates.
#[no_mangle]
pub extern "C" fn ancf_hexa9_mesh_new(gx: f64, gy: f64, gz: f64) -> bool {
    Mesh::new_mixed([gx, gy, gz]).is_ok_and(|m| {
        MESH.with_borrow_mut(|slot| *slot = Some(m));
        true
    })
}

/// Input: coordinates and velocities (3 or 9 each) and the applied force (3). Returns the node number, or -1.
#[no_mangle]
pub extern "C" fn ancf_hexa9_mesh_node(fixed: u32) -> i32 {
    let values = input();
    MESH.with_borrow_mut(|slot| {
        let Some(m) = slot.as_mut() else { return -1 };
        let Some(dofs) = values.len().checked_sub(3).map(|n| n / 2) else {
            return -1;
        };
        if values.len() != 2 * dofs + 3 {
            return -1;
        }
        let Ok(id) = m.add_node(&values[..dofs], &values[dofs..2 * dofs], fixed != 0) else {
            return -1;
        };
        if m.set_force(
            id,
            [values[2 * dofs], values[2 * dofs + 1], values[2 * dofs + 2]],
        )
        .is_err()
        {
            return -1;
        }
        id as i32
    })
}

/// Input: the 9 node numbers (eight corners, then the central node), then the 7 specification values and optionally
/// the formulation values of `ancf_hexa9_formulation`. The element is set up on the current coordinates of its nodes. Returns the element number, or a negative error number.
#[no_mangle]
pub extern "C" fn ancf_hexa9_mesh_element() -> i32 {
    let values = input();
    let mut data = values.as_slice();
    MESH.with_borrow_mut(|slot| {
        let Some(mesh) = slot.as_mut() else {
            return -code(Error::InvalidInput);
        };
        let Some(ids) = take(&mut data, 9) else {
            return -code(Error::InvalidInput);
        };
        let ids: Vec<usize> = ids.iter().map(|&v| v as usize).collect();
        // Optional formulation values (see the module notes) after the specification.
        let built = mesh
            .gather(&ids)
            .and_then(|reference| build(&reference, &mut data))
            .and_then(|e| match data {
                [] => Ok(e),
                rest => formulation(rest).map(|f| e.with_formulation(f)),
            });
        match built.and_then(|e| mesh.add_element(&ids, e)) {
            Ok(id) => id as i32,
            Err(e) => -code(e),
        }
    })
}

/// Run `step` on the mesh; `Mesh` restores the plastic state of its elements when a step fails.
fn advance(step: impl FnOnce(&mut Mesh) -> Result<(), Error>) -> bool {
    MESH.with_borrow_mut(|slot| slot.as_mut().is_some_and(|m| step(m).is_ok()))
}

/// One linear static step from the current state. A failure leaves the mesh unchanged.
#[no_mangle]
pub extern "C" fn ancf_hexa9_mesh_static() -> bool {
    advance(Mesh::solve_static_linear)
}

/// Replay the compiled linearized implicit Euler step (`set_compiled_quirks`), which damps a force with a damping
/// Jacobian twice: 1 on, 0 off (the default adds `dt R v`). False for another value or without a mesh, which keep
/// the setting.
#[no_mangle]
pub extern "C" fn ancf_hexa9_mesh_compiled_quirks(on: u32) -> bool {
    on <= 1
        && advance(|m| {
            m.set_compiled_quirks(on == 1);
            Ok(())
        })
}

/// One step of the linearized implicit Euler integrator. A failure leaves the mesh unchanged.
#[no_mangle]
pub extern "C" fn ancf_hexa9_mesh_step(dt: f64) -> bool {
    advance(|m| m.step_chrono_implicit(dt))
}

/// Input: the velocities (3 or 9). Sets the velocities of a node. Returns false on failure.
#[no_mangle]
pub extern "C" fn ancf_hexa9_mesh_velocity(id: usize) -> bool {
    let values = input();
    MESH.with_borrow_mut(|slot| {
        slot.as_mut()
            .is_some_and(|m| m.set_velocity(id, &values).is_ok())
    })
}

/// Output: time, then the coordinates and velocities of every node.
#[no_mangle]
pub extern "C" fn ancf_hexa9_mesh_state() -> usize {
    MESH.with_borrow(|slot| {
        let Some(m) = slot.as_ref() else { return 0 };
        let mut out = vec![m.time()];
        for id in 0..m.node_count() {
            if let Some((x, v)) = m.node(id) {
                out.extend_from_slice(x);
                out.extend_from_slice(v);
            }
        }
        publish(out)
    })
}
