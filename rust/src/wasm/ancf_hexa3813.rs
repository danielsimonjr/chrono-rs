//! WebAssembly access to `ChElementHexaANCF_3813`, the eight-node brick with enhanced assumed strain
//! (`crate::hexa_ancf_3813`). One element and one mesh live in each instance. Arrays cross the boundary as
//! little-endian f64 values in the shared input buffer; results are read from the shared output buffer. A count of
//! zero means the call failed and left the stored state unchanged.
//!
//! The element specification is 11 values after the 24 reference coordinates: the element lengths along x, y and z,
//! Young's modulus, Poisson's ratio, the density, the stiffness-proportional Rayleigh coefficient, the stress law
//! (0 linear elastic, 1 Mooney-Rivlin) and the two Mooney-Rivlin coefficients.
use super::ancf_shell::{code, input, publish, take};
use crate::ancf_core::{Error, Mesh};
use crate::hexa::Material;
use crate::hexa_ancf_3813::{Hexa3813, JacobianType, Law};
use crate::tetra::Rayleigh;
use std::cell::RefCell;

thread_local! {
    static ELEMENT: RefCell<Option<Hexa3813>> = const { RefCell::new(None) };
    static MESH: RefCell<Option<Mesh<Hexa3813>>> = const { RefCell::new(None) };
}

/// Build an element from the reference coordinates and the specification values.
fn build(reference: &[f64], data: &mut &[f64]) -> Result<Hexa3813, Error> {
    let v = take(data, 10).ok_or(Error::InvalidGeometry)?;
    let material = Material::new(v[3], v[4], v[5])
        .and_then(|m| {
            m.with_damping(Rayleigh {
                alpha: 0.,
                beta: v[6],
            })
        })
        .map_err(|_| Error::InvalidMaterial)?;
    let law = match v[7] {
        0. => Law::LinearElastic,
        1. => Law::MooneyRivlin { c1: v[8], c2: v[9] },
        _ => return Err(Error::InvalidMaterial),
    };
    Hexa3813::new(reference, [v[0], v[1], v[2]], &material, law)
}

/// Create the current element. Input: the 24 reference coordinates, then the 10 specification values.
/// Returns zero or an error number.
#[no_mangle]
pub extern "C" fn ancf_hexa3813_create() -> i32 {
    let values = input();
    let mut data = values.as_slice();
    let Some(reference) = take(&mut data, 24) else {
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

/// Input: the 9 enhanced parameters. Stores them as the state of the element.
#[no_mangle]
pub extern "C" fn ancf_hexa3813_set_eas() -> bool {
    let values = input();
    ELEMENT.with_borrow_mut(|slot| {
        let Some(e) = slot.as_mut() else { return false };
        <[f64; 9]>::try_from(values.as_slice()).is_ok_and(|a| e.set_eas_parameters(a).is_ok())
    })
}

/// Input: coordinates and velocities (24 each). Evaluates and stores the state. Output: the internal forces (24),
/// the stiffness and damping matrices (576 each, row-major) and the enhanced parameters (9).
#[no_mangle]
pub extern "C" fn ancf_hexa3813_state() -> usize {
    let values = input();
    ELEMENT.with_borrow_mut(|slot| {
        let Some(e) = slot.as_mut() else { return 0 };
        let (Some(x), Some(v)) = (values.get(..24), values.get(24..48)) else {
            return 0;
        };
        let Ok(forces) = e.internal_forces(x, v) else {
            return 0;
        };
        let (Ok(k), Ok(r)) = (e.krm(1., 0., 0.), e.krm(0., 1., 0.)) else {
            return 0;
        };
        publish(
            forces
                .into_iter()
                .chain(k)
                .chain(r)
                .chain(e.eas_parameters()),
        )
    })
}

/// Output: `Kfactor K + Rfactor R + Mfactor M` for the stored state.
#[no_mangle]
pub extern "C" fn ancf_hexa3813_krm(k_factor: f64, r_factor: f64, m_factor: f64) -> usize {
    ELEMENT.with_borrow(|slot| {
        let Some(e) = slot.as_ref() else { return 0 };
        e.krm(k_factor, r_factor, m_factor).map_or(0, publish)
    })
}

/// Output: the generalised gravity force.
#[no_mangle]
pub extern "C" fn ancf_hexa3813_gravity(gx: f64, gy: f64, gz: f64) -> usize {
    ELEMENT.with_borrow(|slot| {
        slot.as_ref()
            .map_or(0, |e| publish(e.gravity_forces([gx, gy, gz])))
    })
}

/// Input: the force and moment (6). Output: the generalised force (24) and the volume factor at `(u, v, w)`.
#[no_mangle]
pub extern "C" fn ancf_hexa3813_load(u: f64, v: f64, w: f64) -> usize {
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

/// Output: the shape functions (8), then their derivatives with respect to x, y and z (8 each) at `(u, v, w)`.
#[no_mangle]
pub extern "C" fn ancf_hexa3813_shape(u: f64, v: f64, w: f64) -> usize {
    ELEMENT.with_borrow(|slot| {
        let Some(e) = slot.as_ref() else { return 0 };
        e.shape([u, v, w]).map_or(0, |(n, nx, ny, nz)| {
            publish(n.into_iter().chain(nx).chain(ny).chain(nz))
        })
    })
}

/// Set the element number and the treatment of the enhanced parameters: 0 iterates them, 1 evaluates the forces at the
/// stored ones.
#[no_mangle]
pub extern "C" fn ancf_hexa3813_options(number: i32, numerical: u32) -> bool {
    ELEMENT.with_borrow_mut(|slot| {
        let (Some(e), 0..=1) = (slot.as_mut(), numerical) else {
            return false;
        };
        e.set_number(number);
        e.set_jacobian_type(if numerical == 1 {
            JacobianType::Numerical
        } else {
            JacobianType::Analytical
        });
        true
    })
}

/// Input: the coordinates (24). Output: the internal forces (24) and the enhanced parameters (9) after the call. Unlike
/// `ancf_hexa3813_state` it needs no stiffness.
#[no_mangle]
pub extern "C" fn ancf_hexa3813_forces() -> usize {
    let values = input();
    ELEMENT.with_borrow_mut(|slot| {
        let Some(e) = slot.as_mut() else { return 0 };
        e.internal_forces(&values, &[0.; 24])
            .map_or(0, |f| publish(f.into_iter().chain(e.eas_parameters())))
    })
}

/// Output: the density, the enhanced parameters (9), the element number, the lengths (3) and the reference positions (24).
#[no_mangle]
pub extern "C" fn ancf_hexa3813_properties() -> usize {
    ELEMENT.with_borrow(|slot| {
        slot.as_ref().map_or(0, |e| {
            publish(
                std::iter::once(e.density())
                    .chain(e.eas_parameters())
                    .chain([f64::from(e.number())])
                    .chain(e.lengths())
                    .chain(e.initial_positions().into_iter().flatten()),
            )
        })
    })
}

/// Create an empty mesh with the given gravity.
#[no_mangle]
pub extern "C" fn ancf_hexa3813_mesh_new(gx: f64, gy: f64, gz: f64) -> bool {
    Mesh::new(3, [gx, gy, gz]).is_ok_and(|m| {
        MESH.with_borrow_mut(|slot| *slot = Some(m));
        true
    })
}

/// Input: coordinates (3), velocities (3) and the applied force (3). Returns the node number, or -1.
#[no_mangle]
pub extern "C" fn ancf_hexa3813_mesh_node(fixed: u32) -> i32 {
    let values = input();
    MESH.with_borrow_mut(|slot| {
        let Some(m) = slot.as_mut() else { return -1 };
        if values.len() != 9 {
            return -1;
        }
        let Ok(id) = m.add_node(&values[..3], &values[3..6], fixed != 0) else {
            return -1;
        };
        if m.set_force(id, [values[6], values[7], values[8]]).is_err() {
            return -1;
        }
        id as i32
    })
}

/// Input: the 8 node numbers, then the 10 specification values. The element is set up on the current
/// coordinates of its nodes. Returns the element number, or a negative error number.
#[no_mangle]
pub extern "C" fn ancf_hexa3813_mesh_element() -> i32 {
    let values = input();
    let mut data = values.as_slice();
    MESH.with_borrow_mut(|slot| {
        let Some(mesh) = slot.as_mut() else {
            return -code(Error::InvalidInput);
        };
        let Some(ids) = take(&mut data, 8) else {
            return -code(Error::InvalidInput);
        };
        let ids: Vec<usize> = ids.iter().map(|&v| v as usize).collect();
        let built = mesh
            .gather(&ids)
            .and_then(|reference| build(&reference, &mut data));
        match built.and_then(|e| mesh.add_element(&ids, e)) {
            Ok(id) => id as i32,
            Err(e) => -code(e),
        }
    })
}

/// One linear static step from the current state.
#[no_mangle]
pub extern "C" fn ancf_hexa3813_mesh_static() -> bool {
    MESH.with_borrow_mut(|slot| {
        slot.as_mut()
            .is_some_and(|m| m.solve_static_linear().is_ok())
    })
}

/// Replay the compiled linearized implicit Euler step (`set_compiled_quirks`), which damps a force with a damping
/// Jacobian twice: 1 on, 0 off (the default adds `dt R v`). False for another value or without a mesh, which keep
/// the setting.
#[no_mangle]
pub extern "C" fn ancf_hexa3813_mesh_compiled_quirks(on: u32) -> bool {
    on <= 1
        && MESH.with_borrow_mut(|slot| {
            slot.as_mut().is_some_and(|m| {
                m.set_compiled_quirks(on == 1);
                true
            })
        })
}

/// One step of the linearized implicit Euler integrator.
#[no_mangle]
pub extern "C" fn ancf_hexa3813_mesh_step(dt: f64) -> bool {
    MESH.with_borrow_mut(|slot| {
        slot.as_mut()
            .is_some_and(|m| m.step_chrono_implicit(dt).is_ok())
    })
}

/// Input: the velocity (3). Sets the velocity of a node. Returns false on failure.
#[no_mangle]
pub extern "C" fn ancf_hexa3813_mesh_velocity(id: usize) -> bool {
    let values = input();
    MESH.with_borrow_mut(|slot| {
        slot.as_mut()
            .is_some_and(|m| m.set_velocity(id, &values).is_ok())
    })
}

/// Output: time, then the coordinates and velocities of every node.
#[no_mangle]
pub extern "C" fn ancf_hexa3813_mesh_state() -> usize {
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
