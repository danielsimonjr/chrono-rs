//! WebAssembly access to the ANCF elements of `crate::ancf_core::solid`
//! (`ChElementShellANCF_3443`, `ChElementShellANCF_3833`, `ChElementBeamANCF_3243` and
//! `ChElementBeamANCF_3333` and `ChElementHexaANCF_3843`). One element and one mesh live in each instance.
//! Arrays cross the boundary as little-endian f64 values in the shared input
//! buffer; results are read from the shared output buffer. A count of zero
//! means the call failed and left the stored state unchanged.
//!
//! The element kind is the number in the Chrono class name. `method` is 0 for
//! the continuous-integration style of Chrono and 1 for pre-integration.
//!
//! A layer is described by 13 values: thickness, fibre angle, material kind
//! (0 isotropic from `E_x` and `nu_xy`, 1 orthotropic), density, three
//! moduli, three Poisson ratios and three shear moduli. The element
//! specification of the shell 3443 is `len_x`, `len_y`, the damping
//! coefficient, the midsurface offset and the layers; that of the shell 3833
//! is the same, where two zero lengths leave them unset. A beam has no layers: its
//! specification is the dimensions (`len_x`, `thickness_y`, `thickness_z` for the 3243, a zero
//! `len_x` leaves the length of the 3333 unset), the damping coefficient and the 14 values of the material (kind,
//! density, three moduli, three Poisson ratios, three shear moduli, the shear correction factors
//! `k1` and `k2` and the pairing of `D0`: 0 as documented, 1 as compiled in Chrono), so `layer_count` is zero. The brick 3843 has no layers either: its specification is
//! the three element lengths, the damping coefficient and the 11 values of its material (kind, density, three
//! moduli, three Poisson ratios and three shear moduli).
use super::ancf_shell::{code, input, layers, publish, take};
use crate::ancf_core::solid::{Mesh, Method, Slab, Solid};
use crate::ancf_core::Error;
use crate::beam_ancf::{MaterialBeamAncf, ShearPairing};
use crate::beam_ancf_3243;
use crate::beam_ancf_3333;
use crate::hexa_ancf::MaterialHexaAncf;
use crate::hexa_ancf_3843;
use crate::shell_ancf_3443;
use crate::shell_ancf_3833;
use std::cell::RefCell;

thread_local! {
    static ELEMENT: RefCell<Option<Solid>> = const { RefCell::new(None) };
    static MESH: RefCell<Option<Mesh>> = const { RefCell::new(None) };
}

const SHELL_3443: u32 = 3443;
const SHELL_3833: u32 = 3833;
const BEAM_3243: u32 = 3243;
const BEAM_3333: u32 = 3333;
const HEXA_3843: u32 = 3843;

fn method(code: u32) -> Result<Method, Error> {
    match code {
        0 => Ok(Method::ContInt),
        1 => Ok(Method::PreInt),
        _ => Err(Error::InvalidInput),
    }
}

fn build(
    kind: u32,
    method_code: u32,
    data: &mut &[f64],
    layer_count: usize,
    reference: &[f64],
) -> Result<Solid, Error> {
    let method = method(method_code)?;
    match kind {
        SHELL_3443 => {
            let head = take(data, 4).ok_or(Error::InvalidGeometry)?;
            let l = layers(data, layer_count)?;
            shell_3443(reference, head, &l, method)
        }
        SHELL_3833 => {
            let head = take(data, 4).ok_or(Error::InvalidGeometry)?;
            let l = layers(data, layer_count)?;
            let e = shell_ancf_3833::new(reference, &l, head[2], head[3], method)?;
            with_lengths(e, &head[..2])
        }
        BEAM_3243 => {
            let head = take(data, 4).ok_or(Error::InvalidGeometry)?;
            let material = beam_material(data)?;
            beam_ancf_3243::new(
                reference,
                [head[0], head[1], head[2]],
                &material,
                head[3],
                method,
            )
        }
        BEAM_3333 => {
            let head = take(data, 4).ok_or(Error::InvalidGeometry)?;
            let material = beam_material(data)?;
            let e = beam_ancf_3333::new(reference, [head[1], head[2]], &material, head[3], method)?;
            with_lengths(e, &head[..1])
        }
        HEXA_3843 => {
            let head = take(data, 4).ok_or(Error::InvalidGeometry)?;
            let material = hexa_material(data)?;
            hexa_ancf_3843::new(
                reference,
                [head[0], head[1], head[2]],
                &material,
                head[3],
                method,
            )
        }
        _ => Err(Error::InvalidInput),
    }
}

// Zero lengths stay unset, as in Chrono before SetDimensions.
fn with_lengths(e: Solid, lengths: &[f64]) -> Result<Solid, Error> {
    if lengths.iter().all(|l| *l == 0.) {
        return Ok(e);
    }
    e.with_lengths(lengths)
}

/// The brick material from 11 values: kind (0 isotropic from `E_x` and `nu_xy`, 1 orthotropic), density,
/// three moduli, three Poisson ratios and three shear moduli.
fn hexa_material(data: &mut &[f64]) -> Result<MaterialHexaAncf, Error> {
    let v = take(data, 11).ok_or(Error::InvalidMaterial)?;
    let built = if v[0] == 0. {
        MaterialHexaAncf::isotropic(v[1], v[2], v[5])
    } else if v[0] == 1. {
        MaterialHexaAncf::orthotropic(
            v[1],
            [v[2], v[3], v[4]],
            [v[5], v[6], v[7]],
            [v[8], v[9], v[10]],
        )
    } else {
        return Err(Error::InvalidMaterial);
    };
    built.map_err(|_| Error::InvalidMaterial)
}

/// The beam material from 14 values: kind (0 isotropic from `E_x` and `nu_xy`, 1 orthotropic), density,
/// three moduli, three Poisson ratios, three shear moduli, the shear correction factors and the pairing of
/// the factors in `D0` (0 as documented, 1 as compiled in Chrono).
fn beam_material(data: &mut &[f64]) -> Result<MaterialBeamAncf, Error> {
    let v = take(data, 14).ok_or(Error::InvalidMaterial)?;
    let pairing = match v[13] {
        0. => ShearPairing::Documented,
        1. => ShearPairing::Chrono,
        _ => return Err(Error::InvalidMaterial),
    };
    let material = if v[0] == 0. {
        MaterialBeamAncf::isotropic(v[1], v[2], v[5], v[11], v[12])
    } else if v[0] == 1. {
        MaterialBeamAncf::orthotropic(
            v[1],
            [v[2], v[3], v[4]],
            [v[5], v[6], v[7]],
            [v[8], v[9], v[10]],
            v[11],
            v[12],
        )
    } else {
        Err(Error::InvalidMaterial)
    };
    material.map(|m| m.with_shear_pairing(pairing))
}

fn shell_3443(
    reference: &[f64],
    head: &[f64],
    l: &[shell_ancf_3443::Layer],
    method: Method,
) -> Result<Solid, Error> {
    shell_ancf_3443::new(reference, head[0], head[1], l, head[2], head[3], method)
}

fn coordinates(kind: u32) -> usize {
    match kind {
        SHELL_3443 => 48,
        SHELL_3833 => 72,
        BEAM_3243 => 24,
        BEAM_3333 => 27,
        HEXA_3843 => 96,
        _ => 0,
    }
}

/// Create the current element. Input: the reference coordinates, then the element
/// specification. Returns zero or an error number.
#[no_mangle]
pub extern "C" fn ancf_solid_create(kind: u32, method: u32, layer_count: usize) -> i32 {
    let values = input();
    let mut data = values.as_slice();
    let Some(reference) = take(&mut data, coordinates(kind)).filter(|r| !r.is_empty()) else {
        return code(Error::InvalidGeometry);
    };
    match build(kind, method, &mut data, layer_count, reference) {
        Ok(element) => {
            ELEMENT.with_borrow_mut(|slot| *slot = Some(element));
            0
        }
        Err(e) => code(e),
    }
}

/// Input: coordinates and velocities. Evaluates and stores them. Output: the internal forces,
/// the stiffness, damping and mass matrices (row-major, `n x n` each).
#[no_mangle]
pub extern "C" fn ancf_solid_state() -> usize {
    let values = input();
    ELEMENT.with_borrow_mut(|slot| {
        let Some(e) = slot.as_mut() else { return 0 };
        let n = e.size();
        let (Some(x), Some(v)) = (values.get(..n), values.get(n..2 * n)) else {
            return 0;
        };
        let Ok(forces) = e.internal_forces(x, v) else {
            return 0;
        };
        let (Ok(k), Ok(r), Ok(m)) = (e.krm(1., 0., 0.), e.krm(0., 1., 0.), e.krm(0., 0., 1.))
        else {
            return 0;
        };
        publish(forces.into_iter().chain(k).chain(r).chain(m))
    })
}

/// Output: `Kfactor K + Rfactor R + Mfactor M` for the stored state.
#[no_mangle]
pub extern "C" fn ancf_solid_krm(k_factor: f64, r_factor: f64, m_factor: f64) -> usize {
    ELEMENT.with_borrow(|slot| {
        let Some(e) = slot.as_ref() else { return 0 };
        e.krm(k_factor, r_factor, m_factor).map_or(0, publish)
    })
}

/// Output: the generalised gravity force.
#[no_mangle]
pub extern "C" fn ancf_solid_gravity(gx: f64, gy: f64, gz: f64) -> usize {
    ELEMENT.with_borrow(|slot| {
        slot.as_ref()
            .map_or(0, |e| publish(e.gravity_forces([gx, gy, gz])))
    })
}

/// Output: the shape functions, then their derivatives with respect to `xi`, `eta` and `zeta`
/// (one block each), then the determinant of the reference Jacobian.
#[no_mangle]
pub extern "C" fn ancf_solid_shape(
    xi: f64,
    eta: f64,
    zeta: f64,
    thickness: f64,
    zoffset: f64,
) -> usize {
    ELEMENT.with_borrow(|slot| {
        let Some(e) = slot.as_ref() else { return 0 };
        let (sh, det) = e.shape_at(xi, eta, zeta, Slab { thickness, zoffset });
        let mut out = sh.s.clone();
        for dir in 0..3 {
            out.extend(sh.d.iter().map(|d| d[dir]));
        }
        out.push(det);
        publish(out)
    })
}

/// Input: the coordinates, then the force and moment (6). Output: the generalised force and the
/// area factor (`volume` zero) or the determinant of the Jacobian (`volume` non-zero).
#[no_mangle]
pub extern "C" fn ancf_solid_load(xi: f64, eta: f64, zeta: f64, volume: u32) -> usize {
    let values = input();
    ELEMENT.with_borrow(|slot| {
        let Some(e) = slot.as_ref() else { return 0 };
        let n = e.size();
        let (Some(x), Some(f)) = (
            values.get(..n),
            values
                .get(n..n + 6)
                .and_then(|s| <&[f64; 6]>::try_from(s).ok()),
        ) else {
            return 0;
        };
        e.load(x, [xi, eta, zeta], f, volume == 0)
            .map_or(0, |(q, det)| {
                publish(q.into_iter().chain(std::iter::once(det)))
            })
    })
}

/// Input: the coordinates, then the force and moment (6). Output: the generalised force of the line
/// form of the beams at `xi` and the length of the first column of the Jacobian.
#[no_mangle]
pub extern "C" fn ancf_solid_line_load(xi: f64) -> usize {
    let values = input();
    ELEMENT.with_borrow(|slot| {
        let Some(e) = slot.as_ref() else { return 0 };
        let n = e.size();
        let (Some(x), Some(f)) = (
            values.get(..n),
            values
                .get(n..n + 6)
                .and_then(|s| <&[f64; 6]>::try_from(s).ok()),
        ) else {
            return 0;
        };
        e.line_load(x, xi, f).map_or(0, |(q, det)| {
            publish(q.into_iter().chain(std::iter::once(det)))
        })
    })
}

/// Input: the coordinates. Output: the unit tangent of the axis at `xi`.
#[no_mangle]
pub extern "C" fn ancf_solid_tangent(xi: f64) -> usize {
    let values = input();
    ELEMENT.with_borrow(|slot| {
        slot.as_ref()
            .and_then(|e| e.tangent(&values, xi).ok())
            .map_or(0, publish)
    })
}

/// Input: the 14 values of a beam material (see the module description). Output: `D0` (6), `Dv`
/// (9, row-major), `E_eps` (36) and `E_eps_Nu` (36), both row-major.
#[no_mangle]
pub extern "C" fn ancf_beam_material() -> usize {
    let values = input();
    let mut data = values.as_slice();
    let Ok(m) = beam_material(&mut data) else {
        return 0;
    };
    let mut out = m.d0().to_vec();
    out.extend(m.dv().iter().flatten());
    out.extend(m.e_eps().iter().flatten());
    out.extend(m.e_eps_nu().iter().flatten());
    publish(out)
}

/// Input: the coordinates (or velocities). Output: the position (or velocity) of the point.
#[no_mangle]
pub extern "C" fn ancf_solid_point(xi: f64, eta: f64, zeta: f64) -> usize {
    let values = input();
    ELEMENT.with_borrow(|slot| {
        slot.as_ref()
            .and_then(|e| e.point(&values, xi, eta, zeta).ok())
            .map_or(0, publish)
    })
}

/// Input: the coordinates. Output: the unit normal at `(xi, eta)`.
#[no_mangle]
pub extern "C" fn ancf_solid_normal(xi: f64, eta: f64) -> usize {
    let values = input();
    ELEMENT.with_borrow(|slot| {
        slot.as_ref()
            .and_then(|e| e.normal(&values, xi, eta).ok())
            .map_or(0, publish)
    })
}

/// Input: the coordinates. Output: the Green-Lagrange strain tensor (9, row-major).
#[no_mangle]
pub extern "C" fn ancf_solid_strain(xi: f64, eta: f64, zeta: f64) -> usize {
    let values = input();
    ELEMENT.with_borrow(|slot| {
        slot.as_ref()
            .and_then(|e| e.green_lagrange(&values, xi, eta, zeta).ok())
            .map_or(0, publish)
    })
}

/// Input: the coordinates and velocities. Output: the second Piola-Kirchhoff stress tensor
/// of a section (9, row-major) and its von Mises stress.
#[no_mangle]
pub extern "C" fn ancf_solid_stress(section: usize, xi: f64, eta: f64, zeta: f64) -> usize {
    let values = input();
    ELEMENT.with_borrow(|slot| {
        let Some(e) = slot.as_ref() else { return 0 };
        let n = e.size();
        let (Some(x), Some(v)) = (values.get(..n), values.get(n..2 * n)) else {
            return 0;
        };
        let point = [xi, eta, zeta];
        let (Ok((s, _)), Ok(vm)) = (
            e.pk2_stress(x, v, section, point),
            e.von_mises(x, v, section, point),
        ) else {
            return 0;
        };
        publish(s.into_iter().chain(std::iter::once(vm)))
    })
}

fn section_op(e: &Solid, op: u32, point: [f64; 3], quirks: bool, data: &[f64]) -> Option<Vec<f64>> {
    let n = e.size();
    let vector = |i: usize| -> Option<[f64; 3]> { data.get(i..i + 3)?.try_into().ok() };
    let sized = |count: usize| (data.len() == count).then_some(());
    match op {
        0 => Some(e.dimensions().to_vec()),
        1 => Some(e.nodal_masses()),
        2 => {
            let (p, q) = e.section_frame(data, point).ok()?;
            Some(p.into_iter().chain([q.w, q.x, q.y, q.z]).collect())
        }
        3 => {
            sized(n + 6)?;
            let incoming = [vector(n)?, vector(n + 3)?];
            let x = &data[..n];
            let out = if quirks {
                e.clone()
                    .with_compiled_quirks(true)
                    .section_displacement(x, point, incoming)
            } else {
                e.section_displacement(x, point, incoming)
            };
            Some(out.ok()?.as_flattened().to_vec())
        }
        4 => sized(3).and_then(|()| Some(e.section_strain(vector(0)?).to_vec())),
        5 => sized(6).and_then(|()| {
            Some(
                e.section_force_torque(vector(0)?, vector(3)?)
                    .as_flattened()
                    .to_vec(),
            )
        }),
        _ => None,
    }
}

/// Section queries at `(xi, eta, zeta)`. `op` 0: the three dimensions. 1: the mass of every node. 2: position and
/// quaternion of the section; input: the coordinates. 3: displacement and rotation vector; input: the coordinates and
/// the six values that `compiled_quirks` returns unchanged. 4 and 5: the section strain (3) and the force and torque (6)
/// of the input, which the beams return unchanged.
#[no_mangle]
pub extern "C" fn ancf_solid_section(
    op: u32,
    xi: f64,
    eta: f64,
    zeta: f64,
    compiled_quirks: u32,
) -> usize {
    let values = input();
    ELEMENT.with_borrow(|slot| {
        slot.as_ref()
            .filter(|_| compiled_quirks <= 1)
            .and_then(|e| section_op(e, op, [xi, eta, zeta], compiled_quirks == 1, &values))
            .map_or(0, publish)
    })
}

/// Output: density, the number of sections, the number of coordinates and the method.
#[no_mangle]
pub extern "C" fn ancf_solid_properties() -> usize {
    ELEMENT.with_borrow(|slot| {
        slot.as_ref().map_or(0, |e| {
            publish([
                e.density(),
                e.section_count() as f64,
                e.size() as f64,
                f64::from(u8::from(e.method() == Method::PreInt)),
            ])
        })
    })
}

/// Create an empty mesh whose nodes have `node_dofs` coordinates and that feels the given gravity.
#[no_mangle]
pub extern "C" fn ancf_solid_mesh_new(node_dofs: usize, gx: f64, gy: f64, gz: f64) -> bool {
    Mesh::new(node_dofs, [gx, gy, gz]).is_ok_and(|m| {
        MESH.with_borrow_mut(|slot| *slot = Some(m));
        true
    })
}

/// Input: coordinates, velocities (`node_dofs` each) and the applied force (3). Returns the
/// node number, or -1.
#[no_mangle]
pub extern "C" fn ancf_solid_mesh_node(fixed: u32) -> i32 {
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

/// Input: the node numbers (`node_count`), then the element specification. The element is set up
/// on the current coordinates of its nodes. Returns the element number, or a negative error number.
#[no_mangle]
pub extern "C" fn ancf_solid_mesh_element(
    kind: u32,
    method: u32,
    layer_count: usize,
    node_count: usize,
) -> i32 {
    let values = input();
    let mut data = values.as_slice();
    MESH.with_borrow_mut(|slot| {
        let Some(mesh) = slot.as_mut() else {
            return -code(Error::InvalidInput);
        };
        let Some(ids) = take(&mut data, node_count) else {
            return -code(Error::InvalidInput);
        };
        let ids: Vec<usize> = ids.iter().map(|&v| v as usize).collect();
        let built = mesh
            .gather(&ids)
            .and_then(|reference| build(kind, method, &mut data, layer_count, &reference));
        match built.and_then(|e| mesh.add_element(&ids, e)) {
            Ok(id) => id as i32,
            Err(e) => -code(e),
        }
    })
}

/// One linear static step from the current state.
#[no_mangle]
pub extern "C" fn ancf_solid_mesh_static() -> bool {
    MESH.with_borrow_mut(|slot| {
        slot.as_mut()
            .is_some_and(|m| m.solve_static_linear().is_ok())
    })
}

/// Replay the compiled linearized implicit Euler step (`set_compiled_quirks`), which damps a force with a damping
/// Jacobian twice: 1 on, 0 off (the default adds `dt R v`). False for another value or without a mesh, which keep
/// the setting.
#[no_mangle]
pub extern "C" fn ancf_solid_mesh_compiled_quirks(on: u32) -> bool {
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
pub extern "C" fn ancf_solid_mesh_step(dt: f64) -> bool {
    MESH.with_borrow_mut(|slot| {
        slot.as_mut()
            .is_some_and(|m| m.step_chrono_implicit(dt).is_ok())
    })
}

/// Input: velocities. Sets the velocities of a node. Returns false on failure.
#[no_mangle]
pub extern "C" fn ancf_solid_mesh_velocity(id: usize) -> bool {
    let values = input();
    MESH.with_borrow_mut(|slot| {
        slot.as_mut()
            .is_some_and(|m| m.set_velocity(id, &values).is_ok())
    })
}

/// Output: time, then the coordinates and velocities of every node.
#[no_mangle]
pub extern "C" fn ancf_solid_mesh_state() -> usize {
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
