//! One cached pair of material matrices per imported mesh. The caller owns
//! the previous field, so it can branch or retry a failed transient step.
use super::{read_faces, text, DATA, MODEL};
use crate::{
    diffusion,
    field::{CapacityMode, Field},
};
use std::cell::RefCell;

struct Cache {
    coefficient: f64,
    capacity: f64,
    mode: CapacityMode,
    field: Field,
}

thread_local! {
    static CACHE:RefCell<Option<Cache>> = const {RefCell::new(None)};
}

pub(super) fn clear() {
    CACHE.with(|slot| slot.replace(None));
}

#[no_mangle]
pub extern "C" fn mesh_flux(flux: f64) -> i32 {
    surface_flux(|mesh, data| {
        if mesh.quadratic.is_empty() {
            mesh.surface_flux(&read_faces(data)?, flux)
        } else {
            mesh.quadratic_surface_flux(&read_faces(data)?, flux)
        }
    })
}

#[no_mangle]
pub extern "C" fn mesh_directional_flux(x: f64, y: f64, z: f64) -> i32 {
    let flux = crate::math::Vec3::new(x, y, z);
    surface_flux(|mesh, data| {
        if mesh.quadratic.is_empty() {
            mesh.directional_flux(&read_faces(data)?, flux)
        } else {
            mesh.quadratic_directional_flux(&read_faces(data)?, flux)
        }
    })
}

fn surface_flux(
    assemble: impl FnOnce(&super::MeshData, &[f64]) -> Result<Vec<f64>, super::Error>,
) -> i32 {
    MODEL.with_borrow(|mesh| {
        DATA.with_borrow_mut(|data| match assemble(mesh, data) {
            Ok(load) => {
                *data = load;
                data.len() as i32
            }
            Err(e) => -text(e.to_string()),
        })
    })
}

#[no_mangle]
pub extern "C" fn field_volume_sources() -> i32 {
    field_operator(diffusion::volume_sources)
}

#[no_mangle]
pub extern "C" fn field_boundary_heat_flow(conductivity: f64) -> i32 {
    field_operator(|mesh, values| diffusion::boundary_heat_flow(mesh, values, conductivity))
}

fn field_operator(
    apply: impl FnOnce(&super::MeshData, &[f64]) -> Result<Vec<f64>, crate::linear::LinearError>,
) -> i32 {
    MODEL.with_borrow(|mesh| {
        DATA.with_borrow_mut(|data| match apply(mesh, data) {
            Ok(out) => {
                *data = out;
                data.len() as i32
            }
            Err(e) => -text(format!("field integration failed: {e:?}")),
        })
    })
}

#[no_mangle]
pub extern "C" fn field_solve(
    coefficient: f64,
    capacity: f64,
    dt: f64,
    tolerance: f64,
    iterations: usize,
) -> i32 {
    solve(coefficient, capacity, dt, tolerance, iterations, None)
}

/// Append stored heat to the original field_solve result. Keep the
/// original output layout for existing raw ABI callers.
#[no_mangle]
pub extern "C" fn field_thermal(
    coefficient: f64,
    capacity: f64,
    dt: f64,
    tolerance: f64,
    iterations: usize,
    lumped: u32,
) -> i32 {
    let mode = match lumped {
        0 => CapacityMode::Consistent,
        1 => CapacityMode::Lumped,
        _ => return -text("unknown capacity mode".into()),
    };
    solve(coefficient, capacity, dt, tolerance, iterations, Some(mode))
}

fn solve(
    coefficient: f64,
    capacity: f64,
    dt: f64,
    tolerance: f64,
    iterations: usize,
    thermal: Option<CapacityMode>,
) -> i32 {
    let mode = thermal.unwrap_or_default();
    MODEL.with_borrow(|mesh| {
        CACHE.with_borrow_mut(|cache| {
            DATA.with_borrow_mut(|data| {
                let n = mesh.points.len();
                if n == 0 || data.len() != n * if dt == 0. { 3 } else { 4 } {
                    return -text("invalid field vector length".into());
                }
                if !cache.as_ref().is_some_and(|c| {
                    c.coefficient == coefficient && c.capacity == capacity && c.mode == mode
                }) {
                    let field = match Field::with_capacity_mode(mesh, coefficient, capacity, mode) {
                        Ok(field) => field,
                        Err(e) => return -text(format!("field assembly failed: {e:?}")),
                    };
                    *cache = Some(Cache {
                        coefficient,
                        capacity,
                        mode,
                        field,
                    });
                }
                let mut fixed = Vec::with_capacity(n);
                for i in 0..n {
                    fixed.push(match data[i] {
                        0. => None,
                        1. => Some(data[n + i]),
                        _ => return -text("invalid constraint flag".into()),
                    });
                }
                let previous = (dt != 0.).then_some((&data[3 * n..], dt));
                let field = &cache.as_ref().unwrap().field;
                let solved =
                    field.solve(&fixed, &data[2 * n..3 * n], previous, tolerance, iterations);
                match solved {
                    Ok(solution) => {
                        data.clear();
                        data.push(solution.energy);
                        data.extend(solution.values);
                        data.extend(solution.reactions);
                        if thermal.is_some() {
                            match field.thermal_energy(&data[1..=n]) {
                                Ok(heat) => data.push(heat),
                                Err(e) => return -text(format!("thermal energy failed: {e:?}")),
                            }
                        }
                        data.len() as i32
                    }
                    Err(e) => -text(format!("field solve failed: {e:?}")),
                }
            })
        })
    })
}

/// Evaluate each cell at the same reference position, in mesh order.
#[no_mangle]
pub extern "C" fn field_gradients(a: f64, b: f64, c: f64, d: f64) -> i32 {
    MODEL.with_borrow(|mesh| {
        DATA.with_borrow_mut(|data| {
            let cells = mesh.tetrahedra.len() + mesh.quadratic.len();
            let mut out = Vec::with_capacity(3 * cells);
            for i in 0..cells {
                match diffusion::gradient(mesh, data, i, [a, b, c, d]) {
                    Ok(g) => out.extend([g.x, g.y, g.z]),
                    Err(e) => return -text(format!("field gradient at cell {i} failed: {e:?}")),
                }
            }
            *data = out;
            data.len() as i32
        })
    })
}

#[no_mangle]
pub extern "C" fn field_vtk(scale: f64) -> i32 {
    use super::{Error, INPUT};
    let result = MODEL.with_borrow(|mesh| {
        DATA.with_borrow(|values| {
            INPUT.with_borrow(|bytes| {
                let (scalar, vector) = std::str::from_utf8(bytes)
                    .ok()
                    .and_then(|s| s.split_once('\0'))
                    .ok_or(Error::new(0, "invalid field names"))?;
                mesh.field_vtk(values, scalar, vector, scale)
            })
        })
    });
    match result {
        Ok(s) => text(s),
        Err(e) => -text(e.to_string()),
    }
}

/// INPUT holds NUL-separated electrode names. DATA starts with one voltage
/// per electrode and returns energy, charges in input order, nodal potential,
/// nodal reaction, then electric field triples in element order.
#[no_mangle]
pub extern "C" fn field_electrostatics(
    permittivity: f64,
    tolerance: f64,
    iterations: usize,
) -> i32 {
    use crate::{field::electrostatics, linear::LinearError};
    let result = super::INPUT.with_borrow(|bytes| {
        let names = std::str::from_utf8(bytes).map_err(|_| LinearError::InvalidInput)?;
        DATA.with_borrow_mut(|data| {
            if data.is_empty() || names.split('\0').count() != data.len() {
                return Err(LinearError::InvalidInput);
            }
            let electrodes: Vec<_> = names.split('\0').zip(data.iter().copied()).collect();
            let solution = MODEL.with_borrow(|mesh| {
                electrostatics(mesh, permittivity, &electrodes, tolerance, iterations)
            })?;
            data.clear();
            data.push(solution.energy);
            data.extend(electrodes.iter().map(|&(name, _)| solution.charges[name]));
            data.extend(solution.values);
            data.extend(solution.reactions);
            for e in solution.electric_field {
                data.extend([e.x, e.y, e.z]);
            }
            Ok(data.len() as i32)
        })
    });
    result.unwrap_or_else(|e| -text(format!("electrostatic solve failed: {e:?}")))
}
