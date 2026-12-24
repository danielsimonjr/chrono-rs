use super::geometry::{index, DATA};
use crate::{
    math::Vec3,
    thermal::{HeatBalance, ThermalMesh},
};
use std::cell::RefCell;

thread_local! {
    static HEAT: RefCell<ThermalMesh> = RefCell::new(ThermalMesh::default());
}

#[no_mangle]
pub extern "C" fn heat_node(x: f64, y: f64, z: f64, t: f64, fixed: bool) -> i32 {
    HEAT.with_borrow_mut(|m| {
        m.add_node(Vec3::new(x, y, z), t, fixed)
            .map_or(-1, |i| i as i32)
    })
}

#[no_mangle]
pub extern "C" fn heat_tetra(
    a: usize,
    b: usize,
    c: usize,
    d: usize,
    k: f64,
    rho: f64,
    cp: f64,
) -> i32 {
    HEAT.with_borrow_mut(|m| {
        m.add_tetra([a, b, c, d], k, rho, cp)
            .map_or(-1, |i| i as i32)
    })
}

#[no_mangle]
pub extern "C" fn heat_power(id: usize, power: f64) -> bool {
    HEAT.with_borrow_mut(|m| m.set_power(id, power).is_ok())
}

#[no_mangle]
pub extern "C" fn heat_steady() -> bool {
    HEAT.with_borrow_mut(|m| m.solve_steady().is_ok())
}

#[no_mangle]
pub extern "C" fn heat_step(dt: f64) -> bool {
    HEAT.with_borrow_mut(|m| m.step(dt).is_ok())
}

#[no_mangle]
pub extern "C" fn temperature(id: usize) -> f64 {
    HEAT.with_borrow(|m| m.temperature(id).unwrap_or(f64::NAN))
}

#[no_mangle]
pub extern "C" fn heat_flux(id: usize, i: usize) -> f64 {
    HEAT.with_borrow(|m| {
        m.heat_flux(id)
            .and_then(|v| [v.x, v.y, v.z].get(i).copied())
            .unwrap_or(f64::NAN)
    })
}

#[no_mangle]
pub extern "C" fn heat_step_direct(dt: f64) -> bool {
    HEAT.with_borrow_mut(|m| m.step_direct(dt).is_ok())
}

#[no_mangle]
pub extern "C" fn heat_set_fixed(id: usize, fixed: bool) -> bool {
    HEAT.with_borrow_mut(|m| m.set_fixed(id, fixed).is_ok())
}

#[no_mangle]
pub extern "C" fn heat_is_fixed(id: usize) -> i32 {
    HEAT.with_borrow(|m| m.is_fixed(id).map_or(-1, i32::from))
}

#[no_mangle]
pub extern "C" fn heat_energy() -> f64 {
    HEAT.with_borrow(|m| m.thermal_energy().unwrap_or(f64::NAN))
}

// Read (node, endpoint temperature) pairs from the shared f64 buffer.
// On success replace it with one energy, N rates and N heat reactions.
#[no_mangle]
pub extern "C" fn heat_step_prescribed(dt: f64, direct: bool) -> usize {
    DATA.with_borrow_mut(|data| {
        let (pairs, []) = data.as_chunks::<2>() else {
            return 0;
        };
        let mut prescribed = Vec::with_capacity(pairs.len());
        for &[id, temp] in pairs {
            let Some(node) = index(id) else { return 0 };
            prescribed.push((node, temp));
        }
        let result = HEAT.with_borrow_mut(|m| {
            if direct {
                m.step_direct_prescribed(dt, &prescribed)
            } else {
                m.step_prescribed(dt, &prescribed)
            }
        });
        let Ok(balance) = result else { return 0 };
        data.clear();
        put_balance(data, balance)
    })
}

fn put_balance(data: &mut Vec<f64>, balance: HeatBalance) -> usize {
    data.push(balance.thermal_energy);
    data.extend(balance.rates);
    data.extend(balance.reactions);
    data.len()
}

#[no_mangle]
pub extern "C" fn heat_curve(id: usize, clear: bool) -> bool {
    HEAT.with_borrow_mut(|mesh| {
        if clear {
            return mesh.set_conductivity_curve(id, None).is_ok();
        }
        DATA.with_borrow(|data| {
            let (pairs, []) = data.as_chunks::<2>() else {
                return false;
            };
            let points: Vec<_> = pairs.iter().map(|&[t, k]| (t, k)).collect();
            mesh.set_conductivity_curve(id, Some(&points)).is_ok()
        })
    })
}

#[no_mangle]
pub extern "C" fn heat_flux_samples(id: usize) -> usize {
    let Some(samples) = HEAT.with_borrow(|m| m.heat_flux_samples(id)) else {
        return 0;
    };
    DATA.with_borrow_mut(|data| {
        data.clear();
        for q in samples {
            data.extend([q.x, q.y, q.z]);
        }
        data.len()
    })
}

#[no_mangle]
pub extern "C" fn heat_step_implicit(dt: f64, max_iterations: usize, tolerance: f64) -> usize {
    let Ok(result) = HEAT.with_borrow_mut(|m| m.step_implicit(dt, max_iterations, tolerance))
    else {
        return 0;
    };
    DATA.with_borrow_mut(|data| {
        data.clear();
        data.extend([result.iterations as f64, result.residual]);
        put_balance(data, result.balance)
    })
}

#[no_mangle]
pub extern "C" fn heat_set_rate(node: usize, value: f64) -> bool {
    HEAT.with_borrow_mut(|m| m.set_temperature_rate(node, value).is_ok())
}

#[no_mangle]
pub extern "C" fn heat_rate(node: usize) -> f64 {
    HEAT.with_borrow(|m| m.temperature_rate(node).unwrap_or(f64::NAN))
}

#[no_mangle]
pub extern "C" fn heat_set_material(id: usize, k: f64, rho: f64, cp: f64) -> bool {
    HEAT.with_borrow_mut(|m| m.set_material(id, k, rho, cp).is_ok())
}

#[no_mangle]
pub extern "C" fn heat_add_point_power(id: usize, u: f64, v: f64, w: f64, watts: f64) -> bool {
    HEAT.with_borrow_mut(|m| m.add_point_power(id, Vec3::new(u, v, w), watts).is_ok())
}

fn element_output(
    id: usize,
    fill: impl FnOnce(crate::thermal::ThermalElement, &mut Vec<f64>) -> Option<()>,
) -> usize {
    let Ok(element) = HEAT.with_borrow(|m| m.element(id)) else {
        return 0;
    };
    DATA.with_borrow_mut(|data| {
        data.clear();
        if fill(element, data).is_some() {
            data.len()
        } else {
            0
        }
    })
}

#[no_mangle]
pub extern "C" fn heat_element(id: usize) -> usize {
    element_output(id, |e, data| {
        data.extend(e.nodes.map(|n| n as f64));
        data.extend(e.active.map(f64::from));
        data.extend(e.offsets.map(|i| i as f64));
        data.extend(e.temperatures);
        data.extend(e.rates);
        data.extend([
            e.volume,
            e.conductivity,
            e.density,
            e.specific_heat,
            e.nodal_capacity,
        ]);
        data.extend([e.gradient.x, e.gradient.y, e.gradient.z]);
        for v in e.gradients {
            data.extend([v.x, v.y, v.z]);
        }
        data.extend(e.stiffness.into_iter().flatten());
        data.extend(e.internal);
        Some(())
    })
}

#[no_mangle]
pub extern "C" fn heat_element_krm(id: usize, k: f64, r: f64, m: f64) -> usize {
    element_output(id, |e, data| {
        data.extend(e.krm(k, r, m).ok()?.into_iter().flatten());
        Some(())
    })
}

#[no_mangle]
pub extern "C" fn heat_element_load(id: usize, u: f64, v: f64, w: f64, value: f64) -> usize {
    element_output(id, |e, data| {
        let result = e.load(Vec3::new(u, v, w), value).ok()?;
        data.extend(result.shape);
        data.extend(result.powers);
        data.extend([result.det_j, result.temperature]);
        Some(())
    })
}

#[no_mangle]
pub extern "C" fn heat_element_increment(id: usize, a: f64, b: f64, c: f64, d: f64) -> usize {
    element_output(id, |e, data| {
        data.extend(e.increment([a, b, c, d]).ok()?);
        Some(())
    })
}

#[no_mangle]
pub extern "C" fn heat_element_rotation(id: usize) -> usize {
    let Some(points) = DATA.with_borrow(|data| {
        let rows: &[[f64; 3]; 4] = data.as_chunks::<3>().0.try_into().ok()?;
        (data.len() == 12).then(|| rows.map(|[x, y, z]| Vec3::new(x, y, z)))
    }) else {
        return 0;
    };
    element_output(id, |e, data| {
        for column in e.rotation(points).ok()? {
            data.extend([column.x, column.y, column.z]);
        }
        Some(())
    })
}
