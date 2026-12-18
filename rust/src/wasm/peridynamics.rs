//! One bond network per Wasm instance. All particle and bond data cross the
//! ABI in the shared f64 buffer. Negative results indicate failure.
use super::geometry::DATA;
use crate::{
    math::Vec3,
    peridynamics::{Material, Node, System},
};
use std::cell::RefCell;

thread_local! {
    static MODEL: RefCell<Option<System>> = const {RefCell::new(None)};
}

fn xyz(values: &[f64]) -> Vec3 {
    Vec3::new(values[0], values[1], values[2])
}

/// Read [x, y, z, vx, vy, vz, volume, fixed] per node. Install a new
/// network only after its entire reference bond set has been constructed.
#[no_mangle]
pub extern "C" fn peri_new(
    young: f64,
    density: f64,
    horizon: f64,
    damping: f64,
    max_stretch: f64,
    gx: f64,
    gy: f64,
    gz: f64,
) -> i32 {
    let material = Material {
        young,
        density,
        damping,
        max_stretch,
    };
    let gravity = Vec3::new(gx, gy, gz);
    let model = DATA.with_borrow(|data| {
        if data.is_empty() || data.len() > 8 * 100_000 || !data.len().is_multiple_of(8) {
            return None;
        }
        let mut nodes = Vec::new();
        nodes.try_reserve_exact(data.len() / 8).ok()?;
        for row in data.chunks_exact(8) {
            let fixed = match row[7] {
                0. => false,
                1. => true,
                _ => return None,
            };
            nodes.push(Node {
                position: xyz(row),
                velocity: xyz(&row[3..]),
                volume: row[6],
                fixed,
                boundary: false,
            });
        }
        System::new(nodes, material, horizon, gravity).ok()
    });
    let Some(model) = model else {
        return -1;
    };
    let count = model.bonds().len() as i32;
    MODEL.with(|slot| slot.replace(Some(model)));
    count
}

/// Read one external XYZ load per node, or an empty buffer for no loads.
/// Return the number of bonds broken by this step.
#[no_mangle]
pub extern "C" fn peri_step(dt: f64) -> i32 {
    MODEL.with_borrow_mut(|slot| {
        let Some(model) = slot else {
            return -1;
        };
        DATA.with_borrow(|data| {
            if !data.is_empty() && data.len() != 3 * model.nodes().len() {
                return -1;
            }
            let loads: Vec<_> = data.chunks_exact(3).map(xyz).collect();
            model.step(dt, &loads).map_or(-1, |count| count as i32)
        })
    })
}

/// Write time, stored elastic energy and pending fracture count, then
/// ten values per node and four per bond in the original index order.
#[no_mangle]
pub extern "C" fn peri_state() -> i32 {
    MODEL.with_borrow(|slot| {
        let Some(model) = slot else {
            return -1;
        };
        let response = model.response();
        DATA.with_borrow_mut(|out| {
            let size = 3 + 10 * model.nodes().len() + 4 * model.bonds().len();
            if out
                .try_reserve_exact(size.saturating_sub(out.len()))
                .is_err()
            {
                return -1;
            }
            out.clear();
            out.extend([
                model.time(),
                response.elastic_energy,
                response.fractures.len() as f64,
            ]);
            for (node, force) in model.nodes().iter().zip(response.forces.iter().copied()) {
                for v in [node.position, node.velocity, force] {
                    out.extend([v.x, v.y, v.z]);
                }
                out.push(u8::from(node.boundary) as f64);
            }
            for bond in model.bonds() {
                out.extend([
                    bond.a as f64,
                    bond.b as f64,
                    bond.rest,
                    u8::from(bond.broken) as f64,
                ]);
            }
            out.len() as i32
        })
    })
}
