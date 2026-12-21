use super::DATA;
use crate::{
    beam::ancf::{Cable, Node, Section},
    math::Vec3,
};
use std::cell::RefCell;

thread_local! {
 static CABLE:RefCell<Option<Cable>>=const{RefCell::new(None)};
}

fn create(data: &[f64]) -> Option<Cable> {
    let (&[diameter, density, young, damping], rest) = data.split_first_chunk::<4>()?;
    let (rows, []) = rest.as_chunks::<7>() else {
        return None;
    };
    if rows.len() > Cable::MAX_NODES {
        return None;
    }
    let mut nodes = Vec::with_capacity(rows.len());
    for &[x, y, z, u, v, w, fixed] in rows {
        if fixed != 0. && fixed != 1. {
            return None;
        }
        nodes.push(Node {
            position: Vec3::new(x, y, z),
            slope: Vec3::new(u, v, w),
            fixed: fixed == 1.,
        });
    }
    Cable::new(
        &nodes,
        Section {
            diameter,
            density,
            young,
            damping,
        },
    )
}

#[no_mangle]
pub extern "C" fn ancf_cable_init() -> bool {
    let Some(cable) = DATA.with_borrow(|data| create(data)) else {
        return false;
    };
    CABLE.with_borrow_mut(|slot| *slot = Some(cable));
    true
}

#[no_mangle]
pub extern "C" fn ancf_cable_step(dt: f64) -> bool {
    CABLE.with_borrow_mut(|slot| {
        let Some(cable) = slot else { return false };
        DATA.with_borrow(|data| {
            let Some((&[x, y, z], rest)) = data.split_first_chunk::<3>() else {
                return false;
            };
            let (rows, []) = rest.as_chunks::<3>() else {
                return false;
            };
            if !rows.is_empty() && rows.len() != cable.nodes().len() {
                return false;
            }
            let forces = rows
                .iter()
                .map(|&[x, y, z]| Vec3::new(x, y, z))
                .collect::<Vec<_>>();
            cable.step(dt, Vec3::new(x, y, z), &forces).is_some()
        })
    })
}

#[no_mangle]
pub extern "C" fn ancf_cable_state() -> usize {
    CABLE.with_borrow(|slot| {
        let Some(cable) = slot else { return 0 };
        DATA.with_borrow_mut(|data| {
            data.clear();
            data.push(cable.time());
            for n in cable.nodes() {
                for p in [
                    n.position,
                    n.slope,
                    n.velocity,
                    n.slope_rate,
                    n.reaction,
                    n.slope_reaction,
                ] {
                    data.extend([p.x, p.y, p.z]);
                }
            }
            data.len()
        })
    })
}
