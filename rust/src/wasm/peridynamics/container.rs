//! Counts, proximities, node removal and surfaces of the network.
use super::{view::write, MODEL};
use crate::{peridynamics::System, wasm::geometry::INPUT};

/// [System::checkpoint] of the network, for `checkpoint_save(5)`.
pub(in crate::wasm) fn save() -> Option<Vec<u8>> {
    // The bytes of an earlier save are dropped before the new ones exist.
    INPUT.take();
    MODEL.with_borrow(|slot| slot.as_ref()?.checkpoint())
}

/// Most bytes that a checkpoint and the network it replaces may take as
/// files together: both are in memory until the new one is accepted. The
/// largest network fits in an instance without another one.
const LOAD_LIMIT: usize = 40_000_000;

/// Replace the network by that of a checkpoint, for `checkpoint_load(5)`.
/// Returns the bond count, or -1 with the network unchanged for invalid
/// bytes or beyond [LOAD_LIMIT].
pub(in crate::wasm) fn load(bytes: &[u8]) -> i32 {
    let held = MODEL.with_borrow(|slot| slot.as_ref().map_or(0, System::checkpoint_bound));
    if bytes.len() > LOAD_LIMIT || held > LOAD_LIMIT - bytes.len() {
        return -1;
    }
    let Some(model) = System::from_checkpoint(bytes) else {
        return -1;
    };
    let count = model.bonds().len() as i32;
    MODEL.with(|slot| slot.replace(Some(model)));
    count
}

/// What a handle needs to read the network: nodes, bonds, parts (0 for a
/// network of one law), obstacles, and 0 or 1 each for implicit bonds, a
/// single linear elastic law and a single liquid law. Returns 7, or -1
/// without a network.
#[no_mangle]
pub extern "C" fn peri_info() -> i32 {
    MODEL.with_borrow(|slot| {
        let Some(model) = slot else {
            return -1;
        };
        let single = model.parts().is_empty();
        let values = [
            model.nodes().len(),
            model.bonds().len(),
            model.parts().len(),
            model.obstacles().len(),
            usize::from(model.is_implicit()),
            usize::from(single && !model.response().fields.is_empty()),
            usize::from(single && !model.response().liquid.is_empty()),
        ];
        write(7, values.into_iter().map(|v| v as f64))
    })
}

/// Most pairs that one call of [peri_proximities] returns.
const PAIR_PAGE: usize = 100_000;

/// [crate::peridynamics::System::counts]: nodes, coordinates, constraints,
/// unbroken bonds and proximities. Returns 5, or -1 without a network or for
/// more pairs than the search takes.
#[no_mangle]
pub extern "C" fn peri_counts() -> i32 {
    MODEL.with_borrow(|slot| {
        let Some(Ok(c)) = slot.as_ref().map(|m| m.counts()) else {
            return -1;
        };
        let values = [
            c.nodes,
            c.coordinates,
            c.constraints,
            c.bonds,
            c.proximities,
        ];
        write(5, values.into_iter().map(|v| v as f64))
    })
}

/// The pairs `start` to `start + count` of
/// [crate::peridynamics::System::proximities], two node indices each.
/// `count` is at most 100,000; `start` may lie past the end. Returns the
/// number of values, or -1 for invalid input.
#[no_mangle]
pub extern "C" fn peri_proximities(start: u32, count: u32) -> i32 {
    if count as usize > PAIR_PAGE {
        return -1;
    }
    MODEL.with_borrow(|slot| {
        let Some(Ok(pairs)) = slot.as_ref().map(|m| m.proximities()) else {
            return -1;
        };
        let start = (start as usize).min(pairs.len());
        let end = pairs.len().min(start.saturating_add(count as usize));
        let page = &pairs[start..end];
        write(
            2 * page.len(),
            page.iter().flat_map(|&(a, b)| [a as f64, b as f64]),
        )
    })
}

/// [crate::peridynamics::System::remove_node] with `quirks` 0 or 1. Returns
/// the bonds that are left, broken ones included, or -1 for invalid input
/// with the network unchanged.
#[no_mangle]
pub extern "C" fn peri_remove_node(part: u32, node: u32, quirks: u32) -> i32 {
    MODEL.with_borrow_mut(|slot| {
        let Some(model) = slot.as_mut().filter(|_| quirks <= 1) else {
            return -1;
        };
        match model.remove_node(part as usize, node as usize, quirks == 1) {
            Ok(()) => model.bonds().len() as i32,
            Err(_) => -1,
        }
    })
}

/// [crate::peridynamics::System::surfaces]: friction, restitution, cohesion
/// (N), damping, compliance and tangential compliance (m/N) per part.
/// Returns the number of values, 0 when every node has the material of
/// peri_contact, or -1 without a network.
#[no_mangle]
pub extern "C" fn peri_surface_state() -> i32 {
    MODEL.with_borrow(|slot| {
        let Some(model) = slot else {
            return -1;
        };
        let list = model.surfaces();
        write(
            6 * list.len(),
            list.iter().flat_map(|s| {
                [
                    s.friction.sliding_friction,
                    s.friction.restitution,
                    s.cohesion,
                    s.dampingf,
                    s.compliance,
                    s.compliance_t,
                ]
                .map(f64::from)
            }),
        )
    })
}
