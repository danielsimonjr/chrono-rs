//! ADMM snapshots are local to one Wasm instance. INPUT starts with a
//! u32 key per bilateral row, then (u32 id, N.xyz, U.xyz, V.xyz) per contact.
//! All entries use the same little-endian f64 format as the projected solver.
use super::geometry::{index, DATA, INPUT};
use crate::dense::MAX_DOF;
use crate::math::Vec3;
use crate::solver::{AdmmContactKey, AdmmRowKeys, AdmmWarmStart};
use std::cell::RefCell;

thread_local! {
    static PREVIOUS: RefCell<Option<AdmmWarmStart>> = const { RefCell::new(None) };
}

fn transfer(n: usize, joints: usize, contacts: usize, capture: bool) -> Option<i32> {
    if !(1..=100_000).contains(&n) || joints > MAX_DOF || contacts > (MAX_DOF - joints) / 3 {
        return None;
    }
    let m = joints + 3 * contacts;
    let count = joints + 10 * contacts + if capture { n + m } else { 0 };
    INPUT.with_borrow(|input| {
        if input.len() != 8 * count {
            return None;
        }
        let mut words = input
            .as_chunks::<8>()
            .0
            .iter()
            .map(|b| f64::from_le_bytes(*b));
        let key = |value| index(value).map(|id| id as u32);
        let bilateral: Vec<_> = words
            .by_ref()
            .take(joints)
            .map(key)
            .collect::<Option<_>>()?;
        let mut points = Vec::with_capacity(contacts);
        for _ in 0..contacts {
            let id = key(words.next()?)?;
            let mut basis = [Vec3::ZERO; 3];
            for axis in &mut basis {
                *axis = Vec3::new(words.next()?, words.next()?, words.next()?);
            }
            points.push(AdmmContactKey { id, basis });
        }
        let keys = AdmmRowKeys {
            bilateral: &bilateral,
            contacts: &points,
        };
        if capture {
            let velocity: Vec<_> = words.by_ref().take(n).collect();
            let lambda: Vec<_> = words.collect();
            let next = AdmmWarmStart::from_impulses(keys, &lambda, &velocity).ok()?;
            PREVIOUS.with_borrow_mut(|previous| *previous = Some(next));
            return Some(1);
        }
        PREVIOUS.with_borrow(|previous| {
            let Some(snapshot) = previous else {
                keys.validate().ok()?;
                return Some(0);
            };
            if snapshot.velocity().len() != n {
                return None;
            }
            let seed = snapshot.remap(keys).ok()?;
            DATA.with_borrow_mut(|data| {
                data.clear();
                data.extend_from_slice(snapshot.velocity());
                data.extend_from_slice(&seed);
            });
            Some((n + m) as i32)
        })
    })
}

/// Check keys and return 0 for a cold start. Otherwise DATA contains
/// n stored velocities followed by m remapped impulses. Errors return -1.
#[no_mangle]
pub extern "C" fn admm_warm_prepare(n: usize, joints: usize, contacts: usize) -> i32 {
    transfer(n, joints, contacts, false).unwrap_or(-1)
}

/// INPUT appends n velocities then m solved impulses to the row keys.
/// Replace the snapshot only if the complete input is valid.
#[no_mangle]
pub extern "C" fn admm_warm_capture(n: usize, joints: usize, contacts: usize) -> i32 {
    transfer(n, joints, contacts, true).unwrap_or(-1)
}

#[no_mangle]
pub extern "C" fn admm_warm_reset() {
    PREVIOUS.with_borrow_mut(|previous| *previous = None);
}
