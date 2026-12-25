//! WebAssembly access to the spring-damper of `crate::spring`.
use super::geometry::{DATA, INPUT};
use crate::{math::Vec3, spring::Spring};
use std::cell::RefCell;

thread_local! {
    static SPRING: RefCell<Option<Spring>> = const { RefCell::new(None) };
}

fn input() -> Vec<f64> {
    INPUT.with_borrow(|bytes| {
        bytes
            .as_chunks::<8>()
            .0
            .iter()
            .map(|c| f64::from_le_bytes(*c))
            .collect()
    })
}

fn pair(values: &[f64]) -> [Vec3; 2] {
    [
        Vec3::new(values[0], values[1], values[2]),
        Vec3::new(values[3], values[4], values[5]),
    ]
}

/// Input: the two reference positions. Returns false and keeps the previous
/// spring when a coefficient or position is invalid.
#[no_mangle]
pub extern "C" fn spring_create(stiffness: f64, damping: f64) -> bool {
    let values = input();
    if values.len() != 6 {
        return false;
    }
    let Ok(spring) = Spring::new(pair(&values), stiffness, damping) else {
        return false;
    };
    SPRING.with_borrow_mut(|slot| *slot = Some(spring));
    true
}

/// Input: positions then velocities. Output: current force, the two node
/// forces and the 6 x 6 KRM matrix. Zero means the call failed.
#[no_mangle]
pub extern "C" fn spring_evaluate(kfactor: f64, rfactor: f64, mfactor: f64) -> usize {
    let values = input();
    if values.len() != 12 {
        return 0;
    }
    let (positions, velocities) = (pair(&values[..6]), pair(&values[6..]));
    let result = SPRING.with_borrow(|slot| {
        let spring = slot.as_ref()?;
        let force = spring.current_force(positions, velocities).ok()?;
        let forces = spring.internal_forces(positions, velocities).ok()?;
        let h = spring.krm(positions, kfactor, rfactor, mfactor).ok()?;
        let mut out = vec![force];
        out.extend(forces.iter().flat_map(|f| [f.x, f.y, f.z]));
        out.extend(h.iter().flatten());
        Some(out)
    });
    match result {
        Some(out) => DATA.with_borrow_mut(|data| {
            data.clear();
            data.extend(out);
            data.len()
        }),
        None => 0,
    }
}

/// `GetSpringCoefficient`, `GetDampingCoefficient` and `GetNode(0..1)` (the
/// reference positions): 8 values. Zero before a spring exists.
#[no_mangle]
pub extern "C" fn spring_properties() -> usize {
    let Some(out) = SPRING.with_borrow(|slot| {
        let s = slot.as_ref()?;
        let (a, b) = (s.node(0)?, s.node(1)?);
        Some([s.stiffness(), s.damping(), a.x, a.y, a.z, b.x, b.y, b.z])
    }) else {
        return 0;
    };
    DATA.with_borrow_mut(|data| {
        data.clear();
        data.extend(out);
        data.len()
    })
}
