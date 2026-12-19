//! Condense one frame at a time in the instance's scratch frame. The final
//! assembly uses the same eigensolve and time integration as a single frame.
use super::{set_matrices, Frame, DATA, FRAME};
use crate::{assembly::Assembly, cms::Component};
use std::cell::RefCell;

#[derive(Default)]
struct Parts {
    pending: Vec<(Component, Vec<usize>)>,
    sizes: Vec<usize>,
    system: Option<Assembly>,
}
thread_local! {
    static PARTS:RefCell<Parts>=RefCell::new(Parts::default());
}

pub(super) fn input_size() -> usize {
    PARTS.with_borrow(|p| p.sizes.iter().sum())
}

fn indices(values: &[f64]) -> Option<Vec<usize>> {
    values
        .iter()
        .map(|&v| {
            let i = v as usize;
            (i < crate::dense::MAX_DOF && v == i as f64).then_some(i)
        })
        .collect()
}

#[no_mangle]
pub extern "C" fn component_add(retain: usize) -> bool {
    FRAME.with_borrow_mut(|f| {
        let n = f.mass.len().isqrt();
        let part = DATA.with_borrow(|data| {
            if data.is_empty() || data.len() % 2 != 0 {
                return None;
            }
            let (local, global) = data.split_at(data.len() / 2);
            let component = Component::new(&f.stiffness, &f.mass, &indices(local)?, retain).ok()?;
            Some((component, indices(global)?))
        });
        let Some(part) = part else { return false };
        PARTS.with_borrow_mut(|p| {
            p.sizes.push(n);
            p.pending.push(part);
        });
        *f = Frame::default();
        true
    })
}

#[no_mangle]
pub extern "C" fn component_join(count: usize) -> usize {
    PARTS.with_borrow_mut(|p| {
        let Ok(system) = Assembly::new(std::mem::take(&mut p.pending)) else {
            return 0;
        };
        let (k, m) = system.matrices();
        let n = FRAME.with_borrow_mut(|f| set_matrices(f, k, m, count));
        if n != 0 {
            p.system = Some(system)
        }
        n
    })
}

#[no_mangle]
pub extern "C" fn component_transform(expand: bool) -> usize {
    PARTS.with_borrow(|p| {
        let Some(system) = &p.system else { return 0 };
        DATA.with_borrow_mut(|data| {
            if expand {
                let Ok(parts) = system.expand(data) else {
                    return 0;
                };
                *data = parts.into_iter().flatten().collect();
            } else {
                if data.len() != p.sizes.iter().sum::<usize>() {
                    return 0;
                }
                let mut remaining = data.as_slice();
                let mut loads = Vec::with_capacity(p.sizes.len());
                for &size in &p.sizes {
                    let (load, tail) = remaining.split_at(size);
                    loads.push(load.to_vec());
                    remaining = tail;
                }
                let Ok(force) = system.project_load(&loads) else {
                    return 0;
                };
                *data = force;
            }
            data.len()
        })
    })
}
