//! One NSC rigid-contact batch per instance. DATA input contacts are
//! depth, cohesion, three friction coefficients and four compliances.
use super::geometry::DATA;
use crate::multicore_contact::{Contact, ContactBatch, Mode};
use std::cell::RefCell;

thread_local! {
    static CONTACTS: RefCell<Option<ContactBatch>>=const{RefCell::new(None)};
}

fn mode(code: u32) -> Option<Mode> {
    match code {
        0 => Some(Mode::Normal),
        1 => Some(Mode::Sliding),
        2 => Some(Mode::Spinning),
        _ => None,
    }
}

/// Replace the batch on success. DATA receives bias followed by diagonal.
#[no_mangle]
pub extern "C" fn multicore_contacts(code: u32, dt: f64, alpha: f64, recovery_speed: f64) -> bool {
    let batch = DATA.with_borrow_mut(|data| {
        let (rows, tail) = data.as_chunks::<9>();
        if !tail.is_empty() || rows.len() > 65_536 {
            return None;
        }
        let mode = mode(code)?;
        let contacts = rows
            .iter()
            .map(
                |&[depth, cohesion, slide, roll, spin, n, t, r, s]| Contact {
                    depth,
                    cohesion,
                    friction: [slide, roll, spin],
                    compliance: [n, t, r, s],
                },
            )
            .collect();
        let batch = ContactBatch::new(mode, contacts, dt, alpha, recovery_speed)?;
        data.clear();
        data.extend_from_slice(batch.bias());
        data.extend_from_slice(batch.diagonal());
        Some(batch)
    });
    let Some(batch) = batch else {
        return false;
    };
    CONTACTS.set(Some(batch));
    true
}

/// DATA contains the full packed impulse vector on both input and output.
#[no_mangle]
pub extern "C" fn multicore_project(stage: u32) -> bool {
    let Some(stage) = mode(stage) else {
        return false;
    };
    CONTACTS.with_borrow(|slot| {
        let Some(batch) = slot else {
            return false;
        };
        DATA.with_borrow_mut(|data| {
            let Some(projected) = batch.project(stage, data, 1) else {
                return false;
            };
            *data = projected;
            true
        })
    })
}
