//! Stateful bindings for a solver block: generic, body (own or shared mass), node or shaft.
use super::geometry::{DATA, INPUT};
use crate::variables::{BodyMass, Matrix3, SharedBodyMass, Variables};
use std::cell::RefCell;

thread_local! {
    static BLOCK:RefCell<Variables>=RefCell::new(Variables::default());
}

#[no_mangle]
pub extern "C" fn variables_new(dof: usize, diagonal: u32) -> bool {
    let result = match diagonal {
        0 => Variables::dense(dof),
        1 => Variables::diagonal(dof),
        _ => return false,
    };
    let Ok(block) = result else { return false };
    BLOCK.set(block);
    true
}

/// Replace the block by a new one of a kind: 0 ChVariablesBodyOwnMass, 1 ChVariablesBodySharedMass (with a new unit record),
/// 2 ChVariablesNode, 3 ChVariablesShaft.
#[no_mangle]
pub extern "C" fn variables_new_kind(kind: u32) -> bool {
    let block = match kind {
        0 => Variables::body(),
        1 => {
            let mut v = Variables::shared_body();
            let _ = v.set_shared_mass(SharedBodyMass::new(BodyMass::default()));
            v
        }
        2 => Variables::node(),
        3 => Variables::shaft(),
        _ => return false,
    };
    BLOCK.set(block);
    true
}

fn matrix(v: &[f64]) -> Option<Matrix3> {
    (v.len() == 9).then(|| [[v[0], v[1], v[2]], [v[3], v[4], v[5]], [v[6], v[7], v[8]]])
}

/// Read a field of the kind into DATA: 0 body mass, 1 body inertia (9), 2 body inverse inertia (9), 3 node mass, 4 shaft
/// inertia, 5 shaft inverse inertia, 6 shaft index (-1 for none), 7 user data (-1 for none), 8 the class (0 generic dense,
/// 1 generic diagonal, 2 own body, 3 shared body, 4 node, 5 shaft). Returns the count, 0 for a field of another kind.
#[no_mangle]
pub extern "C" fn variables_kind_get(field: u32) -> usize {
    BLOCK.with_borrow(|b| {
        let values: Vec<f64> = match field {
            0 => b.body_mass().into_iter().collect(),
            1 => b.body_inertia().map(|m| m.concat()).unwrap_or_default(),
            2 => b
                .body_inverse_inertia()
                .map(|m| m.concat())
                .unwrap_or_default(),
            3 => b.node_mass().into_iter().collect(),
            4 => b.shaft_inertia().into_iter().collect(),
            5 => b.shaft_inverse_inertia().into_iter().collect(),
            6 if b.shaft_inertia().is_some() => vec![b.shaft_index().map_or(-1., |i| i as f64)],
            7 => vec![b.user_data().map_or(-1., |t| t as f64)],
            8 => {
                let names = [
                    "ChVariablesGeneric",
                    "ChVariablesGenericDiagonalMass",
                    "ChVariablesBodyOwnMass",
                    "ChVariablesBodySharedMass",
                    "ChVariablesNode",
                    "ChVariablesShaft",
                ];
                vec![names.iter().position(|n| *n == b.class_name()).unwrap_or(0) as f64]
            }
            _ => vec![],
        };
        DATA.with_borrow_mut(|out| {
            *out = values;
            out.len()
        })
    })
}

/// Set a field of the kind from DATA: 0 body mass, 1 body inertia (9), 2 the shared record (mass, then inertia 9), 3 node
/// mass, 4 shaft inertia, 5 shaft index (a negative value for none), 6 user data (a negative value for none, at most 2^53).
/// A refused value leaves the block unchanged.
#[no_mangle]
pub extern "C" fn variables_kind_set(field: u32) -> bool {
    BLOCK.with_borrow_mut(|b| {
        DATA.with_borrow(|v| {
            let tag = |x: f64| -> Option<Option<u64>> {
                if x < 0. {
                    Some(None)
                } else if x.fract() == 0. && x <= 9_007_199_254_740_992. {
                    Some(Some(x as u64))
                } else {
                    None
                }
            };
            let single = (v.len() == 1).then(|| v[0]);
            match (field, single) {
                (0, Some(x)) => b.set_body_mass(x).is_ok(),
                (1, _) => matrix(v).is_some_and(|m| b.set_body_inertia(m).is_ok()),
                (2, _) if v.len() == 10 => {
                    let mut record = BodyMass::default();
                    let Some(m) = matrix(&v[1..]) else {
                        return false;
                    };
                    if record.set_mass(v[0]).is_err() || record.set_inertia(m).is_err() {
                        return false;
                    }
                    match b.shared_mass() {
                        Some(shared) => {
                            shared.set(record);
                            true
                        }
                        None => false,
                    }
                }
                (3, Some(x)) => b.set_node_mass(x).is_ok(),
                (4, Some(x)) => b.set_shaft_inertia(x).is_ok(),
                (5, Some(x)) => {
                    tag(x).is_some_and(|i| b.set_shaft_index(i.map(|i| i as usize)).is_ok())
                }
                (6, Some(x)) => tag(x).is_some_and(|t| b.set_user_data(t).is_ok()),
                _ => false,
            }
        })
    })
}

/// Encode the block into DATA for [variables_assign]: class (2 to 5 as in variables_kind_get), offset, disabled, user data
/// (-1 for none), state, force, then the mass data (body: mass, inertia 9; node: mass; shaft: inertia, inverse, index).
#[no_mangle]
pub extern "C" fn variables_snapshot() -> usize {
    let class = variables_kind_get(8);
    if class == 0 {
        return 0;
    }
    BLOCK.with_borrow(|b| {
        DATA.with_borrow_mut(|out| {
            let class = out[0];
            if class < 2. {
                return 0;
            }
            out.clear();
            out.extend([
                class,
                b.offset() as f64,
                f64::from(u8::from(b.is_disabled())),
                b.user_data().map_or(-1., |t| t as f64),
            ]);
            out.extend(b.state());
            out.extend(b.force());
            if let (Some(m), Some(j)) = (b.body_mass(), b.body_inertia()) {
                out.push(m);
                out.extend(j.concat());
            }
            out.extend(b.node_mass());
            if let (Some(j), Some(i)) = (b.shaft_inertia(), b.shaft_inverse_inertia()) {
                out.extend([j, i, b.shaft_index().map_or(-1., |i| i as f64)]);
            }
            out.len()
        })
    })
}

/// The `operator=` of the ChVariables classes: copy a block of [variables_snapshot] (of another instance) into this one,
/// with the shaft quirk of C++ when `compiled` is 1. A shared body gets a new record with the snapshot mass and inertia.
#[no_mangle]
pub extern "C" fn variables_assign(compiled: u32) -> bool {
    if compiled > 1 {
        return false;
    }
    let other = DATA.with_borrow(|v| -> Option<Variables> {
        let (&class, rest) = v.split_first()?;
        let mut other = match class {
            2. => Variables::body(),
            3. => {
                let mut b = Variables::shared_body();
                b.set_shared_mass(SharedBodyMass::new(BodyMass::default()))
                    .ok()?;
                b
            }
            4. => Variables::node(),
            5. => Variables::shaft(),
            _ => return None,
        };
        let n = other.dof();
        let extra = match class {
            2. | 3. => 10,
            4. => 1,
            _ => 3,
        };
        if rest.len() != 3 + 2 * n + extra || !rest.iter().all(|x| x.is_finite()) {
            return None;
        }
        let (head, tail) = rest.split_at(3);
        let offset = head[0];
        if offset < 0.
            || offset.fract() != 0.
            || offset > f64::from(u32::MAX)
            || !(head[1] == 0. || head[1] == 1.)
        {
            return None;
        }
        other.set_offset(offset as u32);
        other.set_disabled(head[1] == 1.);
        other.set_state(&tail[..n]).ok()?;
        other.set_force(&tail[n..2 * n]).ok()?;
        let data = &tail[2 * n..];
        match class {
            2. => {
                other.set_body_mass(data[0]).ok()?;
                other.set_body_inertia(matrix(&data[1..])?).ok()?;
            }
            3. => {
                let mut record = BodyMass::default();
                record.set_mass(data[0]).ok()?;
                record.set_inertia(matrix(&data[1..])?).ok()?;
                other.shared_mass()?.set(record);
            }
            4. => other.set_node_mass(data[0]).ok()?,
            _ => {
                other.set_shaft_inertia(data[0]).ok()?;
                if data[1] != 1. / data[0] {
                    return None;
                }
                let index = data[2];
                if index >= 0. {
                    if index.fract() != 0. || index > 9_007_199_254_740_992. {
                        return None;
                    }
                    other.set_shaft_index(Some(index as usize)).ok()?;
                }
            }
        }
        if head[2] >= 0. {
            if head[2].fract() != 0. || head[2] > 9_007_199_254_740_992. {
                return None;
            }
            other.set_user_data(Some(head[2] as u64)).ok()?;
        }
        Some(other)
    });
    let Some(other) = other else { return false };
    BLOCK.with_borrow_mut(|b| b.assign_from(&other, compiled == 1).is_ok())
}

/// The JSON archive of the shared record (ChSharedMassBody::ArchiveOut) under the name in INPUT (1 to 64 bytes). The text
/// replaces INPUT; returns its length, 0 when the block has no shared record.
#[no_mangle]
pub extern "C" fn variables_shared_archive() -> usize {
    INPUT.with_borrow_mut(|text| {
        let Ok(name) = std::str::from_utf8(text) else {
            return 0;
        };
        if !(1..=64).contains(&name.len()) {
            return 0;
        }
        let Some(json) = BLOCK.with_borrow(|b| b.shared_mass()?.get().archive_json(name)) else {
            return 0;
        };
        *text = json.into_bytes();
        text.len()
    })
}

/// ChSharedMassBody::ArchiveIn: INPUT holds the record name (1 to 64 bytes) of `name_len` bytes, then the JSON text.
#[no_mangle]
pub extern "C" fn variables_shared_read(name_len: usize) -> bool {
    INPUT.with_borrow(|bytes| {
        if !(1..=64).contains(&name_len) || bytes.len() <= name_len || bytes.len() > 4096 + 64 {
            return false;
        }
        let (Ok(name), Ok(text)) = (
            std::str::from_utf8(&bytes[..name_len]),
            std::str::from_utf8(&bytes[name_len..]),
        ) else {
            return false;
        };
        BLOCK.with_borrow(|b| {
            let Some(shared) = b.shared_mass() else {
                return false;
            };
            let mut record = shared.get();
            if record.read_archive(text, name).is_err() {
                return false;
            }
            shared.set(record);
            true
        })
    })
}

#[no_mangle]
pub extern "C" fn variables_offset() -> u32 {
    BLOCK.with_borrow(Variables::offset)
}

#[no_mangle]
pub extern "C" fn variables_set_offset(offset: u32) {
    BLOCK.with_borrow_mut(|b| b.set_offset(offset));
}

#[no_mangle]
pub extern "C" fn variables_disabled() -> bool {
    BLOCK.with_borrow(Variables::is_disabled)
}

#[no_mangle]
pub extern "C" fn variables_set_disabled(value: bool) {
    BLOCK.with_borrow_mut(|b| b.set_disabled(value));
}

#[no_mangle]
pub extern "C" fn variables_set(field: u32) -> bool {
    BLOCK.with_borrow_mut(|b| {
        DATA.with_borrow(|v| {
            match field {
                0 => b.set_state(v),
                1 => b.set_force(v),
                2 => b.set_mass(v),
                3 => b.set_inverse_mass(v),
                _ => return false,
            }
            .is_ok()
        })
    })
}

#[no_mangle]
pub extern "C" fn variables_get(field: u32) -> usize {
    BLOCK.with_borrow(|b| {
        DATA.with_borrow_mut(|out| {
            let v: std::borrow::Cow<[f64]> = match field {
                0 => b.state().into(),
                1 => b.force().into(),
                2 => b.mass_matrix(),
                3 => b.inverse_mass_matrix().unwrap_or_default(),
                _ => return 0,
            };
            out.clear();
            out.extend_from_slice(&v);
            out.len()
        })
    })
}

#[no_mangle]
pub extern "C" fn variables_product(kind: u32, result_len: usize, scale: f64) -> usize {
    BLOCK.with_borrow(|b| {
        DATA.with_borrow_mut(|data| {
            if kind == 0 {
                let Ok(result) = b.inverse_times(data) else {
                    return 0;
                };
                *data = result;
                return data.len();
            }
            let Some((dst, x)) = data.split_at_mut_checked(result_len) else {
                return 0;
            };
            let result = match kind {
                1 => b.add_mass_times(dst, x),
                2 => b.add_mass_times_into(dst, x, scale),
                3 if x.is_empty() => b.add_mass_diagonal_into(dst, scale),
                _ => return 0,
            };
            if result.is_ok() {
                result_len
            } else {
                0
            }
        })
    })
}

#[no_mangle]
pub extern "C" fn variables_archive() -> usize {
    INPUT.with_borrow_mut(|text| {
        let Some(json) = BLOCK.with_borrow(Variables::archive_json) else {
            return 0;
        };
        *text = json.into_bytes();
        text.len()
    })
}

#[no_mangle]
pub extern "C" fn variables_read() -> bool {
    INPUT.with_borrow(|text| {
        std::str::from_utf8(text)
            .is_ok_and(|s| BLOCK.with_borrow_mut(|b| b.read_archive(s).is_ok()))
    })
}
