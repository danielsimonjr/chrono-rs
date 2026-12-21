//! Portable CHRS/RIGD checkpoint exchange without borrowing caller memory.
//! A save captures one committed state under the world's lock. Restoring
//! creates a fresh handle, so existing readers cannot see the clock rewind.
use super::{register_world, with_world, System, REGISTRY};

const MAX_BYTES: usize = 64 * 1024 * 1024;

pub(super) struct Transfer {
    size: usize,
    data: Vec<u8>,
}

fn transfer(size: usize, data: Vec<u8>) -> u32 {
    if !(16..=MAX_BYTES).contains(&size) {
        return 0;
    }
    let Ok(mut registry) = REGISTRY.lock() else {
        return 0;
    };
    let Some(id) = registry.last.checked_add(1) else {
        return 0;
    };
    registry.last = id;
    registry.transfers.insert(id, Transfer { size, data });
    id
}

/// Freeze a world as a portable snapshot (64 MiB limit). Drop the returned
/// transfer after copying it, even if copying fails. Zero denotes failure.
#[no_mangle]
pub extern "C" fn chrono_rs_checkpoint_save(world: u32) -> u32 {
    let Some(data) = with_world(world, |system| system.checkpoint()) else {
        return 0;
    };
    transfer(data.len(), data)
}

/// Begin a bounded sequential import. No declared-size allocation up front.
#[no_mangle]
pub extern "C" fn chrono_rs_checkpoint_begin(size: u32) -> u32 {
    transfer(size as usize, Vec::new())
}

/// Return the number of bytes in a complete transfer, or zero if unavailable.
#[no_mangle]
pub extern "C" fn chrono_rs_checkpoint_size(id: u32) -> u32 {
    REGISTRY
        .lock()
        .ok()
        .and_then(|registry| {
            let t = registry.transfers.get(&id)?;
            (t.data.len() == t.size).then_some(t.size as u32)
        })
        .unwrap_or(0)
}

/// Read an aligned word at the supplied byte offset, little endian. The last
/// word is zero padded. An invalid read returns zero.
#[no_mangle]
pub extern "C" fn chrono_rs_checkpoint_word(id: u32, offset: u32) -> u64 {
    REGISTRY
        .lock()
        .ok()
        .and_then(|registry| {
            let t = registry.transfers.get(&id)?;
            if t.data.len() != t.size || !offset.is_multiple_of(8) {
                return None;
            }
            let rest = t.data.get(offset as usize..)?;
            let n = rest.len().min(8);
            let mut word = [0; 8];
            word[..n].copy_from_slice(&rest[..n]);
            Some(u64::from_le_bytes(word))
        })
        .unwrap_or(0)
}

/// Append one little-endian word. Offsets start at byte zero and advance by
/// eight. Only the last word can have padding, which must be zero.
#[no_mangle]
pub extern "C" fn chrono_rs_checkpoint_push(id: u32, offset: u32, word: u64) -> i32 {
    let Ok(mut registry) = REGISTRY.lock() else {
        return 0;
    };
    let Some(t) = registry.transfers.get_mut(&id) else {
        return 0;
    };
    let n = (t.size - t.data.len()).min(8);
    let bytes = word.to_le_bytes();
    if n == 0
        || t.data.len() != offset as usize
        || bytes[n..].iter().any(|&b| b != 0)
        || t.data.try_reserve(n).is_err()
    {
        return 0;
    }
    t.data.extend_from_slice(&bytes[..n]);
    1
}

/// Consume a transfer, returning an independent world or zero for incomplete
/// or invalid bytes. Decoding runs outside the registry lock.
#[no_mangle]
pub extern "C" fn chrono_rs_checkpoint_restore(id: u32) -> u32 {
    let Some(t) = REGISTRY
        .lock()
        .ok()
        .and_then(|mut r| r.transfers.remove(&id))
    else {
        return 0;
    };
    if t.data.len() != t.size {
        return 0;
    }
    System::from_checkpoint(&t.data).map_or(0, register_world)
}

/// Discard a transfer. Safe to call after restore, including on failure.
#[no_mangle]
pub extern "C" fn chrono_rs_checkpoint_drop(id: u32) {
    if let Ok(mut registry) = REGISTRY.lock() {
        registry.transfers.remove(&id);
    }
}
