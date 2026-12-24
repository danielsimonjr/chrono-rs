//! Checkpoint handle ownership and malformed upload checks for the native ABI.
#![cfg(not(target_arch = "wasm32"))]

use chrono_rs::native::*;

#[test]
fn save_freezes_state_and_import_consumes_bytes() {
    let world = chrono_rs_create(0., 0., -1., 50, 0.);
    assert_ne!(world, 0);
    assert_eq!(
        chrono_rs_body(world, 1., 0, 0., 0., 1., 1., 0., 0., 0., 1., 1., 1.),
        0
    );
    let transfer = chrono_rs_checkpoint_save(world);
    assert_ne!(transfer, 0);
    assert_eq!(chrono_rs_destroy(transfer), 0);
    assert_eq!(chrono_rs_step(world, 0.5), 1);
    assert_eq!(chrono_rs_motion(world, 0).time, 0.5);
    assert_eq!(chrono_rs_destroy(world), 1);
    assert_eq!(chrono_rs_checkpoint_save(world), 0);

    let size = chrono_rs_checkpoint_size(transfer);
    assert!(size > 16);
    let draft = chrono_rs_checkpoint_begin(size);
    let mut bytes = Vec::new();
    for i in (0..size).step_by(8) {
        let word = chrono_rs_checkpoint_word(transfer, i);
        bytes.extend(word.to_le_bytes());
        assert_eq!(chrono_rs_checkpoint_push(draft, i, word), 1);
    }
    assert_eq!(&bytes[..12], b"CHRS\x01\0\0\0RIGD");
    assert!(bytes[size as usize..].iter().all(|&b| b == 0));
    assert_eq!(chrono_rs_checkpoint_size(draft), size);
    chrono_rs_checkpoint_drop(transfer);
    assert_eq!(chrono_rs_checkpoint_word(transfer, 0), 0);
    let restored = chrono_rs_checkpoint_restore(draft);
    assert_ne!(restored, 0);
    assert_ne!(restored, world);
    assert_eq!(chrono_rs_checkpoint_restore(draft), 0);
    chrono_rs_checkpoint_drop(draft);
    let motion = chrono_rs_motion(restored, 0);
    assert_eq!((motion.time, motion.z), (0., 1.));
    assert_eq!(chrono_rs_destroy(restored), 1);
}

#[test]
fn enforce_offsets_padding_sizes_and_invalid_handle_lifetimes() {
    for size in [0, 15, 64 * 1024 * 1024 + 1, u32::MAX] {
        assert_eq!(chrono_rs_checkpoint_begin(size), 0);
    }
    let draft = chrono_rs_checkpoint_begin(17);
    assert_eq!(chrono_rs_checkpoint_push(draft, 8, 1), 0);
    assert_eq!(chrono_rs_checkpoint_push(draft, 0, 1), 1);
    assert_eq!(chrono_rs_checkpoint_push(draft, 0, 0), 0);
    assert_eq!(chrono_rs_checkpoint_size(draft), 0);
    assert_eq!(chrono_rs_checkpoint_word(draft, 0), 0);
    assert_eq!(chrono_rs_checkpoint_push(draft, 8, 0), 1);
    assert_eq!(chrono_rs_checkpoint_push(draft, 16, 256), 0);
    assert_eq!(chrono_rs_checkpoint_push(draft, 16, 255), 1);
    assert_eq!(chrono_rs_checkpoint_push(draft, 17, 0), 0);
    assert_eq!(chrono_rs_checkpoint_word(draft, 16), 255);
    assert_eq!(chrono_rs_checkpoint_word(draft, 1), 0);
    assert_eq!(chrono_rs_checkpoint_word(draft, 24), 0);
    assert_eq!(chrono_rs_checkpoint_restore(draft), 0);
    assert_eq!(chrono_rs_checkpoint_size(draft), 0);

    let partial = chrono_rs_checkpoint_begin(64 * 1024 * 1024);
    assert_eq!(chrono_rs_checkpoint_restore(partial), 0);
    assert_eq!(chrono_rs_checkpoint_push(partial, 0, 1), 0);
}
