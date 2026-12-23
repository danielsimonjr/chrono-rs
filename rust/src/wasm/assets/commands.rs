//! Custom command texts of ChBlender for the next Blender export. INPUT is a
//! stream of NUL-terminated UTF-8 texts: the assets script, then for each
//! frame the frame data followed by one command text per body (empty means
//! none). The next export consumes the stored texts, whether it succeeds.
use super::super::geometry::INPUT;
use crate::{assets::MAX_COMMAND_BYTES, color::Color};
use std::cell::RefCell;

/// Largest INPUT that visual_blender_commands accepts, in bytes.
pub(super) const MAX_TEXT_BYTES: usize = 4 * 1024 * 1024;

pub(super) struct Commands {
    text: String,
    frames: usize,
    bodies: usize,
    pub background: Color,
    pub compiled_quirks: bool,
}

thread_local! {
    static PENDING: RefCell<Option<Commands>> = const { RefCell::new(None) };
}

impl Commands {
    /// The assets script and an iterator over the frames.
    pub fn split(&self) -> (&str, Frames<'_>) {
        let mut parts = self.text.split_terminator('\0');
        let script = parts.next().unwrap_or_default();
        (
            script,
            Frames {
                parts,
                bodies: self.bodies,
            },
        )
    }

    pub fn fits(&self, frames: usize, bodies: usize) -> bool {
        self.frames == frames && self.bodies == bodies
    }
}

pub(super) struct Frames<'a> {
    parts: std::str::SplitTerminator<'a, char>,
    bodies: usize,
}

impl<'a> Frames<'a> {
    /// The frame data and the command texts of the next frame.
    pub fn next(&mut self) -> Option<(&'a str, impl Iterator<Item = &'a str> + '_)> {
        let data = self.parts.next()?;
        Some((data, self.parts.by_ref().take(self.bodies)))
    }
}

pub(super) fn take() -> Option<Commands> {
    PENDING.take()
}

/// Store the texts for the next Blender export of FRAMES frames with BODIES
/// bodies. Each text holds at most MAX_COMMAND_BYTES and INPUT at most 4 MiB.
/// FRAMES zero clears the stored texts. Colour components are in [0, 1];
/// COMPILED_QUIRKS is 0 or 1. A rejected call keeps the stored texts.
#[no_mangle]
pub extern "C" fn visual_blender_commands(
    frames: usize,
    bodies: usize,
    r: f64,
    g: f64,
    b: f64,
    compiled_quirks: u32,
) -> bool {
    if frames == 0 {
        PENDING.take();
        return true;
    }
    let commands = INPUT.with_borrow(|bytes| {
        if bytes.len() > MAX_TEXT_BYTES
            || frames > 1_000_000
            || bodies > crate::assets::VisualModel::MAX_ITEMS
            || ![r, g, b].iter().all(|v| (0.0..=1.0).contains(v))
            || compiled_quirks > 1
        {
            return None;
        }
        // Each text needs its terminator, so the count is bounded by the size.
        let expected = frames.checked_mul(bodies + 1)?.checked_add(1)?;
        if expected > bytes.len() || bytes.last() != Some(&0) {
            return None;
        }
        let text = std::str::from_utf8(bytes).ok()?;
        let mut count = 0;
        for part in text.split_terminator('\0') {
            count += 1;
            if part.len() > MAX_COMMAND_BYTES {
                return None;
            }
        }
        (count == expected).then(|| Commands {
            text: text.to_owned(),
            frames,
            bodies,
            background: Color::new(r as f32, g as f32, b as f32),
            compiled_quirks: compiled_quirks == 1,
        })
    });
    let Some(commands) = commands else {
        return false;
    };
    PENDING.set(Some(commands));
    true
}
