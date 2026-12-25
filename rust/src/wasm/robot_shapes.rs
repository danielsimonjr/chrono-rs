//! Text results of the robot exports.
use super::geometry::INPUT;

/// Puts `text` in the byte buffer that `surface_bytes` points to and returns its size, 0 without a text.
pub(super) fn publish_text(text: Option<String>) -> usize {
    let Some(text) = text else {
        return 0;
    };
    let size = text.len();
    INPUT.set(text.into_bytes());
    size
}
