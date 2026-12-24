//! Local mate frames supplied independently of which bodies are visible.
use super::{checked_frame, pose, scene::point_ok, BlenderExport, Frame, VisualModel};
use std::fmt::Write;

/// The two owner IDs and owner-local frames of a ChLinkMateGeneric.
/// Use local frames relative to the supplied poses (typically body REF).
#[derive(Clone, Copy, Debug)]
pub struct BlenderLink {
    pub bodies: [usize; 2],
    pub anchors: [Frame; 2],
}

impl BlenderExport {
    /// Replace all link overlays for subsequent frames, or clear with an empty
    /// slice. The size is in metres. Removing an owner from the render list
    /// hides that owner but does not remove its links.
    pub fn set_link_frames(&mut self, links: &[BlenderLink], size: f64) -> bool {
        if links.len() > VisualModel::MAX_ITEMS || size <= 0. || !(size as f32).is_normal() {
            return false;
        }
        let mut checked = Vec::with_capacity(links.len());
        for mut link in links.iter().copied() {
            for (owner, anchor) in link.bodies.into_iter().zip(&mut link.anchors) {
                let Some(frame) = checked_frame(*anchor) else {
                    return false;
                };
                if owner >= self.children.len() || !point_ok(frame.position) {
                    return false;
                }
                *anchor = frame;
            }
            checked.push(link);
        }
        self.links = checked;
        self.link_size = size;
        true
    }

    pub(super) fn write_links(&self, text: &mut String, poses: &[Frame]) -> Option<()> {
        // Use the configured length directly. The reference assets script
        // defines singular link variables, yet state scripts read plurals.
        for (i, link) in self.links.iter().enumerate() {
            for (side, owner) in link.bodies.into_iter().enumerate() {
                let frame = self.body_pose(poses[owner])? * link.anchors[side];
                if !point_ok(frame.position) {
                    return None;
                }
                text.push_str("link_axes = make_chrono_csys(");
                pose(text, frame)?;
                let suffix = ["A", "B"][side];
                writeln!(
                    text,
                    ",None,{:?})\n\
                    link_axes.name = 'link_{}{i}_frame_{suffix}'\n\
                    chrono_frame_objects.objects.link(link_axes)",
                    self.link_size, self.namespace
                )
                .ok()?;
                if text.len() > Self::MAX_BYTES {
                    return None;
                }
            }
        }
        Some(())
    }
}
