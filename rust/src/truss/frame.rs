//! Static ChLinkNodeFrameGeneric constraints on prescribed frames.
use crate::{
    fea::{Error, Mesh},
    math::{Frame, Vec3},
};

/// Attach a free XYZ node to selected axes of an attachment frame.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct FrameLink {
    pub node: usize,
    /// Absolute for prescribed frames, body-local for a movable body.
    pub frame: Frame,
    /// True locks the corresponding local X, Y or Z coordinate.
    pub axes: [bool; 3],
}

pub(super) struct FrameRow {
    pub link: usize,
    pub body: usize,
    pub node: usize,
    pub origin: Vec3,
    pub axis: Vec3,
    pub multiplier: f64,
}

impl FrameRow {
    pub fn build(
        mesh: &Mesh,
        frames: &[(usize, FrameLink)],
        body_count: usize,
        require_support: bool,
    ) -> Result<Vec<Self>, Error> {
        if frames.is_empty() && body_count == 0 {
            return Ok(Vec::new());
        }
        let mut used = std::collections::BTreeSet::new();
        let mut counts = vec![0; body_count];
        let mut rows = Vec::new();
        for (link, &(body, f)) in frames.iter().enumerate() {
            let node = mesh.node(f.node).ok_or(Error::InvalidNode)?;
            let q = f.frame.rotation;
            if (node.fixed && body_count == 0)
                || body >= body_count.max(1)
                || !used.insert((body, f.node))
                || !f.axes.contains(&true)
                || !f.frame.position.is_finite()
                || !q.is_finite()
                || q.norm() < f64::MIN_POSITIVE
            {
                return Err(Error::InvalidProjection);
            }

            let rotation = q.normalized();
            for (enabled, axis) in f.axes.into_iter().zip([Vec3::X, Vec3::Y, Vec3::Z]) {
                if enabled {
                    if body_count != 0 {
                        counts[body] += 1;
                    }
                    rows.push(Self {
                        body,
                        link,
                        node: f.node,
                        origin: f.frame.position,
                        axis: rotation.rotate(axis),
                        multiplier: 0.,
                    });
                }
            }
        }
        if require_support && counts.iter().any(|&n| n < 6) {
            return Err(Error::InvalidProjection);
        }
        Ok(rows)
    }
}
