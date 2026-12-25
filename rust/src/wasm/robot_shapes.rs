//! Text, material and contact values of the robot exports.
use super::geometry::{DATA, INPUT};
use crate::{physics::Material, robot::contact::ContactPair};

/// Puts `text` in the byte buffer that `surface_bytes` points to and returns its size, 0 without a text.
pub(super) fn publish_text(text: Option<String>) -> usize {
    let Some(text) = text else {
        return 0;
    };
    let size = text.len();
    INPUT.set(text.into_bytes());
    size
}

/// Contact material of a friction coefficient and a coefficient of restitution.
pub(super) fn contact_material(friction: f64, restitution: f64) -> Material {
    Material {
        friction: Some(friction),
        restitution: Some(restitution),
        ..Material::default()
    }
}

/// Puts four values for each pair in the output: the two body indices, the number of contacts and the smallest
/// distance. Returns the number of values, 0 without contacts and -1 without a result.
pub(super) fn publish_pairs(pairs: Option<Vec<ContactPair>>) -> i32 {
    let Some(pairs) = pairs else {
        return -1;
    };
    DATA.with_borrow_mut(|out| {
        out.clear();
        for p in &pairs {
            out.extend([p.first as f64, p.second as f64, p.count as f64, p.distance]);
        }
        out.len() as i32
    })
}
