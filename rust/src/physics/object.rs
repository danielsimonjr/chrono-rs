//! `ChObj` from src/chrono/physics/ChObject.h: the identity, name and tag that every Chrono object carries. Each
//! [super::Body] holds one, and [super::System::search_body] and [super::System::search_body_id] port
//! `ChAssembly::SearchBody` and `SearchBodyID`.
//!
//! The C++ naming rules: a process-wide identifier counter starting at 1 (one per Wasm instance), the default name
//! `_obj_<identifier>`, the default tag -1, and a copy that takes a new identifier, keeps the name and resets the tag.
//! `ChObj::ChTime` of an item in a system is the time of the system after each update, [super::System::time]; the
//! `UpdateFlags` of `ChObj::Update` select only the refresh of visual models, which the Rust system does not hold.

use core::sync::atomic::{AtomicU32, Ordering};
use std::borrow::Cow;

static UID: AtomicU32 = AtomicU32::new(0);

/// Longest name, in bytes, that [ObjectInfo::set_name] accepts.
pub const MAX_NAME: usize = 4096;

/// `ChObj` without its visual model, cameras and time stamp.
#[derive(Debug)]
pub struct ObjectInfo {
    identifier: u32,
    tag: i32,
    name: Name,
}

/// A name that was set, or a default name `_obj_<identifier>` formatted when read: of this object, or of the
/// object that this one copies.
#[derive(Clone, Debug)]
enum Name {
    Own,
    Copied(u32),
    Set(Box<str>),
}

impl Default for ObjectInfo {
    fn default() -> Self {
        Self::new()
    }
}

impl ObjectInfo {
    /// `ChObj()`: the next identifier, tag -1 and the default name.
    pub fn new() -> Self {
        Self {
            identifier: Self::generate_identifier(),
            tag: -1,
            name: Name::Own,
        }
    }

    /// `ChObj::GenerateUniqueIdentifier`.
    fn generate_identifier() -> u32 {
        UID.fetch_add(1, Ordering::Relaxed).wrapping_add(1)
    }

    /// `ChObj(const ChObj&)`: a new identifier, tag -1, and the name of the source. A default name stays the name
    /// of the source identifier, as the C++ copies the string.
    pub fn duplicate(&self) -> Self {
        Self {
            identifier: Self::generate_identifier(),
            tag: -1,
            name: match &self.name {
                Name::Own => Name::Copied(self.identifier),
                name => name.clone(),
            },
        }
    }

    /// The same object: the state snapshots of a system keep the identity of their items.
    pub(crate) fn snapshot(&self) -> Self {
        Self {
            identifier: self.identifier,
            tag: self.tag,
            name: self.name.clone(),
        }
    }

    /// `GetIdentifier`.
    pub fn identifier(&self) -> u32 {
        self.identifier
    }

    /// `GetTag`.
    pub fn tag(&self) -> i32 {
        self.tag
    }

    /// `SetTag`.
    pub fn set_tag(&mut self, tag: i32) {
        self.tag = tag;
    }

    /// `GetName`.
    pub fn name(&self) -> Cow<'_, str> {
        match &self.name {
            Name::Set(name) => Cow::Borrowed(name),
            Name::Own => Cow::Owned(format!("_obj_{}", self.identifier)),
            Name::Copied(source) => Cow::Owned(format!("_obj_{source}")),
        }
    }

    /// Whether the name was set. Checkpoints store only such names: a restored body is a new object, which takes
    /// its own default name, also where it copied the default name of another body.
    pub(crate) fn has_name(&self) -> bool {
        matches!(self.name, Name::Set(_))
    }

    /// `SetName`. A name longer than [MAX_NAME] bytes is rejected and the old one kept.
    pub fn set_name(&mut self, name: &str) -> bool {
        if name.len() > MAX_NAME {
            return false;
        }
        self.name = Name::Set(name.into());
        true
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn copies_take_a_new_identity_and_reset_the_tag() {
        let mut a = ObjectInfo::new();
        assert_eq!(a.name(), format!("_obj_{}", a.identifier()));
        assert_eq!(a.tag(), -1);
        let default = a.duplicate();
        assert_eq!(default.name(), format!("_obj_{}", a.identifier()));
        a.set_tag(7);
        assert!(a.set_name("arm"));
        let b = a.duplicate();
        assert_ne!(b.identifier(), a.identifier());
        assert_eq!((b.tag(), b.name()), (-1, "arm".into()));
        let c = a.snapshot();
        assert_eq!(
            (c.identifier(), c.tag(), c.name()),
            (a.identifier(), 7, "arm".into())
        );
        assert!(!a.set_name(&"x".repeat(MAX_NAME + 1)));
        assert_eq!(a.name(), "arm");
        assert!(a.set_name(&"x".repeat(MAX_NAME)));
    }
}
