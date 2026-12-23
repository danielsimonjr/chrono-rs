//! `ChObj` from src/chrono/physics/ChObject.h: the identity, name, tag and
//! time stamp that every Chrono object carries.
//!
//! The Rust system addresses bodies, links and loads by index, so this
//! record is the counterpart of the C++ base class for code that needs the
//! C++ naming rules: a process-wide identifier counter starting at 1, the
//! default name `_obj_<identifier>`, the default tag -1, and a copy that
//! takes a new identifier, keeps the name and time and resets the tag.
//! Visual models and cameras live in `assets` and `camera`.

use super::update_flags::UpdateFlags;
use core::sync::atomic::{AtomicU32, Ordering};

static UID: AtomicU32 = AtomicU32::new(0);

/// Longest name, in bytes, that [ObjectInfo::set_name] accepts.
pub const MAX_NAME: usize = 4096;

/// `ChObj` without its visual model and cameras.
#[derive(Debug, PartialEq)]
pub struct ObjectInfo {
    identifier: u32,
    tag: i32,
    name: String,
    time: f64,
}

impl Default for ObjectInfo {
    fn default() -> Self {
        Self::new()
    }
}

impl ObjectInfo {
    /// `ChObj()`: the next identifier, name `_obj_<identifier>`, tag -1 and
    /// time 0.
    pub fn new() -> Self {
        let identifier = Self::generate_identifier();
        Self {
            identifier,
            tag: -1,
            name: format!("_obj_{identifier}"),
            time: 0.,
        }
    }

    /// `GenerateUniqueIdentifier`: increments the shared counter. The C++
    /// counter is an unsigned 32-bit atomic returned as `int`; this one
    /// wraps the same way and returns the unsigned value.
    fn generate_identifier() -> u32 {
        UID.fetch_add(1, Ordering::Relaxed).wrapping_add(1)
    }

    /// `ChObj(const ChObj&)`: a new identifier and tag -1, with the name and
    /// time of `self`. Rust's `Clone` is not offered, since a bitwise copy
    /// would duplicate the identifier.
    pub fn duplicate(&self) -> Self {
        Self {
            identifier: Self::generate_identifier(),
            tag: -1,
            name: self.name.clone(),
            time: self.time,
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

    /// `SetTag`: any value, including -1.
    pub fn set_tag(&mut self, tag: i32) {
        self.tag = tag;
    }

    /// `GetName`.
    pub fn name(&self) -> &str {
        &self.name
    }

    /// `SetName`. A name longer than [MAX_NAME] bytes is rejected and the
    /// old name kept; the empty name is allowed, as in C++.
    pub fn set_name(&mut self, name: &str) -> bool {
        if name.len() > MAX_NAME {
            return false;
        }
        self.name = name.to_owned();
        true
    }

    /// `GetChTime` in seconds.
    pub fn time(&self) -> f64 {
        self.time
    }

    /// `SetChTime`. A non-finite time is rejected and the old one kept.
    pub fn set_time(&mut self, time: f64) -> bool {
        if !time.is_finite() {
            return false;
        }
        self.time = time;
        true
    }

    /// `ChObj::Update`: stamp the time whatever the flags. The result says
    /// whether the C++ would refresh the visual model and the cameras,
    /// which it does only with VISUAL_ASSETS. A non-finite time is rejected
    /// with the state unchanged.
    pub fn update(&mut self, time: f64, flags: UpdateFlags) -> Option<bool> {
        self.set_time(time)
            .then_some(flags.has(UpdateFlags::VISUAL_ASSETS))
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
        a.set_tag(7);
        assert!(a.set_name("arm"));
        assert_eq!(a.update(2.5, UpdateFlags::DYNAMICS), Some(false));
        let b = a.duplicate();
        assert!(b.identifier() > a.identifier());
        assert_eq!((b.tag(), b.name(), b.time()), (-1, "arm", 2.5));
        assert_eq!(a.update(f64::NAN, UpdateFlags::UPDATE_ALL), None);
        assert_eq!(a.time(), 2.5);
        assert!(!a.set_name(&"x".repeat(MAX_NAME + 1)));
        assert_eq!(a.name(), "arm");
        assert!(a.set_name(""));
    }
}
