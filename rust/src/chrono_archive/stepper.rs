//! The record of ChTimestepper::ArchiveOut: the type and verbosity. The C++ classes of the methods do not call it, so their
//! records (the ones of [super::ExplicitArchive], [super::ImplicitArchive], [super::NewmarkArchive] and [super::HhtArchive])
//! have neither; a user-made timestepper inherits it.
use super::Object;
use crate::timestepper::{Integrable, Timestepper};

const VERSION: &str = "_version_N6chrono13ChTimestepperE";

impl<S: Integrable> Timestepper<S> {
    /// ChTimestepper::ArchiveOut as a JSON record named `timestepper`.
    pub fn base_archive_json(&self) -> Option<String> {
        let mut o = Object::default();
        o.insert_integer(VERSION, 0);
        o.insert_text("timestepper_type", self.kind().name());
        o.insert_boolean("verbose", self.is_verbose());
        let mut root = Object::default();
        root.insert_object("timestepper", o);
        root.to_archive()
    }

    /// ChTimestepper::ArchiveIn: read the verbosity. A record of another type, version or key set is refused.
    pub fn read_base_archive(&mut self, text: &str) -> Option<()> {
        if text.len() > super::MAX_BYTES {
            return None;
        }
        let root = Object::parse_archive(text)?;
        let o = root.object("timestepper")?;
        let known = root.only_keys(&["timestepper"])
            && o.only_keys(&[VERSION, "timestepper_type", "verbose"]);
        if !known || o.id(VERSION)? != 0 || o.string("timestepper_type")? != self.kind().name() {
            return None;
        }
        self.set_verbose(o.boolean("verbose")?);
        Some(())
    }
}
