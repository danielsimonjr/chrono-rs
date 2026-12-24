//! SynLog of SynChrono: the node prefix of console output. The C++ functions
//! keep the node id in a global and write to std::cout; here a [SynLog]
//! value holds the id and gives the prefix, which the caller writes before
//! its text. SetLogNodeID allocates a new int on every call and never frees
//! the previous one; this value just replaces the id.

/// The node id that prefixes log output.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct SynLog {
    node_id: Option<i32>,
}

impl SynLog {
    /// No node id: no prefix, as SynLog before SetLogNodeID.
    pub fn new() -> Self {
        Self::default()
    }

    /// SetLogNodeID.
    pub fn set_log_node_id(&mut self, node_id: i32) {
        self.node_id = Some(node_id);
    }

    /// The node id set, if any.
    pub fn node_id(&self) -> Option<i32> {
        self.node_id
    }

    /// What SynLog() writes before the text: `"[id]:\t"`, or nothing before
    /// SetLogNodeID.
    pub fn prefix(&self) -> String {
        self.node_id
            .map_or_else(String::new, |id| format!("[{id}]:\t"))
    }

    /// The prefix, then `text`.
    pub fn line(&self, text: &str) -> String {
        self.prefix() + text
    }
}
