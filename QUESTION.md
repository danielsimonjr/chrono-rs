ANSWERED: May the lane physics-links edit rust/src/links, rust/src/loads/link.rs, rust/src/physics/link_mask.rs and rust/src/chrono_archive/anchor.rs?

Facts: the headers ChLinkLimit.h, ChLinkForce.h and ChLinkMask.h are in the lane physics-links, but their Rust items live in
rust/src/links (area core-motors2), rust/src/physics/link_mask.rs (area core-system2) and the forces of a lock joint in
rust/src/loads/link.rs (core-motors2). chrono_archive/anchor.rs (core-motors2) holds a second ChLinkLock row set for archives.
None of these lanes is in the list of open sessions.

Present decision: additive edits only there (new getters, a generalised slide load for every degree of freedom of a lock
joint), with new code under rust/src/joints. No removal of the archive rows until an answer.

What an answer changes: a "yes" lets the general lock joint replace the archive rows of chrono_archive/anchor.rs (one
implementation); a "no" keeps them and the report lists the duplicate.
