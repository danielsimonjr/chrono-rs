ANSWERED: may system-mesh add one read-only function to rust/src/joints.rs for the constraint rows of every joint?

Answer in LEAD.md: yes, one small read-only function at the end of the file, in one commit with its user.

1. The 28 open constraint rows of ChSystem.h and ChAssembly.h need Cq, C, Ct and the reactions of every joint. Today the
   functions refuse any joint but the distance link. `project_stiff` in `rust/src/joints.rs` builds these rows and solves
   them in one function. Plan: one seam that returns the rows it builds. No code moves and no result of a step changes;
   the bit comparison of scenes without a mesh proves it. `rust-physics-links2` merges without a conflict today.
2. For information, files beside this lane that were changed:
   - `rust/src/hexa_ancf_3813.rs` and `hexa_ancf_3813_9.rs`: three small trait functions (nodal mass, position nodes, faces).
     They merge with `rust-fea-rest3` without a conflict.
   - `rust/src/fea/contact/mesh_surface.rs` and `rust/src/wasm/fea_contact.rs`: the variant `SurfaceElement::Other`.
   - `rust/src/beam/euler.rs`: conflicts with `rust-fea-rest3` in two places. Keep both sides: the two `mod` lines, and
     `struct Factors` with `#[derive(Clone, Debug)]` on `Element`. The clash of `euler/member.rs` is gone; the file of this
     lane is now `euler/mesh_beam.rs`.
