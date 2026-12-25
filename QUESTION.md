ANSWERED: May the branch rust-physics-contact2 change four existing functions of rust/src/physics.rs for the contact hooks?

## Facts

ChContactContainer::RegisterAddContactCallback, AddContact with two materials and ChSystemSMC::SetContactStiff act inside
the step: after collision detection and before the contact rows and the penalty forces. No other place of the step has the
list of contacts. The code itself is in new files (contact_hooks.rs, contact_nsc.rs, contact_smc.rs,
contact_container.rs). In rust/src/physics.rs these lines change:

- additions: the field `contact_hooks` of `System` and its initial value, 4 `mod` lines and 4 `pub use` lines;
- `set_custom_contacts`: the limit is now a constant that `add_contact` shares, and one line drops the materials of the
  old list;
- `apply_contacts`: the loop counts the contacts, and the penalty force takes the composite material of the contact
  (`smc::law_force`) instead of making it from the two bodies in each of two functions;
- `implicit_stiffness`: one call, `add_stiff_contacts`;
- `step_selected`: the calls `compose_contacts` and `commit_contact_hooks`, and one field in the `ContactStep` literal.

Without a callback, own materials or SetContactStiff the step gives the same results: 113 tests of 20 contact files, 269
unit tests and their Wasm twins pass without a change of a tolerance or a reference file.

## Present decision

Keep the change, in one commit that holds only rust/src/physics.rs, directly before the commit with the new files. That
commit alone does not compile, because its `mod` lines name the files of the next one.

## What an answer changes

- "Yes": nothing.
- "No": the hooks leave the step. ContactContainer and the contact objects stay; the callback, AddContact with materials
  and SetContactStiff then have no effect in `System::step`, and 7 audit rows open again.
- "One commit": a later change of this kind goes with its files in one commit that compiles.
