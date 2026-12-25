ANSWERED: assets-io2: may rust/src/joints.rs keep the multipliers of ChLinkLockRevolute after a step, and in which lane?

Facts
- `System::save_checkpoint` (branch rust-assets-io2) writes the SYSTEM file of ChCheckpointASCII. After a step the port keeps no multipliers of a revolute joint, so the file has 0 where C++ has the reaction.
- Input: scene "springs" of `rust/tests/io-checkpoint-ascii.txt`, 60 steps of 1e-3 s. Right result: [-0, 9.8, -0, -0, -0]. The port: five zeros.
- Three sites match only LockFixed and LockSpherical: `rust/src/joints.rs:926-929`, `rust/src/joints.rs:1453`, `rust/src/joints/link.rs:43`. The lane physics-links2 changes these files.
- States and continued runs are not affected: no step of a System starts from the multipliers.
- Small touches of physics files in the same work: one `mod` line, one field and its initial value in `rust/src/physics.rs`; `pub(super)` on `parent_acceleration` in `rust/src/physics/state.rs`; a `mod winding;` line in `rust/src/links.rs`. The step size and success count of `ImplicitStepper` are read and set through its write/read record; `rust/src/physics/implicit.rs` is unchanged.
- A body whose angular velocity or acceleration rounding does not give back from the quaternion derivatives adds one more line to the file. C++ skips it (tested with the compiled class).

Present decision
- `joints.rs` is left alone. The test asserts the gap and fails when it closes; README.md, PARITY.md and REPORT.md name it.

What an answer changes
- "assets-io2": one more commit with the three sites and the general comparison in the test.
- "physics-links2": nothing here; the file takes the values as soon as `System::link_reaction` returns them.

Answer
- physics-links2 keeps the multipliers. assets-io2 leaves `rust/src/joints.rs` alone and keeps the test that asserts the gap.
