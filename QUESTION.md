OPEN: may the lock rows of the rigid world change in the last bit?

`rust/src/joints.rs:506 lock_rows` (rows E1, E2, E3 of `Rotation::LockFixed` and `LockRevolute`) computes the same rows as `joints::lock::lock_jacobians`, in another order of operations. I routed it through `lock_jacobians` and `cqw_row`: the replays that I ran stayed within their bounds, but `checkpoints_written_before_lock_fixed_take_the_same_step` of `rust/tests/joint_weld_turning.rs:240` failed. It compares the state after a step with recorded bits, and two values of scene 2 differ: 9.07e-5 by 2 units in the last place, and 3.3203926e-12 against the recorded 3.3202885e-12.

The lane may not change recorded values, so I reverted the change. If the bits may change, the edit is one function; the full suite must then run again.

Other row code that stays separate, with the reason:

- `rust/src/chrono_archive/anchor.rs:105 check_orbit`: a check of archived velocities with its own rule for the axial row (no recovery clamp). `check_rows` would also test the rotation rows and could refuse archives that load now.
- `rust/src/chrono_archive/anchor.rs:405` to the end of `append`: rows of ChLinkMateGeneric, ChLinkRevolute and the motors, not of ChLinkLock. `MateLink` and `DirectLink` have the same rows in the order of the compiled code.
- `rust/src/joints.rs:527 angular_rows`, `rust/src/joints/slide.rs:123 append`, `rust/src/joints/marker.rs:361 append`: rows of the world with a hinge about two axes and world perpendiculars, which no ChLinkLock mask has.
- `rust/src/loads/link.rs:57`: reads the guide of a prismatic joint for a motor force; it builds no row.
