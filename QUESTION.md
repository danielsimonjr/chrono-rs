ANSWERED: May a later lane port the compiled negative core of ChCollisionModelBullet, and is the changed memory check of the granular bed accepted?

# 1. The negative core (ChCollisionModelBullet.cpp:106 and :136-151)

The brief of collision-rest2 names this defect with the rule: documented behaviour by default, compiled behaviour under `compiled_quirks`. Only the first half is done.

- Input: a fixed plate of 2 x 2 x 0.01 m with the default margin of 0.01 m. C++ gets a core half-height of 0.005 - 0.01 = -0.005 m. The port clamps it to 0.001 m.
- Effect in the compiled rows with key 4 of `bullet-pairs.csv`: distances agree, the normal differs by up to 2.9e-7, and the contact point moves by up to 6.3e-4 m on the same flat face.
- A quirk changes existing functions of `rust/src/physics.rs` (`Body::set_safe_margin` and the validity rules), and `physics/checkpoint.rs`, `physics/contact.rs`, `physics/ray.rs`, the mesh pairs and the shell contact. These files belong to other lanes.

Present decision: it stays open in this lane and is listed in the report under what remains.
What an answer changes: a yes needs one lane that owns these files together. A no means that the clamp is the only behaviour, and the row in the list of defects needs that reason.

# 2. The memory check in rust/tests/vehicle_cosim_granular_omp.mjs

The file is outside this lane. Its check passes on `main` and failed on this branch. Commit b6cc8c8e replaces it. The commit message does not give the evidence, so it is here.

- The old check opened a bed of 8,000 particles five times and wanted five equal sizes, with 2 MiB allowed over the first.
- In a separate probe with 100 openings, the optimized module of this branch grows at the 3rd and 17th opening, by 4.8 MiB in all, and then not again. `main` (light optimization, 60 openings) grows once, at the 5th, by 3.1 MiB. When a block is taken depends on the compiled code, not on kept memory.
- The new check opens a small bed 600 times and allows 1 MiB in all. The most measured in 6,000 openings was 0.56 MiB for this branch and for `main`, and 0.75 MiB for a trial build that was not kept.
- A planted leak of 4 KiB for each opening fails the new check. The old check passed it.
- The large bed is still held below 96 MiB. It has no other bound now.

Present decision: keep the new check.
What an answer changes: a no means that the old check returns, and this branch then fails it.
