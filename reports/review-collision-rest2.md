READY: 487892c34e1d4a8e1d9156cc33b2661336851fed

# Report: review of collision-rest2

Branch `rust-collision-rest2`, started at `ac8f26da`, with `origin/main` `b7f73f4b` merged (conflicts only in the generated totals and in the list of `boundary_fuzz.mjs`, which now has the names of both sides).

## Audit rows

| C++ folder | Open at the start of the lane | At the start of the review | Now | Entries |
| --- | ---: | ---: | ---: | ---: |
| src/chrono/collision, with bullet and multicore | 105 | 19 | 19 | 808 |
| src/chrono_multicore | 28 | 0 | 0 | 797 |

## Defects fixed

One commit for each. The new test case failed on the code before the fix. The two documentation rows (PARITY.md, ChSettings.h.tsv) and the generator script have no test.

| Where (before the fix) | Input | Wrong | Right | Commit |
| --- | --- | --- | --- | --- |
| rust/src/collision/broadphase.rs:146 `bin_range` | `leaf_grid`: a box that ends on the lower corner of a bin | leaf lost: 0 intersections | 1 intersection, entry (0, 0), as ChCollisionUtilsBroadphase.cpp:273, :323 | add0d6d9 |
| rust/src/collision/broadphase.rs:413 `leaf_grid` | `gridLeaves`, one box over 1024 x 1023 bins, density 0.5 | 162.8 MiB | 73.8 MiB | 2fa79bbe |
| rust/src/wasm/multicore_system.rs:73, :1195 | `multicore_system_begin_timed`, then a new system, then the end of the step | the old system came back in the place of the new one | the new system stays, the step ends | c5a5bfc6 |
| rust/web/chrono.mjs:4460 `contacts` | a clock that queries the world at its last reading | contacts read from an overwritten buffer; NaN times for a clock without a time | the contacts of the query; RangeError with the times kept | fad0c95d |
| rust/web/chrono.mjs:27582 `run`, rust/src/collision/query.rs:222 | a refused run; a clock that goes back, gives NaN or uses the system | times reset, NaN or negative; another result | times kept, never negative; the right result | ce18b97a |
| src/tests/rust/collision-grid.sh:171 | a Chrono build with OpenMP | link error | the committed table, byte for byte | bf812436 |
| rust/src/multicore_contact/system.rs:462, :1883 | `compiled_quirks`, `set_contact_container` of the other method, or without a callback | the old callback stays (other method); no callback (none given) | the callback of the ignored container; the old one (C++, two new reference cases) | a8c7710e |
| rust/web/chrono.mjs:27363 `createCollisionUtils`, :26808 | `faceNormal([1, 1], [1, 1])` and other short and long vectors; a tetrahedron with 3 indices | a result for another input | RangeError | 5faa6ed5 |
| rust/PARITY.md:1128 | - | the "next gap" cell named UnbindItem, Remove and Clear, which are ported | removed | 84028eec |
| rust/src/wasm/collision_query.rs:103 `multicore_collision_run` | repeated runs of 65,536 touching spheres, 130,560 contacts | 128.5 MiB from the second run | 77.9 MiB at the largest accepted result | cd089055 |
| rust/src/wasm/collision.rs:619 `collision_system` (on main too; no other open `rust-*` branch changes the file) | a second call with 35^3 touching balls, 124,950 contacts, 48^3 bins | 114.8 MiB, as the old result stayed allocated | refused (58 MiB rule); the same balls in 8^3 bins are accepted, peak 86.6 MiB | b1a83e9b |
| rust/src/physics/collision_system.rs:134 `staged_contacts` | a body added or removed between the two phases | contacts of a removed body | refused | 7ca92160, db4129bf |
| rust/audits/ChSettings.h.tsv:53 | - | the named tests do not see the default gravity | names the unit test that does | 3cf1b46f |

About cd089055: two results at the limits do not fit in 96 MiB. A run now drops the last result and finds it again from the kept bodies and families when it is refused, so the state after a refusal is unchanged. A result with its record takes at most 52 MiB: 300 bytes for a shape, 16 for a shape in a bin, 24 for a pair, 256 for a contact. This limit is new: 65,536 spheres in a square lattice are now refused, 57,600 are accepted. The test accepts 56,637 lone and heaped shapes and refuses one more. `collisionSystem` has the same rule with 58 MiB. The native Rust types have neither limit.

## Faults that no test caught

- **Native, lane code:** 44 planted faults, 5 passed. `ThreadTuner` with `<=`; the team of `enable_thread_tuning`; family and mask swapped; one triangle for all; each has a new case (0feec2c6). The fifth is the next line.
- **Closed audit rows:** seed 20261225, 40 of 1354 rows, 15 broken. Two passed the test that the row names: `SetBroadphaseGridSize` (ChCollisionSystemMulticore.h, folder collision/multicore) with a bin size 1.5 times too large, and `gravity` (ChSettings.h, folder chrono_multicore) with another default. The first test now compares the size; the second row now names the unit test that catches it. No other row of the same pattern was in the sample, so no row was reopened.
- **Wasm layer:** 16 planted faults, 2 passed: family and mask swapped in `multicore_collision_edit`, and a torque pair without its compiled rotation. New cases in ee6acfb3 and daf3a230. The author had no mutation run of this layer.
- **Granular memory check:** a planted leak of 4 KiB for each opening fails it (3.1 MiB in 600 openings, 1 MiB allowed). The large bed is asserted below 96 MiB in the same file.
- **The same faults through the `.mjs` tests:** 74 runs, 62 caught. The other 12 are in shared Rust code and are caught by the native tests: depth of a drawn box, order of the cap angles, hull offset after an edit, a stage time from the wrong start, narrow time in the broad timer (collision/query.rs, physics/collision_system.rs), the two faults of `ThreadTuner`, the triangle index, and four of the sampled rows (radius of a point, bin size, `theta_c`, gravity). This run used a module from before the last cases were added. No `.mjs` case was added for these 12.
- `rust/web/chrono.mjs` itself had no planted faults.

## Bad input

- 41.6 million calls (18.4 million refused) with random and damaged records on the packaged module of the last gate: 28 new or changed exports, and 12 of them again with a live NSC and SMC system. No trap, DATA unchanged after each -1 result, 2.4 MiB of memory, and 20 later steps of the live systems were right. Exports that return false were not compared for DATA.
- Largest accepted size and one above: leaves (101^3 and 102^3), lines (2^18), rays (65,536 and 65,537), result (52 MiB; that of `collisionSystem` by a lattice of 35^3 balls: 24^3 bins accepted with a peak of 86.6 MiB, 25^3 refused), loads (4096), curve points (65,536).

## C++ defects, each read in the C++ text

The last column names the test in `rust/tests` that shows the default and the compiled result.

| Where | Input | Result in C++ | Test of both |
| --- | --- | --- | --- |
| ChSystemMulticoreNSC.cpp:127 with ChSystemMulticore.cpp:79 | `SolveSystem` before the first step | crash: only `AdvanceDynamics` sets the lists | no compiled result exists |
| ChContactContainerMulticore.h:44 | a container that `SetContactContainer` ignores, or one without a callback | its callback replaces the old one; the old one stays | multicore_run `set_contact_container_replaces_the_callback` |
| ChSystemMulticore.cpp:492 | loads in a ChLoadContainer | ignored without a message | multicore_items `compiled_steps_with_loads_and_a_translation_match`, scenes 0, 2 and 1, 3 |
| ChSystemMulticore.cpp:463 | ChShaftBodyTranslation | its row is dropped (`UNKNOWN`) | the same |
| ChCollisionSystemMulticore.cpp:185 | `Clear` | the shape data stay | collision_queries `model_edits_match_cpp` |
| ChCollisionSystemMulticore.cpp:193 | `Remove` | throws | `model_edits_match_cpp`, `removal_equals_a_system_without_the_body` |
| ChCollisionModelMulticore.h:74 | change of family after `Add` | no effect: empty override | `model_edits_match_cpp` |
| ChCollisionModelMulticore.cpp:35, :263 | `GetBoundingBox` | inverted box: the start values are never changed | `boxes_match_cpp` |
| ChCollisionSystemMulticore.cpp:706, :735-741, :804, :813 | `Visualize` of a capsule and a cone | the capsule reads `box_like_rigid` with an index into `capsule_rigid` (:143); caps along Y; cone too long and too high | `debug_lines_match_cpp`, `capsules_and_cones_are_drawn_where_they_collide` |
| ChCollisionUtilsMPR.cpp:172 | `snap_to_triangle_bary` over the face | weights in the order v, w, u | collision_utils `triangle_and_tetrahedron_projections_match_the_reference` |
| ChCollisionUtils.h:323 | `GetSupportPoint_Disk` along its axis | NaN | collision_utils `flat_shapes_match_the_reference` |

The documented result is the default and `compiled_quirks` gives the C++ result, except where C++ crashes. One difference between the two languages stays: with `compiled_quirks` a callback of the other contact method can change the composite in JavaScript, and only sees the contact in Rust, where its type is another one.

## Wrong claims of the author

- "For the callback of the ignored container, which the typed container cannot carry": it can; see a8c7710e.
- "A rejected call throws and changes nothing" for `createCollisionSystem`: the timers changed.
- The memory limit was given for timed steps only; two other exports of the lane went above it, and `collision_system` of main.
- The PARITY cell above.

All other numbers of the author that I repeated were right.

## Tables

Regenerated with a build of my own (OpenMP on, SIMD off, Thrust 2.0.1): bullet-settings 103, collision-model-defaults 4, collision-model 11, collision-queries 572, collision-system-archive 2, collision-utils 729, collision-grid, multicore-items 320, multicore-run 1063 rows and its text 48 lines: all equal byte for byte. multicore-run has 4 new rows, now 1067. The generators need the include folder of yaml-cpp in `CPATH` in this container, as the older multicore generators do.

## Changes in rust/src/physics.rs

The review changed nothing there. The lane changed, by line of this commit: field `collision_engine` (:1262), its start value (:1350), the contact query (:2281-2293) and the step (:2884-2901, two phases with `reset_timers`), `pub(crate) mod settings` (:3312), `mod collision_system` (:3318). In the folder: `physics/contact.rs`, `physics/remove.rs`, `physics/settings.rs`, `physics/collision_draw.rs`, and the new `physics/collision_system.rs`.

## Duplicates and shared files

No second implementation of a function of the lane was found in `rust/src` or on the open branches. `rust-physics-contact2` has another `ContactContainer` (`rust/src/physics/contact_container.rs`, of ChContactContainer) and changes `AddContactCallback` in `rust/src/multicore_contact/contacts.rs` to two type parameters: a merge must adapt `AddContactCallback::foreign`, which stands beside `ContactContainer`. `rust-system-mesh` also changes `rust/src/physics.rs`, `physics/remove.rs` and `wasm/assembly.rs`.

## Headers without an audit

- src/chrono/collision/bullet: ChCollisionAlgorithmsBullet.h, ChCollisionModelBullet.h, cbtBulletCollisionCommon.h (their items are in `bullet.folder.tsv`).
- src/chrono_multicore: visualization/ChMulticoreVisualizationVSG.h, ChConfigMulticore.h.in.
- No `.cpp` file of the two folders has an audit of its own.

Every "n/a" row of the two folders was read; none has effort as its reason.

## What remains

- **19 rows of `bullet.folder.tsv`.** Shapes: cone, barrel, rounded box, rounded cylinder, multi-sphere, point, segment, 2D arc, 2D segment, convex hull, compound, convex triangle mesh, GImpact mesh. Pairs: compound, compound-compound, GImpact, arc-segment, arc-arc, segment-segment. Each waits for a new body shape in `rust/src/physics.rs` and `rust/src/physics/contact.rs`, files of other lanes.
- **The compiled negative core** of ChCollisionModelBullet.cpp:106, :136-151, open by the notes of the lead. Input: fixed plate of 2 x 2 x 0.01 m, margin 0.01 m. Normal differs by up to 2.9e-7, contact point by up to 6.3e-4 m (numbers of the author, not repeated). The quirk must change physics.rs, physics/checkpoint.rs, physics/contact.rs, physics/ray.rs, the mesh pairs and the shell contact.
- **Timers of ChSystem.h:** GetTimerStep, -Advance, -LSsolve, -LSsetup, -Jacobian, -Collision, -Setup, -Update, -CollisionBroad, -CollisionNarrow, ResetTimers.
- A step of `createSystem` in Wasm is not timed. Every multicore step runs on one thread.

## Mistakes of this review in the history

- `ee6acfb3` was pushed with a test that failed (it compared linear velocities); `daf3a230` corrects it.
- `7ca92160` was pushed with a test that failed (a removed body keeps its index); `db4129bf` corrects it.
- Six local commits with wrongly placed lines were dropped with a mixed reset and made again before anything was pushed. No pushed commit was changed.
- Clippy, doc and the tests ran on the working tree with all fixes, not on each of the first ten commits alone. The last two fixes and the merge were pushed after clippy for Wasm, the format, the parity check and (fixes) their own tests; clippy for all targets and doc ran on them in the last gate.

## Not read or not run

- Source, wrappers, tests and generators of the diff were read file by file; of the tables only samples, of the audits all n/a rows and 40 closed rows.
- The Python and C# binding replays of the workflow and the workflow jobs for `rust/gpu` and `rust/net` were not run.

## Last gate

Run on an exported copy of the commit above, whose files were compared with the commit (no difference).

```
fmt exit 0 12 s
doc exit 0 16 s
clippy exit 0 107 s
test exit 0 3048 s
wclippy exit 0 73 s
package exit 0 514 s
checkwasm exit 0 1591 s
exchange exit 0 1 s
standalone exit 0 364 s
portable exit 0 193 s
```

- `test`: 6698 passed, 0 failed, 1 ignored (the doc example at rust/src/lib.rs:9977) in 1075 results.
- `checkwasm`: every file of `rust/tests/*.mjs`; boundary fuzz of 3324 exports with 0 defects. Its first lines name 3 defects: these are the planted faults of its self test.
- `exchange`: the checkpoint and grains commands of the workflow that need both builds.
- `standalone`: the commands of "Prepare standalone package".
- Memory on the packaged module: leaf grid 73.8 MiB, `createCollisionSystem` 77.9, `collisionSystem` 86.6, largest timed step 91.8.
- `node rust/check-parity.mjs`: 4539 open, 4251 n/a, 22075 closed, no error.
