# Review of the lane rust-core-contact2

Branch `rust-core-contact2`, lane base `31f55bf8`, lane tip before the review `867e212d`. Merged first, in order:
`origin/rust-wheeled-sync` (`fbaee7a2`), `origin/rust-contact-bullet2` (`03833199`), `origin/main` (already
contained). Before the last push `origin/rust-contact-bullet2` had moved to `f4a21598`; merged again (`c1002801`).
Reference build: `/tmp/ref`, Release, shared, Chrono_core only, from this clone (Eigen 3.4.0 from apt; no package
source was blocked).

## Regenerated tables

| Table | Rows | Result against the committed file |
| --- | --- | --- |
| smc-physical-step.csv | 2000 | identical bytes |
| core-body-identity.csv (generator writes cpp.csv) | 38 | identical bytes |
| core-inactive-body.csv (author's generator) | 4490 | identical bytes |
| core-inactive-body.csv (new generator, 23 columns, scene 2 with restitution 0.4f) | 4490 | first 17 columns identical to the old table in every row; committed |
| core-nsc-restitution.csv (new) | 1500 | new table |

## Defects (file:line, input, wrong result, right result, commit)

1. `rust/src/physics/smc.rs:267-268` (lane base and tip). `beta = log / log.hypot(PI)` and
   `gn = -2 beta sqrt(5/6 m S)` round differently from ChContactSMC.cpp:100-104
   (`loge / sqrt(loge*loge + pi*pi)`, `-2 * sqrt(5/6) * beta * sqrt(Sn * m)`). Input: Hertz with material
   properties, cr = 0.01, sqrt(R delta) = 0.05, masses 2 kg (fixed) and 3 kg. Wrong gt 157.17143414070918, right
   157.17143414070915. Fixed in `0e6bc5a9` with a unit test that fails on the old line. The unit test compares the
   Rust result with a typed copy of the C++ expression, not with a compiled value: it proves the order of
   operations only. No table test changed: 29 of the 30 SMC test binaries passed in release with the change; the
   30th, smc_physical_step, failed for the merge cause of defect 4 and passes after `745f0668`. The author left it because "it changes bits of other tables": it does not.
2. `rust/src/physics.rs` step, acceleration loop (`if body.fixed { acceleration = 0 }`). Input: core-inactive-body
   scene 4, body put to sleep before step 10 under gravity. Wrong acceleration (0, 0, 0), right
   (0, 0, -9.8100000000000964) m/s^2: ChAssembly::IntStateScatterAcceleration skips inactive bodies
   (ChAssembly.cpp:946-948). Fixed in `124b563e`; the table now prints the acceleration and the angular
   acceleration, and `body_acceleration.mjs` expects a fixed body to keep (3, 2, 1) and (1, 2, 3). The fix was not
   seen failing first: the table and the code changed in the same run. The C++ value of the new columns at scene 4,
   step 10 is -9.81 m/s^2, and the old code wrote 0, so the old code fails the new table by reading.
   The acceleration columns are compared as velocity changes over one step (error times dt against 1e-11), an
   effective tolerance of 1e-8 m/s^2. I chose it after a first run with 1e-11 failed at scene 2, step 102, angular
   acceleration z: -1.63202784619898e-8 against -1.637578961322106e-8 rad/s^2 (5.5e-11). The reason: the
   acceleration is the velocity difference divided by dt = 1e-3 s, so a velocity error of 5.5e-14 becomes 5.5e-11.
3. `rust/tests/core_inactive_body.rs` scene 2 and `src/tests/rust/core-inactive-body.sh` scene 2 set restitution 0
   on both surfaces. That hid the uninitialized `min_bounce_speed` of ChContactContainerNSC (C++ defect 1), not a
   Rust defect. With the default 0.4f and SetMinBounceSpeed(0.15) the C++ table is identical to the restitution-0
   table, and Rust matches it within 1.1e-13. Fixed in `124b563e`.
4. After the merges, `rust/tests/core_inactive_body.rs` (scene 1: 1.17194116e-5 vs 1.17194602e-5 m at step 1;
   scene 2: z 0.49999998137 vs 0.49999999999997 m at step 0) and `rust/tests/smc_physical_step.rs` (scene 0:
   1.5e-5 m) failed. Cause: contact-bullet2 gives every body an envelope of 0.03 m, a safe margin of 0.01 m and the
   scalar Bullet path by default; the generators use envelope 0.01, margin 0 and an exact sphere-plane point. The
   replays now set the same values and `MeshContactMode::Auto`. `7c50d676`, `745f0668`. The Wasm replays got the
   same settings.
5. Audit rows of the lane named tests that never name the item (check-parity after the audit-core merge listed 9:
   ChBody.h:93, 107, 111, 283, ChObject.h:38, 40, 41, 146, ChSystem.h:926). Marked `(not named)` after each test.
   The source map lacked the new table and the core sample count was stale. `7e0d1251`.
6. Merge conflicts resolved by row (audits ChBody, ChObject, ChSystem, PARITY inventory, boundary_fuzz COUNT set):
   the lane's rows kept where both sides changed a row; `object_update` left out of the COUNT set because the lane
   removed the export.

## Evidence added

- `core-nsc-restitution` (`d92fc001`, "Compare NSC restitution with a compiled ChSystemNSC"). That commit was pushed
  while check-parity failed (no source-map row, stale core sample count); `7e0d1251` fixed it: a sphere of the
  default restitution 0.4f drops from 0.6 m, rests with overlap 1/2048 m and approaches at 2 m/s inside the 0.01 m
  envelope, with SetMinBounceSpeed 0.15 and 0. Largest errors native: 4.2e-15, 4.2e-15, 1.1e-13, 2.2e-13, 5.6e-14
  (tolerance 1e-11, declared first). Analytic tests: each bounce gives e |vn| within 1e-9 (PSOR sweep budget with the
  friction rows: 1.2e-10 m/s in the C++ table too), the envelope gap bounces only when gap < e |vn| h, and a negative,
  NaN or infinite threshold is rejected with the material unchanged.
- The exact rule was already in `rust/src/joints/contact.rs:263-291`: rebound speed above the threshold and
  `depth < rebound * dt` (= `norm_dist + e vn h < 0`), bounce replaces settle, `max(c norm_dist, -clamp)`, cohesion
  `min(0, ...)`, compliance `1/(h + alpha)`. No change was needed there.

## Faults that no test caught, and what was done

| Fault (scratch change) | Caught before the review | Now |
| --- | --- | --- |
| `log.hypot(PI)` / joined root in smc.rs | no | unit test `hertz_damping_uses_the_chrono_expression_order` |
| zero acceleration for inactive bodies | no (body_acceleration.mjs asserted the zero) | core-inactive-body scenes 3-4, 23 columns |
| NSC bounce threshold ignored / gap condition dropped | not by a C++ table | core-nsc-restitution scenes 0-4 |

Mutation runs of sleep.rs (`!g2` exception, sleep clock, link waking) were reported by the author as caught; I did not
repeat them. I did not run a full mutation sweep of the step (cost: one release rebuild per fault, about 4 minutes).

## C++ defects (each read in the C++ text)

1. `src/chrono/physics/ChContactContainerNSC.h:149` with the constructors at `ChContactContainerNSC.cpp:23-26`:
   `min_bounce_speed` is never initialized. ChSystemNSC.h:49-51 documents 0.15 m/s. Failing input: any ChSystemNSC
   without SetMinBounceSpeed; in this build GetMinBounceSpeed() reads 0 and a sphere resting with overlap 1/2048 m
   bounces repeatedly (core-nsc-restitution scene 3 vs scene 2). Port: default 0.15 m/s; the compiled result is
   `Nsc { bounce_threshold: 0., .. }` (`setNsc({ bounceThreshold: 0 })`). No separate `compiled_quirks` flag: the
   field is already the switch, and the indeterminate value cannot be reproduced in general.
2. `src/chrono/physics/ChSystemNSC.h:50` says objects rebound "only if their relative colliding speed is above this
   threshold"; `ChContactNSC.cpp:131-132` compares the rebound speed `e * vn`. Failing input: e = 0.4, vn = -0.3
   m/s, threshold 0.15 m/s, gap 0: the header gives a bounce (0.3 > 0.15), the code settles (0.12 < 0.15). The Rust
   sites are `rust/src/joints/contact.rs:263-264` and `Nsc::separation_speed` (`rust/src/physics.rs`). The port follows the code (the
   compiled tables need it). Not changed; this contradicts the rule "the documented behaviour is the default". A
   decision for the lead: the documented rule would be `-vn > min_bounce_speed`.
3. Not a defect, recorded: `ChSystem.cpp:599-629` wakes through every ChLink (ChLinkBase::IsRequiringWaking is
   true) without the fixed-body exception of the contact pass (`ChSystem.cpp:567-580`).

## Review of the lane against ChSystem.cpp (ManageSleepingBodies, lines 528-657)

Read line by line against `rust/src/physics/sleep.rs`: early return when sleeping is not allowed (Rust calls
`manage` only then), TrySleeping on all bodies (inactive bodies return false without touching the clock,
ChBody.cpp:426-444), float thresholds and float clock (`sleep_starttime = float(GetChTime())`), the link pass before
the contact pass, the four conditions per pair, the fixed exception only in the contact pass, one wake-up cycle, and
the final pass that puts candidates to sleep. All match. Differences that remain:
- The time is the system time at the start of the step; C++ uses the body's ChTime, which is the same value after
  the previous step's Update.
- Contact order is the Rust hit order; C++ uses the contact container order (insertion order of ComputeCollisions).
  The pass is order dependent, so a scene with several contacts of asleep and candidate bodies may differ.
- Rust drops the contacts of a pair that this pass puts to sleep; C++ keeps them in the container for that step
  (the constraint of two inactive variables is inactive, so the dynamics agree; only the reports differ).
- Loads, bushings, hydraulics, wheels, SCM and torsion links see an inactive body at rest because the step zeroes
  the velocities of inactive bodies in `next` before the force pass. Read, not measured: ChLinkRSDA.cpp:170 reads
  `GetAngVelParent` of both bodies; ChLoadsBody.cpp:328-329 (ChLoadBodyBody::ComputeQ) reads `GetCoordsysDt` in
  the branch without state vectors, and I did not check which branch a step takes. I did not find the C++ lines
  for hydraulics, wheels and SCM. No compiled bushing table exists. Not fixed.
- Waking through a contact has no table. Not written for lack of budget; it is feasible with the existing
  sphere-plane callback: a free box asleep under the sphere, with the plane height taken from the box.
- Sleeping with joints fails with `Error::InvalidEnvironment`. `rust/src/joints` must expose the body pair of each
  joint (ChLink::GetBody1/GetBody2) so that the step can pass them to `sleep::manage`:

  ```rust
  impl Joint {
      /// Indices of the two bodies of the link (ChLink::GetBody1, GetBody2), for ChSystem::ManageSleepingBodies.
      pub(crate) fn bodies(&self) -> Option<[usize; 2]> { /* match each variant */ }
  }
  impl TorsionLink { pub(crate) fn bodies(&self) -> [usize; 2] { [self.a, self.b] } }
  // physics.rs, step_selected:
  let links = self.springs.iter().map(|s| [s.geometry.a, s.geometry.b])
      .chain(self.joints.iter().filter_map(Joint::bodies))
      .chain(self.torsion.iter().map(TorsionLink::bodies));
  ```

  With that the `InvalidEnvironment` branch goes away. A link to the ground (no second body) has no pair, as in C++
  where the dynamic_cast to ChBody fails.

## Records (item 6)

Body still holds `Material` (friction and restitution as `Option<f64>`, `None` = system default), `HertzMaterial`
(young, poisson) and `SmcMaterial` (kn, kt, gn, gt, adhesions). `smc::Surface::material` already builds the one
record `contact_material::ContactMaterialSmc` from them for each pair. Blockers: the checkpoint sections SM01 and
HZ01 store the fragments; `Option` inheritance of `Material` has no field in ContactMaterialSmc; users in
vehicle_cosim/rigid_terrain.rs, driveline/track, wheel, shell, truss, the Wasm shell and mesh code and mbs_yaml set
the fragments directly. Smallest plan: (1) store one `ContactMaterialSmc` plus an "inherit" bit for friction and
restitution in Body; (2) keep the three fragments as read-only views for one release; (3) read SM01/HZ01 into the
record and write one new section; (4) move the users module by module. `solver::Constraint` is used (drive.rs,
coupled/row.rs, peridynamics, constrained_hht/explicit.rs): it is not dead.

## Physical SMC law (item 5)

`ChContactForcePhysicalSMC.cpp:63-84` has no tangential history: OneStep uses `kt * h`, None uses 0, and MultiStep
throws. "Tangential history over the persistence of a contact" does not exist for this law; Rust rejects nothing
because the rigid `Smc` has no MultiStep at all (`one_step: bool`). Not tested: two contacts of one pair, a contact
that ends and returns, the energy of a rolling sphere, the stable step limit in C++ and Rust.

## Claims of the author that were wrong

- "The C++ contact bounces with 0.4 of the speed at which a gap within the envelope closes. The Rust NSC step does
  not." The Rust step uses the same rule. The difference was the threshold: 0 in the compiled container (never
  initialized) against 0.15 m/s in Rust.
- "A step zeroes the acceleration of an inactive body; C++ keeps it; not measured" was true, now measured and fixed.
- "log.hypot ... changes bits of other tables": no test changed.
- The gates of the author passed on the lane tip; after the merges two replays failed (defect 4).

## Not ported

- Waking through joints and torsion links (needs `Joint::bodies` in rust/src/joints, core-motors).
- Stored velocities of inactive bodies in loads, bushings, hydraulics, wheels, SCM and torsion links.
- A compiled ChLoadBodyBody bushing table with a fixed body that carries a velocity.
- A table for waking through a contact.
- A table of the order of Update calls (body, link, load, shaft) over two steps.
- MultiStep tangential displacement in the rigid SMC step.
- One contact material record in Body.
- The recovery clamp of ChLinkUniversal and ChLinkRevoluteSpherical (rust/src/joints, core-motors): the author
  measured -0.6 m/s in C++ against -10 m/s unclamped.

## Defects for other lanes

- core-motors, `rust/src/joints.rs` universal and rev-sph rows: with `recovery_speed` None the rows are not clamped.
  Input: ChLinkUniversal between a fixed body and a free body 0.01 m off the joint point, one NSC step of 1e-3 s.
  C++ -0.6 m/s (ChLinkUniversal.cpp:284-289 clamps at `Qc_clamping` 0.6); Rust unclamped (author's reading; I did
  not run it).
- core-motors, `rust/src/joints` / `rust/src/physics.rs` sleeping: `Joint::bodies` as above.
- core-motors, `rust/tests/loads.rs` asserts that a bushing sees a fixed body at rest. Unconfirmed: C++
  ChLoadsBody.cpp:328-329 reads the stored velocity in one branch; a compiled table must decide.
- DEM lane (owner not in the list; no open branch changes it), `rust/src/dem/material.rs:31`:
  `log / log.hypot(PI)` in f64, where src/chrono_dem/gpu/ChDemSMC.cuh:696-697 computes
  `loge / sqrt(loge * loge + PI_F * PI_F)` in float. Input: restitution 0.01. Not fixed here: the DEM kernels round
  in single precision on purpose elsewhere, and the right expression needs a DEM table to decide.

## What I did not read or run

- I read the diff of physics.rs (step), sleep.rs, smc.rs, physical_smc.rs, the generators and the replays of the
  lane. I sampled checkpoint.rs (OB01, SP01 readers and their tests) and did not read the wasm/assembly.rs and
  wasm/descriptor.rs diffs, the descriptor flags commit (`33f67872`) or the chrono_io/utils.rs material change in
  full.
- No update-order table, no bushing table, no contact-waking table, no step-limit study, no energy study.
- Checkpoints: I read the SP01/OB01 tests (legacy bytes, unknown law, SP01 without SMC, OB01 defaults, unknown
  body, long name). The format is CRC-sealed, so truncation fails the checksum; I did not run a 96 MiB or fuzz test.
- Run after the last merge: clippy native all targets, clippy wasm32, rustdoc, rustfmt, check-parity, the physics
  library tests (164), the release replays core_nsc_restitution, core_inactive_body, smc_physical_step, spring,
  core_body_identity and smc_physical, the Wasm replays core_nsc_restitution, core_inactive_body,
  smc_physical_step, body_acceleration, core_body_identity, smc_physical and solver_descriptor, and
  boundary_fuzz.mjs (0 defects). The whole native suite (dev profile) and every Wasm replay: see the section
  "Whole suites" below.

## Whole suites

Run on `c1002801` (after the last merge), dev profile, `--no-fail-fast`: 797 test binaries ok, 3 failed. Wasm: 690
replays ok, 1 failed (`rust/tests/*.mjs` except checkpoint.mjs, grains.mjs and runtime.mjs, which take other
arguments). None of the failures is in a file of this lane. All four meet commit `41f81b3e` "Accept converter maps with
points outside the speed ratios 0 to 1", which came in through the merged branches (models-b1 / wheeled-sync); the
tests were not updated with it:
- `rust/tests/converter.rs:169`: `tc.evaluate(&shafts).is_none()` fails (a map outside 0 to 1 is now accepted).
- `rust/tests/shaft_power.rs:139`: `!c.set_capacity_curve(vec![[1.5, 2.]])` fails for the same reason; the Wasm
  replay `rust/tests/shaft_power.mjs` fails its `throws` assertion likewise.
- `rust/tests/models_powertrain.rs:257`: Duro shaft powertrain, a count of 94 against the expected 92.
These are listed for the owners of models-b1 and wheeled-sync; I did not change them.
